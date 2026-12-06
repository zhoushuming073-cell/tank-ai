use kf_engine::{duel::{apply_duel_action, duel_game, duel_settle, DuelState, Opponent, Outcome}, game::Game};
mod arena_physics;
pub use arena_physics::{Physics, Rules};
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Action(u16);
impl Action {
    pub const IDLE: Self = Self(8);
    /// The engine's `Discrete(18)` index for this action.
    pub fn code(&self) -> u16 { self.0 }
    pub fn components(self) -> (i8, i8, bool) {
        ((self.0 / 6) as i8 - 1, ((self.0 / 2) % 3) as i8 - 1, self.0 % 2 == 1)
    }
    pub fn new(throttle:i8, turn:i8, fire:bool) -> Self {
        if !(-1..=1).contains(&throttle) || !(-1..=1).contains(&turn) { return Self::IDLE; }
        Self(((throttle+1) as u16*3+(turn+1) as u16)*2+fire as u16)
    }
}
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct TankView {
    pub x:f64, pub y:f64, pub rotation:f64, pub alive:bool,
    pub forward_speed:f64, pub backup_speed:f64, pub turn_speed:f64,
    pub display_scale:f64, pub bullets_fired:i32, pub trigger_released:bool,
}
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BulletView {
    pub id:u32, pub owner:usize, pub x:f64, pub y:f64,
    pub x_speed:f64, pub y_speed:f64, pub lifetime:i32, pub deadly:i32, pub has_bounced:bool,
}
#[cfg_attr(feature = "serde", derive(serde::Serialize))]
#[derive(Debug)]
pub struct Observation<'a> {
    pub tick:u32, pub seat:usize, pub map_width:usize, pub map_height:usize,
    pub scale:f64, pub wall_half_t:f64, pub walls:&'a [[f64;4]],
    pub tanks:&'a [TankView], pub bullets:&'a [BulletView], pub max_bullets:i32,
}
pub trait Bot { fn decide(&mut self, obs:&Observation<'_>) -> Action; }
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResultKind { Seat0, Seat1, Draw }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Hit {
    pub tick: u32,
    pub owner: usize,
    pub victim: usize,
}

pub enum MatchUpdate<'a> {
    Frame(&'a Observation<'a>),
    Hit(Hit),
}
fn snapshot(g:&Game) -> (Vec<TankView>,Vec<BulletView>) {
    let tanks=g.tanks.iter().map(|t| TankView{x:t.x,y:t.y,rotation:t.rotation,alive:t.alive,forward_speed:t.forward_speed,backup_speed:t.backup_speed,turn_speed:t.turn_speed,display_scale:t.display_scale,bullets_fired:t.bullets_fired,trigger_released:t.trigger_released}).collect();
    let bullets=g.bullets.iter().filter(|b| !b.removed).map(|b| BulletView{id:b.id,owner:b.owner,x:b.x,y:b.y,x_speed:b.x_speed,y_speed:b.y_speed,lifetime:b.lifetime,deadly:b.deadly,has_bounced:b.has_bounced}).collect();
    (tanks,bullets)
}
pub fn play(seed:u32, a:&mut dyn Bot, b:&mut dyn Bot) -> ResultKind {
    use std::convert::Infallible;
    play_with(seed, |observations, alive| {
        Ok::<_, Infallible>([
            if alive[0] { a.decide(&observations[0]) } else { Action::IDLE },
            if alive[1] { b.decide(&observations[1]) } else { Action::IDLE },
        ])
    }).unwrap()
}

fn observation<'a>(
    game: &'a Game,
    tick: u32,
    seat: usize,
    tanks: &'a [TankView],
    bullets: &'a [BulletView],
) -> Observation<'a> {
    Observation {
        tick,
        seat,
        map_width: game.maze.w,
        map_height: game.maze.h,
        scale: game.scale,
        wall_half_t: game.wall_half_t,
        walls: game.walls.as_slice(),
        tanks,
        bullets,
        max_bullets: game.settings_max_bullets,
    }
}

/// Collect both actions from the same public snapshot before advancing the engine.
pub fn play_with<E>(
    seed: u32,
    decide: impl FnMut([Observation<'_>; 2], [bool; 2]) -> Result<[Action; 2], E>,
) -> Result<ResultKind, E> {
    play_with_observer(seed, decide, None)
}

/// Publish the initial state, each subsequent tick and the final settled frame.
pub fn play_with_observer<E>(
    seed: u32,
    decide: impl FnMut([Observation<'_>; 2], [bool; 2]) -> Result<[Action; 2], E>,
    mut observe: Option<&mut dyn FnMut(&Observation<'_>)>,
) -> Result<ResultKind, E> {
    play_controlled(seed, Rules::LEGACY, decide, |update| {
        if let (Some(observe), MatchUpdate::Frame(frame)) = (observe.as_deref_mut(), update) {
            observe(frame);
        }
        Ok(())
    })
}

/// Run the same duel with host-controlled observation and an optional legacy clock.
pub fn play_controlled<E>(
    seed: u32,
    rules: Rules,
    mut decide: impl FnMut([Observation<'_>; 2], [bool; 2]) -> Result<[Action; 2], E>,
    mut observe: impl FnMut(MatchUpdate<'_>) -> Result<(), E>,
) -> Result<ResultKind, E> {
    let mut g=duel_game(seed,Opponent::Frozen);
    if rules.physics.fixed_board() { arena_physics::setup(&mut g, rules.physics); }
    let mut s=DuelState::new(seed,Opponent::Frozen,&g);
    let round = g.round_number;
    let mut weapons = weapons::Weapons::for_game(&g, rules.physics);
    loop {
        weapons.prepare(&mut g, s.frames);
        let (tanks,bullets)=snapshot(&g);
        let obs = |seat| observation(&g, s.frames, seat, &tanks, &bullets);
        observe(MatchUpdate::Frame(&obs(0)))?;
        let alive = [tanks[0].alive, tanks[1].alive];
        let [aa, bb] = decide([obs(0), obs(1)], alive)?;
        let aa = if alive[0] { aa } else { Action::IDLE };
        let bb = if alive[1] { bb } else { Action::IDLE };
        apply_duel_action(&mut g,0,aa.0);
        s.record_action(aa.0);
        s.before_step_with(&mut g,Some(bb.0));
        let events = weapons.step(&mut g, s.frames);
        for event in &events {
            if let kf_engine::game::Event::Hit { owner, victim } = *event {
                observe(MatchUpdate::Hit(Hit { tick: s.frames + 1, owner, victim }))?;
            }
        }
        let result = match duel_settle(&g, &mut s, &events).outcome {
            Outcome::Running => continue,
            Outcome::Win => ResultKind::Seat0,
            Outcome::Loss => ResultKind::Seat1,
            Outcome::Draw if !rules.timed && g.round_number == round => {
                // Only the training clock produced a draw. Let the original
                // engine continue until its RoundEnd (including double death).
                s.outcome = Outcome::Running;
                continue;
            }
            Outcome::DoubleDeath | Outcome::Draw => ResultKind::Draw,
        };
        let (tanks, bullets) = snapshot(&g);
        observe(MatchUpdate::Frame(&observation(&g, s.frames, 0, &tanks, &bullets)))?;
        return Ok(result);
    }
}
#[derive(Default,Debug,PartialEq,Eq)]
pub struct Score {pub a_wins:u64,pub b_wins:u64,pub draws:u64}
pub fn tournament<A,B>(n:u32,start:u32,mut a:A,mut b:B)->Score
where A:FnMut()->Box<dyn Bot>, B:FnMut()->Box<dyn Bot> {
    let mut score=Score::default();
    for i in 0..n { for swap in [false,true] {
        let seed=start.wrapping_add(i);
        let (mut aa,mut bb)=(a(),b());
        let r=if swap {play(seed,bb.as_mut(),aa.as_mut())} else {play(seed,aa.as_mut(),bb.as_mut())};
        match (r,swap) {
            (ResultKind::Draw,_)=>score.draws+=1,
            (ResultKind::Seat0,false)|(ResultKind::Seat1,true)=>score.a_wins+=1,
            _=>score.b_wins+=1,
        }
    }}
    score
}
pub mod bots;
pub mod melee;
mod weapons;
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn desktop_duels_and_melees_can_pass_the_legacy_clock() {
        let stop = kf_engine::duel::DUEL_FRAMES + kf_engine::duel::DUEL_GRACE_FRAMES + 1;
        let observe = |update: MatchUpdate<'_>| match update {
            MatchUpdate::Frame(frame) if frame.tick == stop => Err(stop),
            _ => Ok(()),
        };
        let rules = Rules { timed: false, physics: Physics::Compatible };
        let duel = play_controlled(12345, rules, |_, _| Ok([Action::IDLE; 2]), observe);
        assert_eq!(duel.unwrap_err(), stop);
        let melee = melee::play_controlled(12345, &[true; 2], rules, |_, _| {}, observe);
        assert_eq!(melee.err(), Some(stop));
    }

    #[test] fn action_mapping(){
        for t in -1..=1 {for r in -1..=1 {for f in [false,true] {
            assert_eq!(kf_engine::score::CANDIDATES[Action::new(t,r,f).0 as usize],[(t+1) as u8,(r+1) as u8,f as u8]);
        }}}
    }
    #[test] fn idle_draw(){
        assert_eq!(tournament(2,123,||Box::new(bots::Idle),||Box::new(bots::Idle)),Score{a_wins:0,b_wins:0,draws:4});
    }
}
