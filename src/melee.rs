use kf_engine::{
    duel::{apply_duel_action, DUEL_FRAMES, DUEL_GRACE_FRAMES},
    game::{Event, Game},
};

use crate::{arena_physics, observation, snapshot, weapons::Weapons, Action, Hit, MatchUpdate, Observation, Rules};

pub const MIN_TANKS: usize = 2;
pub const MAX_TANKS: usize = 10;

#[derive(Debug, PartialEq, Eq)]
pub enum Outcome {
    Winner(usize),
    AllEliminated,
    TimeLimit,
    NoContest,
}

pub struct Result {
    pub outcome: Outcome,
    pub ticks: u32,
    pub eliminated_at: Vec<Option<u32>>,
}

/// The engine runs a single maze. The host supplies decisions from one shared
/// observation and may eliminate a faulted contestant by returning no action.
pub fn play(
    seed: u32,
    ready: &[bool],
    decide: impl FnMut(&Observation<'_>, &mut [Option<Action>]),
    mut observe: impl FnMut(&Observation<'_>),
) -> Result {
    play_controlled(seed, ready, Rules::LEGACY, decide, |update| {
        if let MatchUpdate::Frame(frame) = update {
            observe(frame);
        }
        Ok::<_, std::convert::Infallible>(())
    }).unwrap()
}

pub fn play_controlled<E>(
    seed: u32,
    ready: &[bool],
    rules: Rules,
    mut decide: impl FnMut(&Observation<'_>, &mut [Option<Action>]),
    mut observe: impl FnMut(MatchUpdate<'_>) -> std::result::Result<(), E>,
) -> std::result::Result<Result, E> {
    assert!((MIN_TANKS..=MAX_TANKS).contains(&ready.len()));
    let mut game = Game::new(seed, ready.len());
    if rules.physics.fixed_board() { arena_physics::setup(&mut game, rules.physics); }
    let mut weapons = Weapons::for_game(&game, rules.physics);
    let mut eliminated_at = vec![None; ready.len()];
    for (seat, &ready) in ready.iter().enumerate() {
        if !ready {
            game.destroy_tank(seat);
            eliminated_at[seat] = Some(0);
        }
    }
    let mut tick = 0;
    let mut actions = vec![None; ready.len()];
    let mut outcome = if game.alive_count < 2 {
        Some(game.tanks.iter().position(|tank| tank.alive).map_or(Outcome::NoContest, Outcome::Winner))
    } else {
        None
    };
    loop {
        weapons.prepare(&mut game, tick);
        let (tanks, bullets) = snapshot(&game);
        let frame = observation(&game, tick, 0, &tanks, &bullets);
        observe(MatchUpdate::Frame(&frame))?;
        if let Some(outcome) = outcome {
            return Ok(Result { outcome, ticks: tick, eliminated_at });
        }

        for (seat, tank) in tanks.iter().enumerate() {
            actions[seat] = tank.alive.then_some(Action::IDLE);
        }
        decide(&frame, &mut actions);
        for (seat, tank) in tanks.iter().enumerate() {
            if tank.alive {
                if let Some(action) = actions[seat] {
                    apply_duel_action(&mut game, seat, action.0);
                } else {
                    game.destroy_tank(seat);
                    eliminated_at[seat] = Some(tick + 1);
                }
            }
        }

        let events = weapons.step(&mut game, tick);
        tick += 1;
        for event in events {
            match event {
                Event::Hit { owner, victim } => observe(MatchUpdate::Hit(Hit { tick, owner, victim }))?,
                Event::Destroy(seat) => eliminated_at[seat] = Some(tick),
                Event::RoundEnd(winner) => {
                    outcome = Some(winner.map_or(Outcome::AllEliminated, Outcome::Winner));
                }
                _ => {}
            }
        }
        // The engine's settlement countdown starts when one tank remains.
        // Earlier eliminations do not give surviving tanks extra match time.
        if rules.timed && outcome.is_none()
            && ((game.alive_count > 1 && tick >= DUEL_FRAMES)
                || tick >= DUEL_FRAMES + DUEL_GRACE_FRAMES)
        {
            outcome = Some(Outcome::TimeLimit);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ten_tanks_share_a_maze_and_a_death_does_not_finish_the_match() {
        let mut frames = 0;
        let result = play(12345, &[true; 10], |view, actions| {
            if view.tick == 0 {
                actions[3] = None;
            }
        }, |view| {
            assert_eq!(view.tanks.len(), 10);
            assert_eq!(view.tanks.iter().filter(|t| t.alive).count(), if view.tick == 0 { 10 } else { 9 });
            assert_eq!(view.tick, frames);
            frames += 1;
        });
        assert_eq!(result.outcome, Outcome::TimeLimit);
        assert_eq!(result.ticks, DUEL_FRAMES);
        assert_eq!(result.eliminated_at[3], Some(1));
        assert_eq!(frames, DUEL_FRAMES + 1);
    }
}
