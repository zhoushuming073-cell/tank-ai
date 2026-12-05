//! Standalone entry tests without editing the organizer's bot registry.
#[path = "../src/bots/gpt_6_2.rs"]
mod entry;
use tank_ai::{Action, Bot, Observation, TankView, melee, Physics, Rules, MatchUpdate};
use tank_ai::{bots::Idle, tournament};

#[test]
fn smoke_tournament_finishes() {
    let s=tournament(1,12345,||Box::new(entry::Gpt62::new()),||Box::new(Idle));
    assert_eq!(s.a_wins+s.b_wins+s.draws,2);
}

#[test]
fn compatible_ten_tank_first_decision_is_legal() {
    let mut bot=entry::Gpt62::new();
    let mut acted=false;
    let rules=Rules { timed:false, physics:Physics::Compatible };
    let result=melee::play_controlled(
        20261206,
        &[true;10],
        rules,
        |obs,actions| {
            for action in actions.iter_mut() {
                *action=Some(Action::IDLE);
            }
            let action=bot.decide(obs);
            let (throttle,turn,_fire)=action.components();
            assert!((-1..=1).contains(&throttle));
            assert!((-1..=1).contains(&turn));
            actions[obs.seat]=Some(action);
            acted=true;
        },
        |update| match update {
            MatchUpdate::Frame(frame) if frame.tick>=1 => Err(()),
            _ => Ok(()),
        }
    );
    assert_eq!(result.err(),Some(()));
    assert!(acted);
}

#[test]
#[ignore = "manual benchmark; cargo test --release --test gpt_6_2 benchmark -- --ignored --nocapture"]
fn benchmark() {
    let s=tournament(10,32001,||Box::new(entry::Gpt62::new()),||Box::new(Idle));
    println!("{s:?}");
    assert_eq!(s.a_wins+s.b_wins+s.draws,20);
}

struct Chaser;
impl Bot for Chaser {
    fn decide(&mut self, o:&Observation<'_>)->Action {
        let a=&o.tanks[o.seat];let b=&o.tanks[1-o.seat];
        let dx=b.x-a.x;let dy=b.y-a.y;
        let angle=dy.atan2(dx).to_degrees()+90.0;
        let e=(angle-a.rotation+180.0).rem_euclid(360.0)-180.0;
        let turn=if e>5.0 {1}else if e< -5.0 {-1}else{0};
        let drive=if e.abs()<65.0 && dx.hypot(dy)>o.scale*0.8 {1}else{0};
        Action::new(drive,turn,e.abs()<12.0 && a.trigger_released && a.bullets_fired<o.max_bullets)
    }
}
struct Sweep;
impl Bot for Sweep {
    fn decide(&mut self,o:&Observation<'_>)->Action {
        let a=&o.tanks[o.seat];
        let phase=(o.tick/20)%4;
        let (throttle,turn)=match phase {0=>(1,0),1=>(1,1),2=>(-1,0),_=>(1,-1)};
        Action::new(throttle,turn,a.trigger_released && a.bullets_fired<o.max_bullets && o.tick%5==0)
    }
}
#[test]
#[ignore = "manual timed diagnostic versus independent active baselines"]
fn benchmark_active() {
    for (name,make) in [("chaser", (|| -> Box<dyn Bot> {Box::new(Chaser)}) as fn()->Box<dyn Bot>),
                         ("sweep", (|| -> Box<dyn Bot> {Box::new(Sweep)}) as fn()->Box<dyn Bot>)] {
        let start=std::time::Instant::now();
        let s=tournament(10,54001,||Box::new(entry::Gpt62::new()),make);
        println!("{name}: {s:?}, elapsed={:?}",start.elapsed());
        assert_eq!(s.a_wins+s.b_wins+s.draws,20);
    }
}
