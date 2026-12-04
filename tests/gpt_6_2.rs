//! Standalone entry tests without editing the organizer's bot registry.
#[path = "../src/bots/gpt_6_2.rs"]
mod entry;
pub use tank_ai::{Action, Bot, Observation, TankView};
use tank_ai::{bots::Idle, tournament};
#[test]
fn smoke_tournament_finishes() {
    let s=tournament(1,12345,||Box::new(entry::Gpt62::new()),||Box::new(Idle));
    assert_eq!(s.a_wins+s.b_wins+s.draws,2);
}
#[test]
#[ignore = "manual benchmark; cargo test --release --test gpt_6_2 benchmark -- --ignored --nocapture"]
fn benchmark() {
    let s=tournament(10,32001,||Box::new(entry::Gpt62::new()),||Box::new(Idle));
    println!("{s:?}");
    assert_eq!(s.a_wins+s.b_wins+s.draws,20);
}
