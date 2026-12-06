//! Protocol adapter for the DeepSeek-V4.1-Flash contestant.
//!
//! The algorithm in `contestants/deepseek-v4.1-flash/bot.rs` is the original
//! in-process bot, unchanged apart from living outside the `tank-ai` crate. It
//! speaks the `Bot` trait; this file wraps that trait in the JSON-lines wire
//! protocol Arena expects (`init` / `ready` / `observe` / `action` / `stop`).
//!
//! The re-export below is what lets the contestant source keep its original
//! `use crate::{Action, Bot, Observation, TankView};` line: inside this binary
//! crate, `crate::` is the root of *this* file, so the name has to exist here.

use std::io::{self, BufReader, BufWriter};

use anyhow::{ensure, Context, Result};
use tank_ai_arena::protocol::{
    self, Incoming, Reply, FULL_FIELD_VERSION, MAX_OBSERVE_BYTES, TICK_HZ, VERSION,
};

/// Ten tanks is the widest lobby the arena seats.
const MAX_SEATS: usize = 10;

// The unchanged contestant source imports these names from its crate root.
pub use tank_ai::{Action, Bot, BulletView, Observation, TankView};
#[path = "../../contestants/deepseek-v4.1-flash/bot.rs"]
mod contestant;

fn run() -> Result<()> {
    let mut input = BufReader::new(io::stdin().lock());
    let mut output = BufWriter::new(io::stdout().lock());

    let first = protocol::read_line(&mut input, MAX_OBSERVE_BYTES)?.context("missing init")?;
    let Incoming::Init {
        protocol_version,
        seat,
        tick_hz,
    } = serde_json::from_slice(&first)?
    else {
        anyhow::bail!("expected init");
    };
    // v1 is a two-hull projection and v2 is the whole field. The manifest
    // declares v1, which is what the host will send, but answering v2 costs
    // nothing and means a host that upgrades the seating does not get a fault
    // out of a bot that can already read a full field.
    ensure!(
        (protocol_version == VERSION || protocol_version == FULL_FIELD_VERSION)
            && seat < MAX_SEATS
            && (protocol_version != VERSION || seat < 2)
            && tick_hz == TICK_HZ,
        "invalid init"
    );

    // One instance per round, created from the seat the host assigned.
    let mut bot = contestant::DeepSeekV41Flash::new();
    protocol::write_reply(
        &mut output,
        &Reply::Ready { protocol_version },
    )?;

    let mut expected_tick = 0;
    while let Some(line) = protocol::read_line(&mut input, MAX_OBSERVE_BYTES)? {
        match serde_json::from_slice(&line)? {
            Incoming::Observe { tick, observation } => {
                ensure!(
                    tick == expected_tick && tick == observation.tick && seat == observation.seat,
                    "observation tick or seat mismatch"
                );
                expected_tick += 1;
                let (throttle, turn, fire) = bot.decide(&observation.borrow()).components();
                protocol::write_reply(
                    &mut output,
                    &Reply::Action {
                        tick,
                        throttle,
                        turn,
                        fire,
                    },
                )?;
            }
            Incoming::Stop => return Ok(()),
            Incoming::Init { .. } => anyhow::bail!("duplicate init"),
        }
    }
    anyhow::bail!("host closed input before stop")
}

fn main() {
    if let Err(error) = run() {
        eprintln!("{error:#}");
        std::process::exit(1);
    }
}
