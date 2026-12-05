use std::io::{self, BufReader, BufWriter};

use anyhow::{ensure, Context, Result};
use tank_ai_arena::protocol::{
    self, Incoming, Reply, FULL_FIELD_VERSION, MAX_OBSERVE_BYTES, TICK_HZ,
};

// Kimi's original source is preserved unchanged. Re-export its API at this
// binary crate root so the source can consume the same public observations.
pub use tank_ai::{Action, Bot, BulletView, Observation, TankView};

#[path = "../../contestants/kimi-v2/bot.rs"]
mod contestant;

const MAX_SEATS: usize = 10;

fn run() -> Result<()> {
    let mut input = BufReader::new(io::stdin().lock());
    let mut output = BufWriter::new(io::stdout().lock());

    let first = protocol::read_line(&mut input, MAX_OBSERVE_BYTES)?
        .context("missing init")?;
    let Incoming::Init {
        protocol_version,
        seat,
        tick_hz,
    } = serde_json::from_slice(&first)?
    else {
        anyhow::bail!("expected init");
    };

    ensure!(
        protocol_version == FULL_FIELD_VERSION && seat < MAX_SEATS && tick_hz == TICK_HZ,
        "invalid protocol-v2 init"
    );

    let mut bot = contestant::Kimi::new();
    protocol::write_reply(
        &mut output,
        &Reply::Ready {
            protocol_version: FULL_FIELD_VERSION,
        },
    )?;

    let mut expected_tick = 0;
    while let Some(line) = protocol::read_line(&mut input, MAX_OBSERVE_BYTES)? {
        match serde_json::from_slice(&line)? {
            Incoming::Observe { tick, observation } => {
                let view = observation.borrow();
                ensure!(
                    tick == expected_tick
                        && tick == view.tick
                        && seat == view.seat
                        && view.seat < MAX_SEATS
                        && (2..=MAX_SEATS).contains(&view.tanks.len()),
                    "observation tick, seat or full-field size mismatch"
                );
                expected_tick += 1;
                let (throttle, turn, fire) = bot.decide(&view).components();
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
