use std::io::{self, BufReader, BufWriter};

use anyhow::{ensure, Context, Result};
use tank_ai_arena::protocol::{
    self, Incoming, Reply, FULL_FIELD_VERSION, MAX_OBSERVE_BYTES, TICK_HZ,
};

// The contestant source imports these names from its crate root.
pub use tank_ai::{Action, Bot, Observation, TankView};
#[path = "../../contestants/gpt-6.2/bot.rs"]
mod contestant;

const MAX_SEATS: usize = 10;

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
    ensure!(
        protocol_version == FULL_FIELD_VERSION && seat < MAX_SEATS && tick_hz == TICK_HZ,
        "invalid init"
    );
    let mut bot = contestant::Gpt62::new();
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
