use std::io::{self, BufReader, BufWriter};

use anyhow::{ensure, Context, Result};
use tank_ai_arena::protocol::{self, Incoming, Reply, MAX_OBSERVE_BYTES, TICK_HZ, VERSION};

// Gemini's original module imports these names from its crate root.
// The test-only exports also allow its embedded reproducibility tests to run.
pub use tank_ai::{Action, Bot, BulletView, Observation, TankView};
pub use tank_ai::{play, tournament, ResultKind};
pub mod bots {
    pub use tank_ai::bots::Idle;
}

#[path = "../../contestants/gemini/bot.rs"]
mod contestant;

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
        protocol_version == VERSION && seat < 2 && tick_hz == TICK_HZ,
        "invalid init"
    );

    let mut bot = contestant::Gemini::new();
    protocol::write_reply(
        &mut output,
        &Reply::Ready {
            protocol_version: VERSION,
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
                let observation = observation.borrow();
                ensure!(
                    observation.tanks.len() == 2,
                    "Gemini Aegis-Oracle requires the protocol-v1 two-tank observation"
                );
                expected_tick += 1;
                let (throttle, turn, fire) = bot.decide(&observation).components();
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
