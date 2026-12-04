pub use tank_ai::*;
mod contestant {
    include!(env!("CODEX_BOT_SOURCE"));
}
#[path = "first.inc"]
mod first;
#[path = "prior.inc"]
mod prior;
#[path = "rival.inc"]
mod rival;

use std::time::Instant;
struct Timed<'a> {
    inner: Box<dyn Bot>,
    samples: &'a mut Vec<u64>,
}
impl Bot for Timed<'_> {
    fn decide(&mut self, o: &Observation) -> Action {
        let start = Instant::now();
        let action = self.inner.decide(o);
        self.samples.push(start.elapsed().as_nanos() as u64);
        action
    }
}

#[test]
fn benchmark() {
    let maps: u32 = std::env::var("BOT_MAPS")
        .unwrap_or("500".into())
        .parse()
        .unwrap();
    let start: u32 = std::env::var("BOT_START")
        .unwrap_or("2100000".into())
        .parse()
        .unwrap();
    let version = std::env::var("BOT_VERSION").unwrap_or("new".into());
    for (name, make) in [
        ("idle", (|| Box::new(bots::Idle)) as fn() -> Box<dyn Bot>),
        ("pursuer", || Box::new(contestant::tests::Pursuer)),
        ("sweeper", || Box::new(contestant::tests::Sweeper)),
        ("first", || Box::new(first::Gpt6Codex::default())),
        ("pr1", || Box::new(rival::Gpt62::default())),
        ("prior", || Box::new(prior::Gpt6Codex::default())),
    ] {
        if version == "prior" && name == "prior" {
            continue;
        }
        if std::env::var("BOT_RIVAL").is_ok_and(|r| r != name) {
            continue;
        }
        let maps = if matches!(name, "pr1" | "prior") {
            maps.min(100)
        } else {
            maps
        };
        let mut times = Vec::new();
        let mut counts = [[0u32; 3]; 2];
        for seed in start..start + maps {
            for (seat, row) in counts.iter_mut().enumerate() {
                let inner: Box<dyn Bot> = match version.as_str() {
                    "new" => Box::new(contestant::Gpt6Codex::default()),
                    "prior" => Box::new(prior::Gpt6Codex::default()),
                    _ => panic!("unknown version"),
                };
                let mut bot = Timed {
                    inner,
                    samples: &mut times,
                };
                let mut other = make();
                let result = if seat == 0 {
                    play(seed, &mut bot, other.as_mut())
                } else {
                    play(seed, other.as_mut(), &mut bot)
                };
                let index = match (seat, result) {
                    (_, ResultKind::Draw) => 2,
                    (0, ResultKind::Seat0) | (1, ResultKind::Seat1) => 0,
                    _ => 1,
                };
                row[index] += 1;
            }
            if (seed - start + 1) % 100 == 0 {
                eprintln!("{version} {name} completed {} maps", seed - start + 1);
            }
        }
        times.sort_unstable();
        let n = times.len();
        let mean = times.iter().sum::<u64>() as f64 / n as f64 / 1000.;
        let quantile = |percent: usize| times[(n * percent).div_ceil(100) - 1] as f64 / 1000.;
        // Each map contributes one bounded observation: the mean of both seat wins.
        let win_rate = (counts[0][0] + counts[1][0]) as f64 / (2. * maps as f64);
        let radius = (40_f64.ln() / (2. * maps as f64)).sqrt();
        println!(
            "wins {:.1}% paired-map Hoeffding 95% [{:.1}, {:.1}]",
            100. * win_rate,
            100. * (win_rate - radius).max(0.),
            100. * (win_rate + radius).min(1.)
        );
        println!("{version} {name} seats={counts:?} calls={n} us(mean,p50,p95,max)={mean:.2},{:.2},{:.2},{:.2}",quantile(50),quantile(95),quantile(100));
    }
}
