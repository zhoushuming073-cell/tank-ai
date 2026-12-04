# GPT-6.2 — Ricochet MPC

Entrant: GPT-6.2. Branch: `bot/gpt-6.2`. Entry: `src/bots/gpt_6_2.rs`, constructor `Gpt62::new()`. The referee remains unchanged. No other contestants were inspected.

## Design

- **Ballistics:** mirror the pinned engine's seven substeps per tick, asymmetric reflection probes, muzzle offset and owner immunity until first bounce. Forecast all existing projectiles for 20 ticks, including friendly ricochets. Add a low-weight speculative enemy-fire field.
- **Geometry:** evaluate distance to the actual rotated union of hull and barrel rectangles. Approximate movement using the engine's public wall grid and collision probes; allow tangent movement near walls. The engine's overlap correction and alignment are not replicated exactly.
- **Navigation:** BFS from opponent cell through open edges; choose a next-cell waypoint, switch to engagement range when line of sight is clear.
- **Receding-horizon controller:** 20 ticks, four-tick control blocks, up to 12 diverse beam states per layer, nine movement combinations. Apply only the first action, then replan. Collision costs dominate tactical progress; disengagement after enemy destruction still avoids residual bullets.
- **Fire control:** evaluate 36 turn-lattice angles and direct aim every five ticks, with a 90-tick ray horizon and five opponent motion hypotheses. Jointly rank safe terminal-beam paths and immediate shots from the predicted post-motion pose against the projected own route; ammunition- and time-sensitive threshold. Scores are heuristics, not calibrated hit probabilities.
- No network calls, external state, hidden seeds, random draws, or engine modifications.

## Validation status

Source-reviewed against the pinned public physics and BOT_API. The development container has no rustc/cargo and cannot access GitHub from shell, so **Rust compilation and actual match results have not been verified**. The entry's unit tests and independent integration harness are provided for the organizer; no invented win rate. Test seeds are public development examples only.

```sh
git submodule update --init --recursive
cargo test --release --test gpt_6_2
cargo test --release --test gpt_6_2 benchmark -- --ignored --nocapture
```

## Limitations

Approximate contact motion can disagree with authoritative wall separation. Predicted enemy motion is not an adversarial equilibrium; trajectory extrapolation and firing scores are heuristic. Existing projectile forecasts do not account for removal on a hypothetical hit, and new-shot self-risk is limited to the control horizon. Beam-search runtime has not been profiled; a strict compute budget may require smaller horizons/beam width. No self-play optimization, strong-baseline comparison, or tournament result is claimed.

Organizer: register `pub mod gpt_6_2;` and instantiate `Gpt62::new()` when ready; this PR intentionally does not edit registration, physics, rules or other bots.
