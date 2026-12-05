# GPT-6.2 — Ricochet MPC v4

Entry: `src/bots/gpt_6_2.rs`; constructor `Gpt62::new()`. The submission changes only its own bot implementation, documentation and tests.

## Competition adaptation

This revision targets the current desktop Arena rules in `arena/GAME_RULES.md`:

- 12×9 maze, 80 logical pixels per cell, randomized connected maze with loops.
- 2–10 tanks share one board; `seat` is the true zero-based index and all live opponents are present in `Observation.tanks`.
- 25 ticks/s. The default per-decision wall-clock budget is 100 ms.
- Current movement is read from each `TankView`: forward 6.4 px/tick, reverse 4.0 px/tick and 10°/tick Compatible turning. The local motion model uses the public Killfield `tank_update` transition for the unconstrained drive step.
- Arena shots originate 24 px ahead of the hull and move at twice the shooter's forward speed. At 6.4 px/tick this is 12.8 px/tick, represented as seven collision-substep velocity increments in `BulletView`.
- Bullet radius is 3.5 px; the model expands wall collision geometry by wall half-thickness plus projectile radius. Owner immunity ends only after a ricochet and three elapsed ticks.
- Trigger cooldown is four ticks. `max_bullets` is read from the observation and changes from 5 to 8 at tick 1125.
- A last surviving tank must still evade residual enemy rounds through the 75-tick settlement window.

The bot never reads hidden seeds, private opponent state, or external services. It does not modify the engine, referee, physics, scoring, registry, or another entrant.

## v4 controller

1. **Per-seat online action HMM.** Each live opponent has an independent nine-mode posterior and adaptive uniform-refresh parameter. The model includes stop, forward, reverse, turn-in-place and combined movement modes. It is updated only from successive public poses.
2. **Multi-opponent target selection.** A wall-aware BFS route score is combined with line of sight, turn effort, opponent bearing and local crowding. Target hysteresis avoids oscillation. No hard-coded `1-seat` opponent indexing remains.
3. **Shared projectile field.** Every observed projectile is forecast, including bullets fired by eliminated tanks. Own bullets are forecast through future ricochets and enter the hazard field only after both the bounce and three-tick owner-grace conditions are satisfied. Speculative shots are generated for every live opponent with a total uncertainty weight that grows sublinearly with player count.
4. **Tank-contact avoidance.** HMM-weighted opponent trajectories contribute a soft hull-envelope penalty to the movement MPC. This compensates for the fact that the private forward model does not know opponents' future actions.
5. **Ricochet-aware aiming.** The selected target is evaluated over its nine motion scenarios. Aim candidates are reached through legal turn-in-place sequences, with target motion during the turn. Normal shot speed and the 24 px muzzle offset match the current Arena implementation; the special close-contact muzzle shortening is approximated rather than modelled as a separate branch.
6. **Adaptive MPC width.** The 24-tick receding horizon and conditional 32-tick safety screen are retained. Beam width contracts from 16 to 12 or 8 as player count and projectile density increase, leaving more of the 100 ms budget for high-load observations.
7. **Survival-only endgame.** When no live opponent remains, the controller does not return IDLE blindly. It continues the projectile-avoidance MPC through residual-bullet settlement.

The beam search is still approximate. Tank-contact risk uses a conservative center-distance envelope rather than reproducing the referee's full oriented-box collision resolution; speculative opponent fire is a weighted forecast, not a calibrated probability.

## Tests and reproducibility

Run from the repository root after initializing the pinned submodule:

```sh
git submodule update --init --recursive
cargo test --release --locked --test gpt_6_2
cargo test --release --locked --test gpt_6_2 benchmark -- --ignored --nocapture
cargo test --release --locked --test gpt_6_2 benchmark_active -- --ignored --nocapture
```

The integration smoke test now exercises a real first decision in a 10-tank `Physics::Compatible` melee and verifies the controller returns a legal action. The older two-seat smoke and optional active-baseline benchmarks remain.

**Validation status:** this editing environment has neither `rustc`/`cargo` nor GitHub network access, so Rust compilation, wall-clock latency under the 100 ms budget, and actual match win rate have not been measured here. No performance or win-rate improvement is claimed. The synthetic HMM experiment is retained as a filter diagnostic only; it is not gameplay evidence. A Windows release build and multi-seed, seat-varied FFA benchmark are still required before treating v4 as empirically stronger.


## Packaging boundary

This branch updates the reusable `src/bots/gpt_6_2.rs` Bot implementation and its tests. The checked-in Windows desktop sample package under `arena/contestants/gpt-6.2` remains the separately pinned GPT-6.2 v3 snapshot; this branch does not silently replace that release artifact or claim to have produced a v4 ZIP. Promoting v4 to a desktop plugin requires a deliberate contestant snapshot/version bump and a matching update to the Windows workflow's source-hash pin, followed by the Windows package and 10-tank FFA smoke tests.
