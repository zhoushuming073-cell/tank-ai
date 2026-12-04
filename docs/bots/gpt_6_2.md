# GPT-6.2 — Ricochet MPC v3

Entry: `src/bots/gpt_6_2.rs`; constructor `Gpt62::new()`. Only the entrant and its own documentation/tests are in scope.

## Mathematical model and changes from v1

- State x=(position, heading), action (throttle, turn, fire) in the engine's discrete action set. Transition F is the actual public `tank_update` function applied to an independent scratch Game. Its wall grid and tank kinematics come exclusively from the public observation; the scratch seed is a fixed unrelated constant, no true game RNG, internal opponent policy, or hidden state is accessed. The scratch simulation never calls Game::step or fires. This removes the previous approximate wall-slide and rotation-snap model.
- Known bullets: exact seven-substep ricochet update, owner immunity until bounce, time-indexed rotated hull/barrel distance. The search first maximizes earliest predicted known-projectile collision time (SAFE_H+1 means no collision found), then minimizes accumulated danger and tactical costs. Speculative enemy fire remains soft, not an unconditional constraint. This is a conservative forecast; projectile removal after hypothetical hits is not simulated.
- V2 baseline: horizon 24 ticks (0.96 s); action block lengths [1,3,4,4,4,4,4], width 16, receding horizon. The first tick is separately optimized; different initial actions are preserved in geometric pruning. An eight-tick terminal screen tests nine constant-control continuations when known bullets remain, giving a conditional 32-tick safety horizon. Speculative shots originate from exact predicted post-motion poses and respect the trigger release delay. Beam search remains approximate and does not prove global or recursive feasibility.
- V2 baseline opponent action inference: nine legal movement modes. Predicted observation error E_i = (position_error/(0.035*scale))² + (angle_error/4°)²; posterior proportional to (0.8 p_i + 0.2/9) exp(-E_i/2). This is a finite-mode Bayesian filter inspired by IMM, not the original IMM Kalman algorithm. Nine scenarios include reverse/rotation-only; after eight ticks hold throttle and straighten. Scenario scoring mixes 65% posterior and 35% uniform to hedge switching; weights are not calibrated probabilities.
- Shot objective: first hit, time discount, small near-miss credit, no credit after the first predicted hit for that scenario. The target advances on the firing tick before the projectile's first movement. A candidate shot with predicted self-hit on the committed forecast prefix is rejected; long-horizon self-safety is not guaranteed. V2 aim sampled the absolute turn lattice, current angle and direct bearing; V3 uses the reachable-angle procedure below. Shooting can select a different safe beam trajectory; cannot sacrifice known-hit time for shooting.
- BFS maze routing and approach/engagement objectives retained. The known-bullet constraint is lexicographic, not an arbitrary 250-point tradeoff.

## Literature and relevance

1. Fox, Burgard & Thrun (1997), *The Dynamic Window Approach to Collision Avoidance*, IEEE Robotics & Automation Magazine. https://publications.ri.cmu.edu/the-dynamic-window-approach-to-collision-avoidance — feasible control-space trajectories rather than unconstrained velocity commands.
2. Phillips & Likhachev (2011), *SIPP: Safe Interval Path Planning for Dynamic Environments*, ICRA. https://publications.ri.cmu.edu/sipp-safe-interval-path-planning-for-dynamic-environments — time-indexed safety, not a claim to implement SIPP.
3. Mayne, Rawlings, Rao & Scokaert (2000), *Constrained model predictive control: Stability and optimality*, Automatica 36(6), 789–814. https://experts.illinois.edu/en/publications/constrained-model-predictive-control-stability-and-optimality/ — constrained receding-horizon control; finite beam search has no stability theorem here.
4. Blom & Bar-Shalom (1988), *The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients*, IEEE TAC 33(8), 780–783. https://research.tudelft.nl/en/publications/the-interacting-multiple-model-algorithm-for-systems-with-markovi/ — inspiration for switching action-mode inference.
5. *A Robust Scenario MPC Approach for Uncertain Multi-Modal Obstacles*. https://research.chalmers.se/en/publication/519230 — multimodal trajectory scenarios rather than one extrapolated path.

These are adaptations based on abstracts/publication records, not claims that the game-specific controller inherits the papers' guarantees.

## Reproduction and validation

```sh
git submodule update --init --recursive
cargo test --release --test gpt_6_2
cargo test --release --test gpt_6_2 benchmark -- --ignored --nocapture
```

Added tests for risk-order priority, control-block horizon and posterior recovery of forward motion; previous ricochet and integration tests retained. Source-level review only: the container has no rustc/cargo and GitHub DNS is unavailable, so Rust compilation, benchmark latency, and actual match results remain unverified. No claim of increased measured win rate. Strong baselines, seat-swapped hidden seeds, confidence intervals and matched-budget v1/v2 ablation are needed before declaring improvement. Exact motion simulation and wider search may cost more; profile before competition. No other entrants were inspected or modified.


## V3 changes

- **Adaptive action HMM (online EM):** replace the fixed 0.20 refresh probability with q in [0.03,0.75]. Let L_i be the mode likelihood; z=sum_i[(1-q)p_i+q/9]L_i. The conditional expected refresh event is r=q mean(L)/z, then q'=clip(0.96q+0.04r). This is a one-parameter online EM approximation, not an exact Bayesian posterior over q. A refresh can select the same mode. Only past/current observations inform the update.
- **Warm-start MPC:** shift the preceding selected per-tick action sequence and re-evaluate under the current wall geometry and bullet forecast. It enters the terminal candidate set without intermediate beam pruning. No claim of recursive feasibility; the candidate never bypasses lexicographic risk ordering.
- **Time-consistent aim:** use actual reachable stationary-turn poses in both directions, up to 18 ticks, evaluate target motion during the turn, discount delayed shots. Firing still uses current post-motion pose and the chosen path. Aim forecasting is heuristic and may favor stationary rotation over move-and-turn.
- **Efficiency:** fixed-size pose/control arrays (no per-node Vec allocation), reuse block-end tactical value, squared-distance rejection before shape distance, deterministic fixed-point shortcut for enemy rollouts after their turn phase. Exact runtime savings need profiling; warm-start and aim anticipation add work.
- Existing v2 exact local physics, ricochets and terminal safety screen retained.

### Executed synthetic experiment (not Rust or gameplay)

Python/NumPy RNG seed 30, 40 independent trajectories of 250 observations per regime, nine action means (throttle distance 0/4/-2.5; angle -10/0/10 degrees), independent Gaussian observation noise sigma=(1.75,4), true action refresh picks uniformly among nine modes. Compare fixed q=.20 with adaptive q above. Both filters receive exactly the same observations. This is a simplified open-space two-feature emission surrogate; not the exact game's collision or observation distribution. The adaptation formula was selected after an exploratory alternative was evaluated, so results are exploratory, not held-out confirmation.

| true refresh probability | fixed accuracy | adaptive accuracy | fixed log loss | adaptive log loss |
| --- | ---: | ---: | ---: | ---: |
| .05 | .9200 | .9347 | .242898 | .202488 |
| .20 | .8260 | .8243 | .472046 | .476092 |
| .50 | .6895 | .7050 | .806076 | .756086 |

The middle regime slightly worsens; the gain is in adaptation to low/high switching. No win-rate claim. Reproduction: `python tests/gpt_6_2_filter_experiment.py` (NumPy required). Rust tests are authored but not executed; environment has no cargo/rustc, and shell GitHub DNS fails. Strong-baseline head-to-head and V2/V3 timing tests are still required. No referee, registry, or other entries modified.

### Independent synthetic replication (seed 20261204)

Same locked experiment, different independent random stream, 10,000 observations per regime:

| true refresh | fixed accuracy | adaptive accuracy | fixed filtering log loss | adaptive filtering log loss |
| --- | ---: | ---: | ---: | ---: |
| .05 | .9111 | .9236 | .274437 | .234367 |
| .20 | .8155 | .8136 | .485645 | .489920 |
| .50 | .6857 | .7020 | .809781 | .761557 |

Replicates the low/high-regime gain and middle-regime tradeoff. Filtering loss is measured after the current observation, not an out-of-sample next-action predictive score. Run `python tests/gpt_6_2_filter_experiment.py 20261204`. This is independent simulation randomness, not independent real match evidence.

Added an optional timed benchmark versus two independently written simple policies (direct chaser and sweeping shooter), with seat swaps. These baselines are diagnostic, not a substitute for V2 or other entrants. Execute `cargo test --release --test gpt_6_2 benchmark_active -- --ignored --nocapture`. Not yet executed.
