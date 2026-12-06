# Doubao — model-predictive tank controller

## 1. Design goal

Win duels. The controller is built around one conviction: a shot is worth taking
only when the simulator proves it lands. Every strategic decision is therefore
backed by a forward model that reproduces the pinned Killfield engine rather
than by hand-tuned heuristics or proximity thresholds.

Only public `Observation` data is consumed. No engine, physics constant,
referee, scoring rule or opponent file is modified. The single non-bot change is
a read-only `Action::code()` accessor on the host crate's wrapper type, needed
to feed an action index back into the engine inside tests.

## 2. Architecture

The bot is a strict-priority controller stacked on a private, bit-faithful
reimplementation of the engine physics.

```text
Observation
   │  rebuild private Sim (two tanks, all live rounds, settlement counters)
   ▼
┌──────────────────────────────────────────────────────────┐
│ 1. Shot layer      solve_shots  → verified direct line?  │
│ 2. Threat layer    under_threat → beam-search evasion    │
│ 3. Navigation      NavGraph/Dijkstra → waypoint field    │
└──────────────────────────────────────────────────────────┘
   │  controller: survival → kill → navigation
   ▼
Action (one of the 18 legal discrete actions)
```

### 2.1 Private physics (the foundation)

`WallMap`, `STank`, `SBullet` and `Sim` mirror the engine's `WallGrid`,
`Tank`, `Bullet` and `Game` update loop:

- **Tank motion.** Five substeps per frame; forward `4.0·S/50`, reverse
  `2.5·S/50`, turn `10°` per frame; the discrete action is snapped to the
  ten-degree lattice at the end of a frame. Wall contact uses the same probe
  sets (`HIT_FRONT` six points including the two barrel-tip probes,
  `HIT_REAR`, `HIT_LEFT`, `HIT_RIGHT`), the same wall separation and the same
  tangent alignment/sliding, so a hull cannot freeze against a corner.
- **Bullets.** Seven substeps per frame at `4.5·S/50`, lifetime 250, edge
  (trigger) firing, a freshly spawned round held stationary on its first frame,
  and the asymmetric two-probe reflection that flips the y/x velocity
  components. A round is harmless to its owner until the first bounce and is
  removed the instant it hits a tank.
- **Settlement.** The end-count state machine (125 → 50 frozen → 0 clear),
  per-tank cap of five rounds, and the frame ordering (both tanks update, then
  bullets) are reproduced exactly.

This layer is not assumed correct — it is pinned by the
`physics_parity_with_engine` test (see §5).

### 2.2 Shot layer — verified direct fire

`solve_shots` evaluates all 36 ten-degree lattice headings. For each heading it
runs two independent traces:

1. **Stationary scan** (`stationary_scan`). Existing rounds are cleared, the
   hull is posed at the heading, a round is spawned, and both tanks hold while
   the round flies its full lifetime. The trace records whether the enemy is
   destroyed, after how many frames, the bounce count, and the closest approach
   to the enemy centre.
2. **Moving-enemy intercept** (`evaluate_heading`). The same round is flown
   while the enemy executes the controls inferred from the previous frame
   (`infer_enemy` recovers throttle from the displacement projected onto the
   enemy facing and turn from its rotation delta). This catches lines the enemy
   drives into even though the stationary trace misses.

A heading is accepted **only when a zero-bounce round is simulated to destroy
the target**. Stationary direct hits score `9000 − time`, moving intercepts
`8500 − time`, so the fastest verified line wins. Two hard constraints shape
the policy:

- **One round in flight at a time** (`MAX_OWN_INFLIGHT = 1`). The trigger is
  consumed only when no owned round is live, which keeps every shot deliberate
  and makes the outcome of each round observable before the next is planned.
- **No speculative rounds.** Bank shots (`ENABLE_BANK`) and near-miss volume
  (`ENABLE_NEAR`) are fully implemented but switched off. The machinery for
  them — including the conservative `free_flight_suicide` gate that moves the
  enemy away and checks whether a ricochet can return to the owner across hold/
  drive/reverse continuations — is retained for the disabled branches.

The direct-line branches deliberately do **not** pass through the
free-flight gate: a verified zero-bounce round reaches the target on a clear
straight line and is removed on impact, so the "enemy vanishes and the round
ricochets back" scenario does not apply. Applying that gate to direct fire was
measured to reject every usable heading in tight corners and is the defect
described in §4.

### 2.3 Threat layer — predictive evasion

`predict_hit_if_hold` clones the simulation and rolls the hull with no controls
for `EVADE_HORIZON = 20` frames. If any hostile round (enemy-owned, or any
round after a bounce) destroys the hull along its reflecting polyline, the tank
is considered under threat. This is a sound predictive trigger, not a proximity
test.

When threatened, `evasive_action` runs a beam search over nine primitive
maneuvers (drive/reverse, turn in place, arc combinations, hold):

- beam width 12, depth 12, every node advanced with the real engine ordering;
- surviving nodes are ranked by the worst-case minimum bullet clearance
  accumulated down the branch, dead nodes by how late they die;
- only the first action is returned — the controller re-plans next frame and
  tracks the moving projectile, which lets it compose maneuvers (turn, then
  drive) that a single held action cannot express.

### 2.4 Navigation — recovered cell graph and Dijkstra

`NavGraph::build` reconstructs cell connectivity purely from the public wall
strokes. Each shared horizontal/vertical edge is probed at three points
(`open_h`/`open_v`); a single blocked probe closes the edge, so the inflated
wall ends that intrude into non-integer-spaced cells are respected and the
graph never routes through a wall. Cells may legitimately end up isolated
(degree zero).

`full_field` runs Dijkstra from the enemy cell over the explicit adjacency.
Dead-end cells (degree ≤ 1) carry a mild 1.35 cost that breaks ties away from
traps without detouring around the only path to a goal that itself sits in a
dead end. Each reachable cell stores the first hop toward the enemy, which
`NavField` turns into a waypoint.

The low-level `drive_to` is a bearing follower: a ten-degree dead zone, and
throttle only once within 45° of the bearing. Wall sliding is left to the
engine's contact resolution rather than a one-step rejection filter, so the
hull keeps moving and never oscillates.

### 2.5 Engagement and the priority controller

`engage` keeps the hull stationary only on the exact firing frame and while a
large alignment error must be removed:

- alignment error ≤ 5° and the weapon is ready → fire;
- aligned but unable to fire (re-arming, in-flight cap) → keep driving to the
  waypoint instead of sitting still;
- error > 45° → turn in place; otherwise drive forward while turning.

`controller` enforces the order **survival → kill → navigation**: evade if
under threat, hold `[0,0,0]` and never fire again once the enemy is down (a
post-kill round can only ricochet and self-kill during the end window), engage
when a verified line exists, and otherwise follow the Dijkstra waypoint.

## 3. Why the conservative policy

Richer firing modes were prototyped and measured before being disabled:

- multi-round volleys and near-miss gates raise raw round count but lower the
  win rate, because the hull stops to aim low-confidence shots and the extra
  ricochets add self-kill risk;
- bank shots, even behind the free-flight safety gate, trade a reliable direct
  line for a low-probability ricochet and make the tank a stationary target;
- geometric straight-line rewards and strict single-step move filters conflict
  with maze routing and were replaced by the graph + bearing follower.

The resulting policy — navigate cleanly, fire only proven direct rounds, dodge
predictively — maximises the probability that every released round converts
into a kill while keeping self-kills at zero.

## 4. Defect fixed during development

A point-blank timeout was observed on a corner maze: the tank drove into a
position overlapping the stationary enemy and then spun in place for the rest
of the duel without firing, ending in a 750-frame draw. Instrumentation showed
that verified zero-bounce headings existed, but the free-flight self-kill gate
rejected every one of them, because in a corner a round that hypothetically
misses does bounce back to the owner. Restricting that gate to the disabled
bank/near-miss branches and accepting simulated direct hits directly restores
firing; the tank now stops at a clean range and wins that duel well inside the
frame limit.

## 5. Test results

`cargo build --release` completes with **zero warnings**. `cargo test
--release` runs five tests, all passing:

| Test | What it verifies | Result |
| --- | --- | --- |
| `physics_parity_with_engine` | private Sim vs. real engine over five seeds and 180 frames of random legal actions; positions, rotation, ammo, trigger and every bullet field agree within `1e-6` | pass |
| `beats_idle_consistently` | full duels against the stationary `Idle` bot on six seeds (11, 22, 33, 44, 55, 66) all end in seat-0 wins | pass |
| `decisions_are_valid_through_full_game` | a seven-game tournament (seed 777) against `Idle` returns 6 wins and 0 draws with only legal actions | pass |
| `action_mapping` | host action index mapping | pass |
| `idle_draw` | host idle/draw behaviour | pass |

Beyond the in-crate tests, an external sweep of **60 distinct seeds against the
stationary opponent returned 60 wins, 0 losses and 0 draws** (the sweep harness
was removed before the final commit). Across all measured runs there were no
self-kills.

## 6. Known limitations

- **Heading granularity.** Candidates are restricted to the ten-degree lattice,
  matching the controller's snap grid; a verified line that falls between two
  lattice headings is not represented.
- **Enemy motion model.** The intercept assumes the enemy repeats its last
  inferred controls; a deliberately feinting opponent is only handled by the
  per-frame re-plan and evasion, not by an explicit game-theoretic model.
- **No learned policy.** The bot relies entirely on forward simulation and
  search; it does not adapt parameters from accumulated match history.
- **Compute profile.** Each frame runs multiple full-physics rollouts (36
  headings, each up to 150 frames, plus a 12×12 evasion beam). This is
  permitted while the engine has no hard resource budget, but would be the
  first thing to trim if a per-frame budget is introduced.
