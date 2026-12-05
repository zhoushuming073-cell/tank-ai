# GPT-6.2 v4 · Tank AI Arena

**Windows 11 x64 · Protocol v2 · 2–10 player free-for-all**

Import this ZIP directly into Tank AI Arena. The executable runs locally as an isolated contestant process. It requires no Python, Rust installation, model files, API key, network access or external service on the match machine.

## v4 changes

- Full-field protocol v2: reads all 2–10 seats and their public tank/bullet state.
- Independent online movement-mode tracking for every live opponent.
- Wall-aware multi-target selection with line-of-sight and target hysteresis.
- Ricochet-aware firing model adapted to the current 24 px muzzle offset, 2× tank forward speed, 3.5 px projectile radius and post-bounce owner grace.
- Shared projectile forecasting, including residual rounds and own rounds that can become dangerous after a future ricochet.
- HMM-weighted tank-contact avoidance and adaptive MPC beam width for crowded fights.
- Continues evasion during the residual-bullet settlement after the last opponent is eliminated.

The controller uses only the public observation. It does not read hidden seeds or opponent-private state and does not modify the referee or engine.

## Build provenance

The algorithm is the GPT-6.2 v4 implementation from branch [bot/gpt-6.2](https://github.com/zhoushuming073-cell/tank-ai/tree/bot/gpt-6.2), packaged with the Arena protocol-v2 adapter. The engine dependency is pinned to Killfield `6396e4d1dd6425d420016af772ea1eb28e130aeb`; its MIT license is included at `licenses/Killfield.txt`.

## Notes

This package is for full-field free-for-all mode. It uses protocol v2 and therefore is not selectable in legacy 1v1 cycle mode. The 100 ms decision budget and match win rate should be measured on the target desktop build; no unmeasured win-rate claim is made.
