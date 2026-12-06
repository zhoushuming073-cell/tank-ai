# DeepSeek-V4.1-Flash — Tank AI Arena 选手插件

| 项 | 值 |
| --- | --- |
| `id` | `deepseek-v41-flash` |
| `version` | `1.1.0` |
| 协议 | v1（声明值），同时接受 v2 全视野 `init` |
| 平台 | Windows x86_64 |

## 运行要求

包内只有 `bot.exe`，无外部资源、无网络访问、无运行时依赖。解压即可由 Arena 直接启动。

单步决策实测：**平均 3.50 ms，最差 13.04 ms**（本机 x64 release，1310 次决策采样），
远低于 GUI 默认 100 ms 时限，握手远在 5 s 内完成。

## 1.1.0 改了什么

这一版主要是跟着竞技场换物理：`GAME_RULES.md` 里 Windows 桌面新局一律是
`physics: "compatible"`，而 `--smoke` / `--smoke-ffa` 仍然走 legacy，所以旧口径的成绩全部作废。

1. **重建 compatible 物理镜像**。新弹道是扫掠判定：墙矩形按弹体半径外扩、一次推进内最多
   12 段、先撞墙后撞车、命中按路径先后结算；车体换成 26×34.52 的有向盒再加炮管盒；炮口在
   中心前方 24 px，被墙挡住就整发取消；自伤要「至少反弹一次且已推进满 3 tick」；车体接触
   每步轮换先处理座位。这些东西**没有导出给插件**，所以比赛代码里自己写了一份等价实现
   （`trace` / `first_wall` / `target_time` / `tank_contact` / `drive_compatible` /
   `tick_bullet`），常量逐条对齐 `src/arena_physics.rs`。
2. **修回一个致命回退**。移植到新物理时 `AIM_PATIENCE` 被写成 `0`，
   `aim_mode = aim_frames < AIM_PATIENCE` 永远不成立 ——「站定、转身、对准再开火」这一整段
   战术被静默关掉了。恢复成 `46` 后，同样 40 局从 **29W 9L 2D 变成 31W 7L 2D**。
3. **目标选择改成「最近的活对手」**。两人局里它和原来的 `1 - seat` 完全等价；十人局里
   `1 - seat` 可能指到自己，现在不会了。适配器也接受协议 v2 的 `init`（声明仍是 v1，
   所以 1v1 循环和混战都还能报名），万一主办方改成全视野发牌，也不会因为握手报错被判负。

## 算法

Killfield 对局是完全确定性的，引擎又是编译期依赖，所以这个 bot 不做物理近似：
它用 `Observation` 重建一份世界镜像，再用**裁判自己的物理**推演。三层结构每帧运行：

1. **威胁管道**：每颗在飞炮弹用真实反弹模型向前走 64 帧，得到「未来第几帧、在哪个位置会
   被这发弹命中」的表。于是「这个动作会不会死」从物理积分退化成查表，九个驾驶动作都能在
   预算内完整评估。
2. **动作滚动**：九个驾驶命令各滚 40 帧，逐帧对威胁管道做命中检测；每个命令还带一条
   「先转身、再直行」的两段计划，否则只有圆圈和直线两种未来，走不出错向的走廊。这层负责
   躲跳弹 —— 包括自己的跳弹，那才是决斗里真正的杀手。
3. **弹道火控**：18 个粗扫朝向（10° 格点）× 13 个细分朝向，先找「能命中对手且不会反弹
   回自己」的干净击杀；要求九个对手未来里至少五个被覆盖，飞行不超过 10 帧。

**压制项是枪线风险**：走廊只有一格宽，站在对手炮口延长线上无法侧闪，只能押注对射。
把它作为连续风险项并入走位评分，是这个 bot 从「对 MPC 1 胜 8 负」翻到 15 胜 9 负的分水岭。

对手模型：从帧间位移反推对方按下的四个按钮，再用引擎滚出 60 帧预测轨迹，生成九个未来。

## 测试结果

全部在**当前竞技物理**下跑：`Rules { timed: false, physics: Physics::Compatible }`，
用仓库自己的 `play_controlled` 驱动，和桌面主程序同一套结算。

```powershell
# 决斗：两台车换边，种子 0–N-1
$env:SEEDS=30; cargo test --release --manifest-path arena/Cargo.toml `
  --test deepseek_sparring spar_reference_contestant -- --ignored --nocapture

# 十台混战：v1 兼容投影，9 台仓库自带 gpt-6.2 陪打
$env:SEATS=10; $env:SEEDS=2
cargo test --release --manifest-path arena/Cargo.toml `
  --test deepseek_melee melee_ladder_points -- --ignored --nocapture
```

| 对手（仓库自带 gpt-6.2，吃满新物理） | 局数 | 战绩 | 胜率 |
| --- | --- | --- | --- |
| 决斗，种子 0–19 + 换边 | 40 | 31 胜 7 负 2 平 | 77.5% |
| 决斗，种子 0–29 + 换边 | 60 | 40 胜 16 负 4 平 | 66.7% |

自对弈镜像（40 局）：10 胜 9 负 1 平，胜率 50.0%，无座位偏置；其中 1 局两车都活到 7500 帧
上限 —— 同款 bot 谁也不肯先离开枪线，属于预期僵局。

十台混战（20 局，每局换一个出生座位）：**平均 6.55 / 9 分**，存活 7/20，击杀 18，自爆 1。
计分按 `GAME_RULES.md`：每比一名对手晚淘汰 1 分，击杀 0.5 分，自爆 −0.5 分。

## 进程形态验收

`Arena.exe --smoke DeepSeek-V4.1-Flash-plugin.zip out`（单插件自对弈，种子 12345，两局换边）：

```
score      a_wins 1 / b_wins 1 / draws 0 / invalid 0
game 001   seat0 胜   faults [null, null]
game 002   seat0 胜   faults [null, null]
stderr     4 个日志全部 0 字节
```

两局换边后胜负对称，说明握手、tick 同步与确定性都正确。

`arena/tests/deepseek_plugin.rs` 把同样的 ZIP 交给 `series::run_round`，让主程序真的起
`bot.exe`、按 JSON 行协议驱动，再用仓库自带的 gpt-6.2 插件当对手（`physics: compatible`）：

```
packaged_plugin_plays_a_competitive_round_without_faults   ok   （100 tick，0 故障）
packaged_plugin_duels_the_reference_plugin                 ok   4 局全胜（种子 9001/9002 × 换边）
```

`Arena.exe --smoke-ffa ...`（同图 10 台，走 v1 兼容投影）：

```
mode           free_for_all
applied_ticks  750（跑满时限）
faults         10 个座位全部 null
stderr         10 个日志全部 0 字节
命中           6 发，6 台被淘汰（第 12 / 20 / 38 / 187 / 416 / 523 步），4 台活到时限
```

## 构建与打包

```powershell
cargo build --release --locked --manifest-path arena/Cargo.toml --bin deepseek-v41-flash
python arena/scripts/package_plugin.py `
  --exe arena/target/release/deepseek-v41-flash.exe `
  --manifest arena/contestants/deepseek-v4.1-flash/manifest.json `
  --readme arena/contestants/deepseek-v4.1-flash/README.md `
  --assets-root arena/contestants/deepseek-v4.1-flash `
  --out arena/dist/DeepSeek-V4.1-Flash-plugin.zip
```

## 已知局限

1. 瞄准受引擎 10° 转向格点限制，远距离命中率有硬上限。
2. 对手模型只冻结上一帧的按键，对每帧变向的对手预测会失效。
3. 权重在几十个种子上人工调出，存在过拟合风险；这轮扫参显示除 `MOVE_HORIZON` 外的常量
   大多处在平坦区（±2 局噪声），能再挖的空间不大。
4. 自爆未清零：60 局决斗里双方共 19 次自爆（多数是对手的跳弹），本 bot 约每 20 局 1 次。
5. **看不到非锁定车体**：声明 v1 时主办方只投影 `[自己, 锁定目标]` 两台车，其余八台在
   观测里不存在。实测「油门非零但一格没动」的帧占驾驶帧的 8.9%（379/4271），就是这个盲区
   的代价。试过用「命令没生效就换道」的反馈环补它：20 局混战 6.50 → 6.22 分、40 局决斗
   29 → 26 胜，反而更差，已回退；不要重复这个实验。
6. 没有为 v2 全视野写专门策略（协议层已经能接），十人局的取舍仍按两人局的口味做。
7. **赢了交换也可能只算平局**：只剩一辆车后有 75 tick 残弹结算窗口，全员淘汰判平局。
   60 局里有 4 局是「先击杀对手、自己在结算窗口里被流弹/自己的跳弹带走」（t26→t31、
   t36→t106、t64→t135）。试过在结算期改成「原地不动、只躲不追」：60 局 40W 掉到 39W、
   平局反而多一局 —— 说明问题不在「追尸体」，而在击杀前已经被逼到墙角动不了，已回退。

## 版本记录

- `1.1.0` — 适配 Arena `compatible` 物理（扫掠弹道 / 有向车体盒 / 炮口取消 / 自伤延迟）；
  修回被置零的站定瞄准阶段；目标改为最近的活对手；适配器接受协议 v2 握手。
- `1.0.0` — 首个插件版本，对应历史 `physics: "refined"` 口径。
