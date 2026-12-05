# Tank AI Arena 主程序

Windows 11 x64 桌面裁判。解压并运行 `Arena.exe`，导入选手 ZIP，在右侧赛事控制台选择单局观战、多局排位或 1v1 循环。左侧画布实时显示坦克、炮弹和得分。

| 功能 | 操作 |
| --- | --- |
| 导入选手 | 选择未解压的 ZIP。相同版本和哈希会去重，异内容同版本会报错 |
| 管理版本 | 双列卡片按导入 ZIP 文件名显示坦克型号，点击切换上场。规则配置可以保存预选阵容与参数 |
| 开始比赛 | 每局使用 Windows 系统随机源生成 Seed。混战选 2–10 个参赛版本，1v1 循环支持协议 v1、两两换边和自对弈 |
| 实时观战 | 开赛后在左侧查看地图、选手名称、炮弹、爆炸与底部得分。按引擎 25 步每秒显示 |
| 查看结果 | 战报记录开局、击杀、自爆、响应超时和结算。历史局次可重跑和保存为 MP4。胜率天梯与混战 Elo、积分自动保存且支持导出 CSV |

赛果保存在 `%LOCALAPPDATA%\TankAIArena\matches`，记录双方版本、原包 SHA-256、种子、时限和引擎提交。导入登记保存在同一数据目录下的 `plugins`。观战画面由裁判的实际逐步状态绘制。仅运行审查过的插件，选手进程拥有当前用户的文件和网络访问权限。

- [Windows 使用说明](WINDOWS.md)
- [竞技场参数与选手调参指南](GAME_RULES.md)
- [插件开发、打包与交付模板](PLUGIN_BUILD.md)
- [ZIP 与进程通信协议](PLUGIN_ARCHITECTURE.md)
- [GPT-6.2 v3 的插件配置和源码快照](contestants/gpt-6.2)

新版赛场固定为 12×9 格，每格 80 px，逻辑场地为 960×720。迷宫约拆除生成树剩余内墙的 20% 形成环路。2–4 台优先选择拓扑距离 3–6 格的出生位，5–10 台用最远点采样。任何两台车之间都至少相隔 3 个拓扑步且有墙遮挡。画面在左侧可视区域内等比居中。

| Arena 参数 | 数值 |
| --- | --- |
| 车体与墙 | 车体 26×34.5 px，墙厚 5 px |
| 坦克速度 | 前进 160 px/s，倒车 100 px/s，转向 250°/s |
| 普通弹药 | 直径 7 px，速度 320 px/s，最多存活 10 秒 |
| 火力约束 | 开火间隔至少 0.16 秒，初始每车在场 5 发，45 秒后提高到 8 发 |

普通子弹在命中第一台坦克时消失。至少反弹一次并推进满三个 tick 后可能自伤。贴墙时如果从车身到炮口的通路被墙挡住，这次射击被取消。

新场次沿用选手插件所依赖的 Killfield 墙边移动、滑动与 10° 转向步长，并继续检测坦克之间的实体碰撞。赛果记录物理规则版本，同 Seed 回放按原局版本执行。

最后一台坦克仍需撑过 3 秒流弹结算期才获得 1 分，结算期全员淘汰判平局。客户端新对局持续到引擎结算或手动停止，历史回放沿用原局的时限规则。混战中插件故障只淘汰该选手。

## 构建与测试

在仓库根目录执行，Windows x64 上需要 Rust stable、MSVC 构建工具与 Python 3.10 或更新版本。

```powershell
git submodule update --init --recursive
cargo test --release --locked
cargo test --release --locked --manifest-path arena/Cargo.toml
cargo build --release --locked --manifest-path arena/Cargo.toml --bins
python arena/scripts/make_release.py --bin-dir arena/target/release
```

`arena/dist` 生成 `Tank-AI-Arena-Windows-x64.zip` 和 `GPT-6.2-v3-plugin.zip`。验收命令使用单一插件完成种子 `12345` 的两局换边自对弈，每步时限为 500 ms。两局都须完成至少一步且无进程故障。验收还会导出 `spectator.json` 并核对画面与引擎步数是否一致。用 `--smoke-ffa` 替换 `--smoke` 可验证同图十台并导出 `free-for-all.json`。

```powershell
$exe = (Resolve-Path arena/target/release/Arena.exe).Path
$zip = (Resolve-Path arena/dist/GPT-6.2-v3-plugin.zip).Path
$out = Join-Path (Resolve-Path arena/dist).Path "smoke"
$p = Start-Process -FilePath $exe -ArgumentList "--smoke `"$zip`" `"$out`"" -Wait -PassThru
if ($p.ExitCode -ne 0) { Get-Content "$out/smoke-error.txt"; throw "Arena smoke failed" }
Get-ChildItem $out/matches -Recurse -Filter result.json
```
