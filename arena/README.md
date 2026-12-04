# Tank AI Arena 主程序

Windows 11 x64 桌面裁判。解压并运行 `Arena.exe`，导入选手 ZIP，默认勾选 **同图混战**。从名单里选 2–10 个参赛版本并开始比赛，左侧同一张地图会实时显示全部坦克和炮弹。取消同图混战可使用经典 1v1 换边模式。

| 功能 | 操作 |
| --- | --- |
| 导入选手 | 选择未解压的 ZIP。相同版本和哈希会去重，异内容同版本会报错 |
| 管理版本 | 混战名单及 1v1 下拉框列出已登记版本。单选一个版本可设为该选手的默认版本，新旧版本均可参赛 |
| 开始比赛 | 混战模式使用一个种子生成一张地图，所有选手从第一步同时出场。经典 1v1 按种子自动换边 |
| 实时观战 | 开赛后在左侧查看地图、选手名称、炮弹、爆炸与底部得分。按引擎 25 步每秒显示 |
| 查看结果 | 界面显示冠军、淘汰时间及插件故障。可打开赛果目录查看 JSON 和各编号 stderr 日志 |

赛果保存在 `%LOCALAPPDATA%\TankAIArena\matches`，记录双方版本、原包 SHA-256、种子、时限和引擎提交。导入登记保存在同一数据目录下的 `plugins`。观战画面由裁判的实际逐步状态绘制。仅运行审查过的插件，选手进程拥有当前用户的文件和网络访问权限。

- [Windows 使用说明](WINDOWS.md)
- [插件开发、打包与交付模板](PLUGIN_BUILD.md)
- [ZIP 与进程通信协议](PLUGIN_ARCHITECTURE.md)
- [GPT-6.2 v3 的插件配置和源码快照](contestants/gpt-6.2)

每台坦克最多同时有 5 发子弹在场。每发弹药存活 10 秒或在命中第一台坦克时消失。连续请求开火至少间隔 4 步（0.16 秒）。子弹反弹后可以自伤，发射后的前三步以内有约 0.1 秒的自身保护。

最后一台坦克仍需撑过 3 秒流弹结算期才获得 1 分。结算期全员淘汰判平局，所有人得 0 分。30 秒仍有多台存活时无冠军。插件故障只淘汰该选手，其他选手继续交战。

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
