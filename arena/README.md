# Tank AI Arena 主程序

Windows 11 x64 桌面裁判。解压主程序包并运行 `Arena.exe`，导入选手 ZIP，选择 A、B 两边的具体版本，然后开始比赛。唯一随首版发布的选手插件是 GPT-6.2 v3。导入一个插件后即可用同版本自对弈，也可以后续导入其他遵循协议的选手。

| 功能 | 操作 |
| --- | --- |
| 导入选手 | 选择未解压的 ZIP。相同版本和哈希会去重，异内容同版本会报错 |
| 管理版本 | 两个下拉框列出已登记版本。选中 A 的版本后可设为该选手的默认版本，新版本导入后旧版仍可选 |
| 开始比赛 | 设置起始种子、种子数量和每步时限。每个种子使用同一地图交换双方座位，各自重新启动进程 |
| 实时观战 | 开赛后在左侧查看地图、蓝色 A、橙色 B 和炮弹。按引擎 25 步每秒播放，两局之间短暂停留 |
| 查看结果 | 界面显示每局座位、结果、步数及插件故障。可打开赛果目录查看 JSON 和 stderr 日志 |

赛果保存在 `%LOCALAPPDATA%\TankAIArena\matches`，记录双方版本、原包 SHA-256、种子、时限和引擎提交。导入登记保存在同一数据目录下的 `plugins`。观战画面由裁判的实际逐步状态绘制。仅运行审查过的插件，选手进程拥有当前用户的文件和网络访问权限。

- [Windows 使用说明](WINDOWS.md)
- [插件开发、打包与交付模板](PLUGIN_BUILD.md)
- [ZIP 与进程通信协议](PLUGIN_ARCHITECTURE.md)
- [GPT-6.2 v3 的插件配置和源码快照](contestants/gpt-6.2)

## 构建与测试

在仓库根目录执行，Windows x64 上需要 Rust stable、MSVC 构建工具与 Python 3.10 或更新版本。

```powershell
git submodule update --init --recursive
cargo test --release --locked
cargo test --release --locked --manifest-path arena/Cargo.toml
cargo build --release --locked --manifest-path arena/Cargo.toml --bins
python arena/scripts/make_release.py --bin-dir arena/target/release
```

`arena/dist` 生成 `Tank-AI-Arena-Windows-x64.zip` 和 `GPT-6.2-v3-plugin.zip`。验收命令使用单一插件完成种子 `12345` 的两局换边自对弈，每步时限为 500 ms。两局都须完成至少一步且无进程故障。验收还会导出 `spectator.json` 并核对画面与引擎步数是否一致。

```powershell
$exe = (Resolve-Path arena/target/release/Arena.exe).Path
$zip = (Resolve-Path arena/dist/GPT-6.2-v3-plugin.zip).Path
$out = Join-Path (Resolve-Path arena/dist).Path "smoke"
$p = Start-Process -FilePath $exe -ArgumentList "--smoke `"$zip`" `"$out`"" -Wait -PassThru
if ($p.ExitCode -ne 0) { Get-Content "$out/smoke-error.txt"; throw "Arena smoke failed" }
Get-ChildItem $out/matches -Recurse -Filter result.json
```
