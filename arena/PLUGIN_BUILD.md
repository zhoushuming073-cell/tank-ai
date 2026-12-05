# 制作 Tank AI Arena v1 选手插件

发给选手开发者的输入包括本文件、[竞技场参数与调参指南](GAME_RULES.md)、[协议规范](PLUGIN_ARCHITECTURE.md) 和 [Rust Bot API](../BOT_API.md)。GPT-6.2 v4 的 [适配器](src/bin/gpt62.rs)、[清单](contestants/gpt-6.2/manifest.json) 和 [打包脚本](scripts/package_plugin.py) 可直接作参考。

同图混战的新插件可在清单、`init` 与 `ready` 声明协议 v2，直接读取 2–10 台坦克的全场公开状态。原有 v1 包可直接转入兼容模式。字段见[混战协议](PLUGIN_ARCHITECTURE.md#同图混战与完整战场协议)。

## 从算法到可执行文件

1. 保留选手算法和其许可证。Rust 选手可以复用 `tank-ai` 的 `Bot` 接口，使用 `arena/src/protocol.rs` 读写协议。其他语言按协议实现同样的 JSON 行接口。
2. 读入 `init`，用其座位创建一个独立的局内实例，返回 `ready`。收到 `observe` 后，将完整公开观测传给算法，原样回传外层 `tick`。油门和转向使用 `-1/0/1`，开火使用布尔值。收到 `stop` 后及时退出。Rust 的 `Action::components()` 按协议返回三元组。
3. 每条消息后写换行并立即刷新。stdout 留给协议，日志写 stderr。以包根目录为工作目录查找模型和配置。打包目标是 Windows x64 可直接执行的程序，用户机器只需要 Windows 和 Arena。使用本地依赖的选手须把运行时依赖一并打包，且无需网络或外部状态。
4. 所有比赛决策只读公开观测。握手默认 5 秒，GUI 的决策默认时限为 100 ms。按发布版性能测试每步耗时。Arena 还限制单条观测 256 KiB、单条回复 4 KiB、每座位的 stderr 1 MiB。

## 创建 ZIP

新选手选择一个长期稳定的 `id`。已有选手更新内容时升级 `version`。运行依赖以 `assets` 声明，文件路径相对于 `--assets-root`，每个路径用 `/` 分隔。入口、清单和 README 会自动置于 ZIP 根目录。包内文件名使用 ASCII 字母、数字、空格、点、下划线或连字符，避免 Windows 保留名和大小写冲突。使用标准单文件 ZIP。

```powershell
python arena/scripts/package_plugin.py --exe build/my-bot.exe --manifest plugin/manifest.json --readme plugin/README.md --assets-root plugin --out dist/my-bot-1.0.0.zip
```

第一次导入后应能选择该版本，重复导入应显示已登记。按 [主程序文档](README.md#构建与测试) 使用 `Arena.exe --smoke PLUGIN.zip DATA`，它以固定种子 `12345` 运行旧规则的两局换边自对弈。核对 `result.json` 的换边状态、步数和 `faults` 后，使用当前桌面规则、实际对手和赛事时限测量竞技表现。

## GPT-6.2 v4 的实际制作方法

- 源码来自 `bot/gpt-6.2` 的 [579e28e](https://github.com/zhoushuming073-cell/tank-ai/commit/579e28e97c969a336c1d1e3df75e9b32c75b93e0)，原始 Git blob 为 `6b235eb4edc0d77f399b8d3bc2eb08ce7d3b3b93`。Git tree 中的 `arena/contestants/gpt-6.2/bot.rs` 为逐字节快照。
- `arena/src/bin/gpt62.rs` 导入原算法，保留 `Gpt62::new()` 和 `decide`，组装协议输入，调用 `Action::components()` 发送输出。选手包版本为 `gpt-6-2@4.0.0`。
- 在 Windows x64 运行 `cargo build --release --locked --manifest-path arena/Cargo.toml --bin gpt62-v4`，再用下列命令构建实际发布包。

```powershell
python arena/scripts/package_plugin.py --exe arena/target/release/gpt62-v4.exe --manifest arena/contestants/gpt-6.2/manifest.json --readme arena/contestants/gpt-6.2/README.md --assets-root arena/contestants/gpt-6.2 --out arena/dist/GPT-6.2-v4-plugin.zip
```

## 可直接交给其他 AI 的任务

> 把随附的坦克 Bot 打包成 Tank AI Arena v1 的 Windows x64 参赛插件。按 `arena/PLUGIN_ARCHITECTURE.md` 实现 init / ready / observe / action / stop，通过公开观测调用已有算法。只提交该选手的适配层、清单、说明和选择性运行资源，保持裁判、引擎和其他选手源码独立。使用 `arena/scripts/package_plugin.py` 生成可直接导入的 ZIP。在 Arena 中用同一插件跑一个种子的两局换边对局，交付 ZIP、入口源码、可复现的构建命令和验收结果。若执行环境缺少 Windows 测试能力，在交付中写明实际运行过的检查。


## GPT-6.2 v4 package

The current v4 package uses protocol v2 so the bot receives all 2–10 live seats. Its Windows x64 executable is built as `gpt62-v4` and packaged as `GPT-6.2-v4-plugin.zip`. The adapter requires `protocol_version=2` and seat indices 0–9. The branch `bot/gpt-6.2` runs the Windows package and ten-seat FFA smoke workflow on push.
