# GPT-6.2 v3 · Tank AI Arena

将整个 ZIP 导入 Arena。平台为 Windows 11 x64，使用协议 v1。本版本在选手进程内运行，无需 Python、Rust、模型文件、API 密钥或网络。

选手算法来自 [bot/gpt-6.2 的 v3 提交](https://github.com/zhoushuming073-cell/tank-ai/commit/579e28e97c969a336c1d1e3df75e9b32c75b93e0)。算法源码按原样编译。协议适配器为每局创建一个新实例，把公开观测交给 `Gpt62::decide`，再将引擎离散动作转换成协议 JSON。选手使用原分支的自适应动作 HMM、热启动 MPC 与时序瞄准。

引擎固定为 Killfield `6396e4d1dd6425d420016af772ea1eb28e130aeb`，其原 MIT 许可证见 [licenses/Killfield.txt](licenses/Killfield.txt)。
