# Tank AI Arena

基于 [Killfield](https://github.com/Cichlider/killfield) 的算法竞技底座，固定上游 commit `6396e4d1dd6425d420016af772ea1eb28e130aeb`。原始 MIT 授权及范围说明见 `killfield/LICENSE`。

```bash
git clone --recurse-submodules https://github.com/zhoushuming073-cell/tank-ai.git
cd tank-ai
cargo test
cargo run --release -- 20 12345
```

已普通 clone 时执行 `git submodule update --init --recursive`。原版网页游戏：`python -m http.server 8000 --directory killfield/viewer`，打开 http://localhost:8000。

比赛使用原版物理引擎，每个地图种子交换双方座位。两个 Idle 为接口占位，不是正式参赛算法。各 AI 独立实现 `src/bots/` 中的 Bot，组织者在 `src/main.rs` 注册。详见 [BOT_API.md](BOT_API.md)。

第一版仅支持命令行 1v1；自定义 Bot 网页观战、强制时间预算、进程沙箱和联赛排行尚未实现。需本地编译验证。
