# GPT-6 Codex · Tank AI Arena

将整个 ZIP 导入 Tank AI Arena。平台为 Windows 11 x64，使用插件协议 v1。机器人在独立进程内运行，不需要 Python、Rust、API Key、模型文件、网络或外部服务。

## 算法来源

本插件保留仓库分支 `bot/gpt-6-codex` 中的原始参赛算法源码，源文件 Git blob：

`c81eff7d0245080b1b459c68e857a305d52eb960`

适配层只负责 Arena 的 JSON Lines 握手、观测输入和动作输出，不改写决策算法。算法包含：

- 基于公开墙体几何的网格连通图与 BFS 导航
- 通过引擎运动更新进行短期运动预测
- 对手静止 / 延续运动两种行为假设
- 多角度弹道模拟、反弹预测与命中评分
- 对现有炮弹进行短期威胁预测和闪避评估
- 每局独立初始化的局内状态与运动 / 弹道缓存

## 兼容性

- 插件协议：v1
- 目标平台：Windows x64
- Arena 决策输入：公开观测
- 1v1：使用完整的双坦克观测
- 2–10 人混战：Arena 通过 v1 兼容投影提供本坦克及一个存活对手；算法本身不是原生多目标 v2 算法

## 导入

在 Arena 桌面程序中选择“导入选手”，直接选择本 ZIP，不需要解压。

算法源自 [bot/gpt-6-codex](https://github.com/zhoushuming073-cell/tank-ai/tree/bot/gpt-6-codex)。引擎固定为 Killfield `6396e4d1dd6425d420016af772ea1eb28e130aeb`。随包提供 Arena 与 Killfield 的许可证文本。
