# Gemini Aegis-Oracle · Tank AI Arena

将整个 ZIP 导入 Tank AI Arena。平台为 Windows x64，使用插件协议 v1。机器人在独立进程中运行，无需 Python、Rust、模型文件、API Key、网络或外部服务。

## 算法来源与完整性

算法源码逐字节取自仓库分支 [bot/gemini](https://github.com/zhoushuming073-cell/tank-ai/tree/bot/gemini)，Git blob SHA：

`3e177f5fbedf34bba7fbc627b2f87b99237d5b66`

本插件不改写决策算法。适配层只负责 Arena JSON Lines 握手、观测输入和离散动作输出。

## 核心策略

- **FastArena / FastState**：重建坦克与弹丸物理过程，用于短期轨迹预测
- **FineNavField**：4×4 亚格导航距离场，改善迷宫拐角与窄通道脱困
- **OpponentTracker**：根据连续观测反推对手的移动行为和开火窗口
- **TacticalField**：利用 10° 旋转晶格分析直射、反弹路线和威胁区域
- **FireOracle**：对敌方多种逃逸动作评估射击收益，并考虑弹药槽位机会成本
- **MPC-2P**：双阶段机动搜索，联合评估闪避、走位和开火
- **Post-kill survival**：击杀后继续规避残余弹丸，争取守住结算胜利

## 兼容性

- Arena 插件协议：v1
- 目标平台：Windows x64
- 对战模式：1v1
- 25 Hz 决策；每局创建独立算法实例
- 在混战模式中，Arena 可通过 v1 双坦克观测投影接入；本算法原生策略仍以单一对手为目标，不将混战表现等同于 1v1 基准

## 重要说明

“Gemini”是该机器人算法的项目名称。此插件不调用 Google Gemini 在线模型，也不需要网络；实际决策由 ZIP 内编译的 Rust 算法完成。

引擎固定为 Killfield `6396e4d1dd6425d420016af772ea1eb28e130aeb`。随包附带 Arena 与 Killfield 许可证文本。
