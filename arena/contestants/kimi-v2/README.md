# Kimi v2 · Tank AI Arena

Windows x64 · Arena protocol v2 · 2–10 tank free-for-all

将整个 ZIP 直接导入 Tank AI Arena，无需解压。插件在本地独立进程运行，不需要 Python、Rust、Kimi API Key、网络连接或模型权重。

## v2 算法

本插件封装的是 Kimi v2 参赛提交，不是调用大语言模型 API 的在线服务。决策只读取当前回合公开观测和本局内自行积累的历史。

- 2–10 坦克完整战场观测与多目标 BFS 接敌
- 兼容旧物理和 Compatible 扫掠碰撞/多次反弹模型
- 真实炮弹 owner、残弹与反弹自伤 arming 状态跟踪
- 多目标首次命中预测、移动目标速度估计与射击规划
- 虚拟敌方枪线威胁预判
- 两阶段 MPC、密集弹幕规避与残局残弹生存

## 来源与完整性

算法源文件来自 https://github.com/zhoushuming073-cell/tank-ai/tree/bot/kimi，提交 82e7b04a0cf3a2fad783ae597da21a5275a271f1，原始文件为 src/bots/kimi.rs。插件中的 bot.rs 保留该源文件原样；适配器仅处理 Arena protocol-v2 的 init/ready、observe/action 和 stop 消息。

## 上游测试记录

提交说明记录了：400 局旧物理对局 348 胜、17 负、35 平；Compatible 模式下对直射强攻夹具 72 胜、1 负、7 平；六坦克混战 19/20 胜、十坦克混战 8/10 胜。十坦克延迟探针 P95 为 18.634 ms，最大 24.765 ms。

这些是上游提交的固定种子开发测试，不是对所有正式参赛对手的胜率保证。Windows 发布流程还会单独编译插件，并在 Arena 中运行十坦克协议冒烟测试。

## 导入

在 Arena 桌面程序中选择“导入选手”，直接选择本 ZIP。插件使用协议 v2，旧版只支持协议 v1 的 Arena 不兼容。
