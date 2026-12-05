# Bot API v0.1

本页说明仓库的同进程 Rust 接口。Windows 桌面新对局的地图、物理规则和插件观测差异见 [竞技场参数与选手调参指南](arena/GAME_RULES.md)。下文的固定种子和 750 tick 限制适用于原有本地验收接口。

实现 `tank_ai::Bot` 的 `decide(&mut self, obs: &Observation<'_>) -> Action`。只改自己的 `src/bots/<name>.rs`，组织者负责注册。每局新建实例，可保存局内历史。双方从同一时刻观测决策，然后才执行物理步。

`Action::new(throttle, turn, fire)`：throttle -1 后退、0 停止、1 前进；turn -1 左转、0 不转、1 右转；fire 为布尔值。每 tick 25Hz。炮口方向为 rotation - 90 度；墙中心线、坦克位置与速度、弹丸位置与速度和寿命见 `Observation`，坐标及速度单位沿用上游引擎。使用 seat 确定自己。原版 750 tick 和死亡结算宽限，双死或超时均计平局。每个地图种子进行座位互换。

禁止修改裁判、引擎、对手代码，读取未公开种子或外部服务。当前同进程接口非安全沙箱，需审查参赛代码；硬资源预算尚未实现。
