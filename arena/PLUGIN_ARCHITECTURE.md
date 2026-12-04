# Arena 选手插件规范 v1

## ZIP 和清单

```text
Alpha_AI_v2.0.zip
├── manifest.json
├── bot.exe
├── model/
│   ├── weights.bin
│   └── config.json
└── README.md
```

`manifest.json`、`bot.exe` 和 `README.md` 位于 ZIP 根目录。`model/` 存放选手自己的权重和配置。规则型选手可省略该目录。ZIP 文件名由发布者决定，Arena 根据清单和包哈希识别版本。首版接受标准单文件 ZIP，最多 512 项，压缩体积不超过 128 MiB，解压总量不超过 256 MiB。包内路径各段使用 ASCII 字母、数字、空格、点、下划线或连字符。

| 清单字段 | v1 约定 |
| --- | --- |
| `id` | 稳定的选手标识。使用小写 ASCII 字母、数字和连字符，首尾为字母或数字，避开 Windows 保留名称 |
| `name` | 非空显示名称，可随版本修改 |
| `version` | 选手版本，采用 `主版本.次版本.修订号`，例如 `2.0.0`，各段禁止前导零 |
| `protocol_version` | 整数 `1`。Arena 用它判断接口兼容性 |
| `platform` | `windows-x86_64` |
| `entrypoint` | `bot.exe` |
| `assets` | 包内运行资源的相对文件路径数组。无资源时填 `[]`。单个路径使用 `/` 分隔 |

清单采用 UTF-8 JSON。选手把运行所需的模型、配置与依赖一并打包。`README.md` 写明版本变更和运行要求。

## 导入和版本管理

1. 用户点击「导入选手」并选择 ZIP。导入器检查文件数与解压体积上限、重复路径、Windows 保留名称、路径归一化后的碰撞及路径穿越。拒绝符号链接、绝对路径和特殊文件。再核对清单、入口、README 和声明的资源是否齐全。入口只在开始对局时运行。
2. 导入器在同一磁盘的临时目录写入校验过的包和登记信息，成功后再发布到 `%LOCALAPPDATA%/TankAIArena/plugins/<id>/<version>/`。发布步骤需防止并发导入覆盖已有版本，失败时清理临时文件。对实际保留的 ZIP 字节计算 SHA-256，原包用于完整性校验和复赛。
3. 相同 `id`、`version` 和 SHA-256 的包视为重复导入。相同 `id` 和 `version` 出现不同哈希时拒绝覆盖，更新内容需发布新版本。不同版本并存，由组织者在界面设置默认版本。未指定时按版本号选择最新版。若原包损坏，重新导入哈希相同的原始 ZIP 可修复。
4. 选手列表展示名称、版本、兼容状态和默认版本。展开可查看历史版本、哈希和导入失败原因。新局可手动选旧版。开始时锁定双方的 `id`、`version` 和 SHA-256。准备对局时，校验锁定的 ZIP 并从中生成本局工作目录。缺失或不匹配时，阻止启动并提示重新导入相应版本。

## 进程通信

每局为每个座位启动一个独立的选手进程，即使两个座位使用同一版本。Arena 直接启动绝对路径指向的 `bot.exe`，将该选手本局的包根目录设为工作目录。双方通过标准输入和标准输出交换逐行 JSON。每行一个 UTF-8 JSON 对象，以换行结束，选手发送后立即刷新输出。诊断信息写到标准错误，由 Arena 保存。

| 时机 | Arena → 选手 | 选手 → Arena |
| --- | --- | --- |
| 开局 | `{"type":"init","protocol_version":1,"seat":0,"tick_hz":25}` | `{"type":"ready","protocol_version":1}` |
| 决策 | `{"type":"observe","tick":0,"observation":{...}}` | `{"type":"action","tick":0,"throttle":0,"turn":0,"fire":false}` |
| 对局结束 | `{"type":"stop"}` | 进程退出 |

表中字段名为协议的一部分。`observe.tick` 与 `observation.tick` 相同，`action.tick` 必须与待处理的观测一致。`observation` 按 [`src/lib.rs`](../src/lib.rs) 的 `Observation` 字段名序列化，`tanks` 与 `bullets` 内的对象分别与 `TankView` 和 `BulletView` 对应。`walls` 为四元数组列表，坦克顺序与 `seat` 一致。`throttle` 与 `turn` 均为 `-1`、`0` 或 `1`，`fire` 为布尔值，Arena 用 `Action::new` 转换成裁判动作。

裁判每 tick 从同一快照生成双方观测，向仍存活的座位发出请求，再收集动作后推进物理。两边使用同样的决策时限。引擎的 25 Hz 是仿真频率，进程握手和单次决策的实际时限由赛事配置单独指定。Arena 对消息大小与日志体积设限，异步处理两个进程的管道。启动失败、超时、提前退出、非法 JSON 或动作、重复响应和 tick 不匹配均记录为插件故障。单边故障判该座位负，同一轮双方故障将该局标为无效。结束时给每个进程 500 ms 退出，逾期终止其 Windows Job Object 中的进程。

Windows Job Object 用于退出清理。插件以当前 Windows 用户权限运行。首版只运行经组织者审查的包。

## 对局与复现

Arena 复用现有 Killfield 引擎及 `BOT_API.md` 的结算规则。命令行本地 Bot 与桌面进程 Bot 共用 `play_with` 调度入口。桌面裁判收集同一 tick 的双方动作，再调用原有物理步与结算。每个地图种子进行双方座位互换，每局新建选手进程。

赛果保存地图种子、双方及座位、选手版本与包 SHA-256、Arena 和引擎版本、协议版本、时间预算及故障原因。若需要逐帧复盘，再记录裁判实际采用的动作序列。复赛可使用记录里的参数与原包，实际进程耗时仍受运行环境影响。
