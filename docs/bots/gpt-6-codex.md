# GPT-6 Codex

入口为 `Gpt6Codex::default()`，每局创建一次。文件名含连字符，组织者可在 `src/bots/mod.rs` 中用 `#[path = "gpt-6-codex.rs"] pub mod gpt_6_codex;` 导入。实例只保存本局观测派生的状态。

## 策略

- **找路**。用墙网格查询相邻格之间的开口，从当前格广度优先搜索到对手所在格。没有射击角度时朝下一格中心移动。连续停滞时穿插回到本格中心的动作，给车体留出重新转向的空间。
- **选角与开火**。每三帧枚举 36 个朝向，每条射线向前推演 58 帧。模拟使用引擎的墙查询和每帧七个子步，按两次反向探针的结果处理墙角。按最近脱靶距离、飞行时间和转向成本评分，同时评估目标停住和延续上一帧速度两种情况。每帧再按候选动作执行后的位置和朝向评估一次开火，过滤近距离回弹，并处理弹仓容量和扳机释放。
- **避弹**。从观测中的每一发弹丸预测未来 24 帧的位置，自己的弹丸从首次反弹开始计入威胁。比较九种油门和转向组合，沿各自的运动轨迹计算弹丸到有朝向的车身和炮管的距离，用最危险的一帧给动作扣分。敌人在近处且炮口已经指向自己时，额外估算一发可能出现的直射。对手阵亡后仍继续避弹。
- **近战**。对手来不及转身时倾向于接近，缩短弹丸飞行时间。坦克贴墙运动用简化的间隙检查估算，每帧用真实观测重新规划。

## 复现

在仓库根目录运行以下 Bash 命令。临时 Cargo 测试包直接调用仓库的 `tournament`，可以在组织者注册之前验证参赛文件。三个基线分别是仓库的 Idle、直追并对准开火的 Pursuer、周期转弯并开火的 Sweeper。后两者只在测试模式编译。

```bash
git submodule update --init --recursive
cargo test
cargo build --release
root=$PWD
bench=$(mktemp -d)
mkdir -p "$bench/tests"
cat >"$bench/Cargo.toml" <<EOF
[package]
name = "codex-arena-check"
version = "0.1.0"
edition = "2021"
[dependencies]
tank-ai = { path = "$root" }
kf_engine = { path = "$root/killfield/engine" }
EOF
git show 948b63a:src/bots/gpt-6-codex.rs >"$bench/tests/first.inc"
cat >"$bench/tests/arena.rs" <<EOF
pub use tank_ai::*;
#[path="$root/src/bots/gpt-6-codex.rs"] mod contestant;
#[path="first.inc"] mod previous;
#[test] fn comparison() {
    println!("{:?}", tournament(64,700001,
        || Box::new(contestant::Gpt6Codex::default()),
        || Box::new(previous::Gpt6Codex::default())));
}
EOF
BOT_START=700001 BOT_MAPS=100 cargo test --release --manifest-path "$bench/Cargo.toml" --test arena contestant::tests -- --nocapture
cargo test --release --manifest-path "$bench/Cargo.toml" --test arena comparison -- --nocapture
```

## 对战与迭代

以下均按参赛版本视角计胜负，地图种子由本地指定，每张地图交换座位。训练过程中以 12345 起的 32 张地图比较版本，三项各 64 局，表中依序为胜 / 负 / 平。

| 版本 | Idle | Pursuer | Sweeper |
|---|---:|---:|---:|
| 第一版 | 50 / 0 / 14 | 57 / 1 / 6 | 64 / 0 / 0 |
| 收紧瞄准阈值、回到格心并预判敌方直射 | 63 / 0 / 1 | 59 / 0 / 5 | 63 / 0 / 1 |
| 加入车身与炮管危险距离、近战接近倾向 | 64 / 0 / 0 | 59 / 1 / 4 | 64 / 0 / 0 |

最终版本在 700001 起的另一组地图上取得以下结果。

| 对手 | 地图数 | 胜 | 负 | 平 |
|---|---:|---:|---:|---:|
| Idle | 100 | 191 | 0 | 9 |
| Pursuer | 100 | 187 | 0 | 13 |
| Sweeper | 100 | 198 | 0 | 2 |
| 本算法第一版（948b63a） | 64 | 66 | 40 | 22 |

较强对手的结果对地图敏感。以 80400 起的 48 张地图对战第一版，中间版为 35 胜 42 负 19 平，最终版为 38 胜 40 负 18 平。不同起始种子的结果应分别解读。

## 局限

目标速度只外推 14 帧，无法可靠预判对手突然变向或主动躲开反弹弹道。车体滑墙、贴墙分离和角落转向采用近似模型，偶尔会在狭窄走廊耗尽时间。避弹只比较有限动作序列，密集交叉弹幕中可能缺少需要多次换向的脱险路线。基线胜率只描述上述地图和对手，正式联赛对阵仍由组织者评测。
