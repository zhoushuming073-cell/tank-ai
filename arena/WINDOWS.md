# Tank AI Arena · Windows 11 x64

1. 解压主程序 ZIP，双击 `Arena.exe`。
2. 点击「导入选手 ZIP…」，选择未解压的 `GPT-6.2-v3-plugin.zip`。
3. 在 A、B 两栏选择参赛版本。只有一个插件时，两栏都选 GPT-6.2 即可自对弈。
4. 设置种子，点击「开始比赛」。每个种子自动跑两局并换边。
5. 比赛结束后可打开赛果文件夹，查看 `result.json` 和各座位的 stderr 日志。

主程序和插件都在本机运行，无需安装 Python 或 Rust。插件版本与赛果保存在 `%LOCALAPPDATA%\TankAIArena`。主界面左侧实时显示战场，蓝色为 A，橙色为 B。亮芯表示炮弹发生过反弹。

插件可执行文件以当前 Windows 用户权限运行。仅导入并运行你已审查的参赛包。
