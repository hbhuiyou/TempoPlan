# Coding Agent Base

面向机器人仿真的二次开发基线。公共层提供 TCP 位姿控制、工具坐标变换、关节限位诊断、RGB-D 定位和回合评分。平台分支负责加载仿真场景、接入机械臂驱动和实现任务评估器。

## 本地验证

从项目根目录运行。建议使用 Python 3.10 或更新版本。

~~~bash
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
~~~

测试使用内存中的模拟适配器和合成传感数据，覆盖工具偏移、闭环减速、跟踪保护、收敛、RGB-D 与评分。接入实际仿真器后，再执行平台标定和任务验证。

## 项目入口

| 目标 | 入口 |
|---|---|
| 接入一个仿真平台并驱动机械臂 | [平台接入指南](docs/PLATFORM_ADAPTER.md) |
| 开发任务、冻结方案并做独立测试 | [任务开发与测试流程](docs/DEVELOPMENT_AND_TESTING.md) |
| 建立一次实验记录 | [实验记录模板](docs/experiment.template.json) |
| 给其他 AI 的项目入口 | [AGENTS.md](AGENTS.md) |
| 离线核查目标位姿的 IK | [planning.py](robot_base/planning.py) |
| 通过 RGB-D 定位当前画面中的目标点 | [perception.py](robot_base/perception.py) |

为新平台从 `Base` 创建 `Base-<平台名>` 分支。把平台 SDK、机器人和相机配置放在 `platform_adapter/`，把任务组合放在 `tasks/`，把场景与评估器放在平台分支。共享的 `robot_base/` 可继续由各平台复用。

~~~bash
git switch -c Base-Platform Base
~~~

当前分支仍在另一个 Git 工作区使用时，可以在该工作区执行上述命令，或通过 `git worktree add` 为平台分支新建目录。
