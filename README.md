# Coding Agent Base

面向机器人仿真的二次开发基线。模型通过公共接口读取观测、指定机械臂动作并核对反馈。Base 提供 TCP 控制、RGB-D 定位、组合动作、标定校验和从开发到冻结评测的流程。平台分支负责场景、传感器、机械臂驱动和任务评估器。

## 本地验证

从项目根目录运行。建议使用 Python 3.10 或更新版本。

~~~bash
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
~~~

测试使用模拟适配器和合成传感数据，覆盖 TCP 控制、观测时效、受限动作反馈、标定、首次成功冻结和独立布局评测。接入实际仿真器后，再执行该平台的标定和任务验证。

## 项目入口

| 目标 | 入口 |
|---|---|
| 接入一个仿真平台并驱动机械臂 | [平台接入指南](docs/PLATFORM_ADAPTER.md) |
| 开发任务、冻结方案并做独立测试 | [任务开发与测试流程](docs/DEVELOPMENT_AND_TESTING.md) |
| 使用统一观测、动作和评测接口 | [运行示例](docs/WORKFLOW.md) |
| 建立一次实验记录 | [实验记录模板](docs/experiment.template.json) |
| 给其他 AI 的项目入口 | [AGENTS.md](AGENTS.md) |
| 离线核查目标位姿的 IK | [planning.py](robot_base/planning.py) |
| 通过 RGB-D 定位当前画面中的目标点 | [perception.py](robot_base/perception.py) |

为新平台从 `Base` 创建 `Base-<平台名>` 分支。把平台 SDK、机器人和相机配置放在 `platform_adapter/`，把任务组合放在 `tasks/`，把场景与评估器放在平台分支。共享的 `robot_base/` 可继续由各平台复用。

~~~bash
git switch -c Base-Platform Base
~~~

当前分支仍在另一个 Git 工作区使用时，可以在该工作区执行上述命令，或通过 `git worktree add` 为平台分支新建目录。
