# Coding Agent Base

面向机器人仿真的二次开发基线。模型通过公共接口读取观测、指定机械臂动作并核对反馈；`robot_base/` 提供 TCP 控制、RGB-D 定位、组合动作、标定校验和从开发到冻结评测的流程。平台 SDK、场景、相机和任务评估器放在平台分支，不进入 Base。

## 快速开始

需要 Python 3.10 或更新版本。从项目根目录运行：

~~~bash
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
~~~

测试使用模拟适配器和合成传感数据，不接仿真器也能核对接口行为。为新平台从 `Base` 创建 `Base-<平台名>` 分支，在分支上实现适配器、相机和场景：

~~~bash
git switch -c Base-Platform Base
~~~

公共代码在 [robot_base/](robot_base/)，平台只需实现[适配器协议](robot_base/adapter.py)；接入步骤见[平台接入指南](docs/PLATFORM_ADAPTER.md)，观测、动作和评测的用法见[运行示例](docs/WORKFLOW.md)。

## 如何使用

1. 在平台分支补齐适配器、工具标定和相机配置，确认空载动作能执行并收敛。
2. 把任务交给 AI 编码代理，让它读 `AGENTS.md`，按实验模板开发、冻结并在独立场景测试。
3. 按它的记录核对开发回合数与用时、正式测试成功数与总数、主要失败原因；未执行的项目应为「未测」。

若使用此模板进行适配开发，可以输入提示词：

~~~text
请阅读当前项目的 `AGENTS.md`，按其中的指南和实验模板，在【仿真平台】上开发并测试【任务】。代码写入当前项目，而非仿真平台上的代码

优先复用 `Base` 的观测、机械臂操作和评测接口。按需补齐平台适配，根据当前观测决定动作、目标和顺序。先在开发场景取得首次完整成功且非超时，再冻结方案，在独立场景下按原任务时限测试。

请实际执行并记录首次成功所需的开发回合数和用时、正式测试的成功数与总数，以及主要失败原因。未执行的项目标为「未测」。
~~~

把【仿真平台】和【任务】替换为实际平台与任务后发送即可。

## 文档入口

| 文件 | 用途 |
|---|---|
| [AGENTS.md](AGENTS.md) | 给 AI 的项目入口、执行顺序与报告要求 |
| [docs/PLATFORM_ADAPTER.md](docs/PLATFORM_ADAPTER.md) | 适配器接口、坐标与单位、接入检查顺序 |
| [docs/DEVELOPMENT_AND_TESTING.md](docs/DEVELOPMENT_AND_TESTING.md) | 开发、首次成功冻结与独立测试流程 |
| [docs/WORKFLOW.md](docs/WORKFLOW.md) | 标定、观测、动作与实验的运行示例 |
| [docs/experiment.template.json](docs/experiment.template.json) | 实验记录模板 |

开发任务前请确认已在空载场景完成标定，并在正式测试前冻结源码、配置、模型、提示词和模块选择规则。每个回合写入独立目录，动作、观测和图像证据一并保留，统计与失败原因都可回溯。
