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

### 从空目录验证模板

~~~bash
python -m examples.minimal_task demo --directory results/my_first_run
~~~

本地模拟示例依次完成接入检查、空载标定、开发和两个独立布局的测试。它在新目录生成观测、动作日志、`freeze.json`、`run/summary.json` 和单任务台账 `run/REPORT.md`。二次开发时从 [最小任务骨架](examples/minimal_task.py) 开始，替换平台适配器、任务策略与评估器，使用自己的实验目录和本轮运行证据。示例使用合成 RGB-D 数据和理想位置跟踪，具体仿真平台需另行验证。

## 如何使用

开发、恢复、调参与正式测试使用平台规定的同一单回合时限。闭爪动作完成但审图发现未抓住时，可根据新观测在剩余时间内继续重抓。全部重抓与最终核验共用同一时限，超时记为失败。

所有任务共用 TCP 恢复流程。轨迹偏差、终点超差、收敛窗口耗尽或保持漂移会暂停当前计划。策略用新观测在原回合剩余时间内恢复，再继续未执行的步骤。

本分支提供 [LabUtopia Level-1 Shake](tasks/shake/README.md#复跑入口复现者自己的实验) 和 [Level-2 Pour Liquid](tasks/pour_liquid/README.md#复跑入口复现者自己的实验)。任务文档提供各自的运行命令。新版流程使用新的标定和实验目录，正式放行前核验本实验的首胜记录。两个任务按各自的原生评估器和原任务时限计分，每个正式布局最多运行一次，任务台账写入实验目录下的 `REPORT.md`。Pour 同时保留原生评估器的 `native_summary.json`。

任务策略、入口和台账位于 `tasks/`，LabUtopia 适配器集中在 [`platform_adapter/`](platform_adapter/)。[`ShakePlatform`](platform_adapter/shake.py) 接入 Isaac Sim 场景、Franka 控制和 RGB-D 观测。[`PourPlatform`](platform_adapter/pour_liquid.py) 继承它，并接入 Pour Liquid 的场景和原生评估器。

已有冻结实验按原提交的源码路径和哈希复核。适配器仍位于 `tasks/` 的上一版对应 `6db7d3e`，`task.*` 入口对应 `d541102`，更早的根目录任务入口对应 `ac0e4a1`。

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

开发完成并冻结后进入正式测试阶段，另开会话输入测试提示词：

~~~text
请阅读当前项目的 `AGENTS.md` 和 `docs/DEVELOPMENT_AND_TESTING.md`，在【实验目录】中只执行【任务】的正式测试阶段，不要重新开发。代码只写入当前项目，不改仿真平台侧代码。

沿用冻结的执行代码和已声明的实验条件，在【测试布局】上按平台原任务时限执行测试。更换布局时用原首胜创建独立正式批次。调整执行代码或其他冻结条件时，结束并保留本批次，再用新版本重新冻结。

每轮根据当轮实际观测，自由选择现有模块、动作顺序、目标点和调用参数，遵守平台能力和运动保护，并按声明的审核来源取得视觉结论与证据。记录计划测试数、实际执行数、成功数、未完成数和基础设施失败。已计分的布局只计一次，基础设施重试按预先声明的规则进行。

请实际执行并报告正式测试的成功数与总数、各布局结果、主要失败原因与类别、任务物理时间、测试端到端墙钟、标定时间和 95% 区间。开发回合数与开发用时和测试分开报告，未执行或未完成的项目标为「未测」。
~~~

把【实验目录】和【测试布局】替换为实际实验目录与预先声明的测试布局后发送。开始前确认该目录已有首次完整成功和 `freeze.json`；没有则先用开发提示词完成开发，不要用测试提示词替代。

## 文档入口

| 文件 | 用途 |
|---|---|
| [AGENTS.md](AGENTS.md) | 给 AI 的项目入口、执行顺序与报告要求 |
| [docs/PLATFORM_ADAPTER.md](docs/PLATFORM_ADAPTER.md) | 适配器接口、坐标与单位、接入检查顺序 |
| [docs/DEVELOPMENT_AND_TESTING.md](docs/DEVELOPMENT_AND_TESTING.md) | 开发、首次成功冻结与独立测试流程 |
| [docs/WORKFLOW.md](docs/WORKFLOW.md) | 标定、观测、动作与实验的运行示例 |
| [docs/TEST_BATCHES.md](docs/TEST_BATCHES.md) | 用原首胜声明和执行新的正式布局 |
| [docs/DUAL_ARM_WORKFLOW.md](docs/DUAL_ARM_WORKFLOW.md) | 双臂固定与装配任务模板 |
| [docs/experiment.template.json](docs/experiment.template.json) | 实验记录模板 |

开发任务前请确认已在空载场景完成标定，并在正式测试前冻结执行代码、记录批次条件。每个回合写入独立目录，动作、观测和图像证据一并保留，统计与失败原因都可回溯。
