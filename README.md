# Pipette Code-as-Policy

本项目提供 Isaac Sim 中的机器人控制模块、任务配方、配置、测试和 Agent 使用协议。复现者可直接冻结发布代码，逐任务开发到首次成功后再测试，运行观测、标定记录、开发经验、失败分析和结果由各自的 Coding Agent 在本地生成。

项目使用外部 Pipette 仿真平台。现有运行脚本使用 Linux 路径，默认平台目录为 /root/Pipette，Isaac Python 为 /isaac-sim/python.sh。按实际环境配置路径和依赖。

## 冻结代码：先逐任务开发，再逐任务测试

在项目根目录执行，替换唯一实验名称。

~~~bash
/isaac-sim/python.sh -m agent_benchmark.study prepare \
  --study results/agent_benchmark/UNIQUE_EXPERIMENT
/isaac-sim/python.sh -m agent_benchmark.study develop \
  --study results/agent_benchmark/UNIQUE_EXPERIMENT \
  --task pick_up_the_tube
/isaac-sim/python.sh -m agent_benchmark.study run \
  --study results/agent_benchmark/UNIQUE_EXPERIMENT \
  --task pick_up_the_tube --index 0
~~~

准备阶段为九个任务各生成一个 `dev_0` 布局、每任务 100 个测试布局以及当前源码快照与哈希。测试前必须先对任务执行 `develop`，在该任务自己的 `dev_0` 上取得一次完整成功；没有成功记录的任务不允许测试，一个任务的成功也不会放行其他任务。开发回合数不限，失败回合全部保留。运行阶段等待 Coding Agent 实际查看图像，并通过现有控制接口执行任务。选点依据当前观测，最多两次真实抓取，最终结果结合原任务评估器、视觉证据与原任务时限计算。

查看进度。

~~~bash
/isaac-sim/python.sh -m agent_benchmark.study status \
  --study results/agent_benchmark/UNIQUE_EXPERIMENT
~~~

运动资格是可选输入。需要时使用本地标定流程生成，并在 prepare 时传入 --qualification PATH。指定后，运行器核验硬件、源码和关联证据。

测试期间保持冻结版本。开发与测试使用同一份冻结源码；修改策略后建立新的独立批次。全部运行输出保存在 results/，该目录由 Git 忽略。

## Agent 使用入口

- [项目指令](AGENTS.md)
- [任务开发与冻结测试指南](docs/agent_benchmark/START_HERE.md)
- [模块与参数手册](docs/agent_benchmark/MODULES.md)
- [评测协议](docs/agent_benchmark/EVALUATION.md)
- [固定提示词](docs/agent_benchmark/PROMPT.md)
- [实验记录模板](docs/agent_benchmark/experiment.template.json)

## 代码目录

- cap、ablation 提供机器人通信、几何与观测基础接口。
- modular、recovery、generalization 提供共享技能、有限恢复与任务组合。
- cross_robot 提供 TCP 后端、机械臂适配及可选本地标定。
- redevelopment 提供放置任务等辅助模块。
- agent_benchmark 提供冻结测试入口和视觉审核记录。
- config、releases 提供配置与发布源码。
- tests 提供接口、几何和控制约束检查。

旧批次专用的报告、计时和重跑脚本使用各自原始数据路径。直接测试发布代码使用 agent_benchmark.study，新增任务开发按项目指南建立自己的记录。
