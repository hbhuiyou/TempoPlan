# Pipette Code-as-Policy

本项目提供 Isaac Sim 中的机器人控制模块、任务配方、配置、测试和 Agent 使用协议。复现者可直接冻结发布代码，逐任务开发到首次成功后再测试，运行观测、标定记录、开发经验、失败分析和结果由各自的 Coding Agent 在本地生成。

项目使用外部 Pipette 仿真平台。现有运行脚本使用 Linux 路径，默认平台目录为 /root/Pipette，Isaac Python 为 /isaac-sim/python.sh。按实际环境配置路径和依赖。

## 冻结代码：先逐任务开发，再逐任务测试

在项目根目录执行，替换唯一实验名称。

~~~bash
/isaac-sim/python.sh -m agent_benchmark.study prepare \
  --study results/agent_benchmark/UNIQUE_EXPERIMENT --model MODEL_AND_DEPLOYMENT
/isaac-sim/python.sh -m pipette_tasks.pick_up_the_tube develop \
  --study results/agent_benchmark/UNIQUE_EXPERIMENT
/isaac-sim/python.sh -m pipette_tasks.pick_up_the_tube run \
  --study results/agent_benchmark/UNIQUE_EXPERIMENT --index 0
~~~

准备阶段为[五个已有完整实验批次的任务](pipette_tasks/README.md)各生成一个 `dev_0` 布局和 100 个测试布局，并记录声明的模型、源码快照及哈希。使用新的实验目录。准备阶段结束时，各任务仍待开发。取得本任务首次完整成功后，任务目录生成 `freeze.json`。正式入口会重新核对开发阶段、原生评估、动作日志、视觉证据及原任务时限。每个任务独立放行。

启动后，Coding Agent 要在返回的回合目录读取能力、实际查看图像，并通过既有任务控制接口选择模块和参数。开发与测试都在平台原时限内运行，一回合最多两次真实抓取。每个正式布局只启动一次评价。评价开始前的基础设施失败可重试一次，评价后的中断留档并记入未完成数。

查看进度。

~~~bash
/isaac-sim/python.sh -m agent_benchmark.study status \
  --study results/agent_benchmark/UNIQUE_EXPERIMENT
~~~

TCP 任务可以使用本地标定流程生成的运动资格，在 `prepare` 时传入 `--qualification PATH`。TCP 后端会核验资格、硬件和证据。

每个任务目录包含 `experiment.json`、`episodes/`、`summary.json` 和 `REPORT.md`。首胜归档后生成 `freeze.json`。实际暂停开发时使用 `pause --reason ...` 与 `resume` 记录起止；仿真器确认退出后，可用 `interrupt --reason ...` 登记遗留回合，正式布局另带 `--index`。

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
- pipette_tasks 提供五个任务的独立入口，robot_base 提供标准回合证据、放行核验和任务报告。
- config、releases 提供配置与发布源码。
- tests 提供接口、几何和控制约束检查。

旧批次按原始实验目录和源码快照追溯。新增任务开发按项目指南建立自己的记录。
