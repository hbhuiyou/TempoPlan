# Pipette Code-as-Policy 实验与结论

新 Agent 开发与对比评测从 [AGENTS.md](AGENTS.md) 开始；[任务指南](docs/agent_benchmark/START_HERE.md)、[模块参数手册](docs/agent_benchmark/MODULES.md)、[评测协议](docs/agent_benchmark/EVALUATION.md) 和 [固定提示词](docs/agent_benchmark/PROMPT.md) 说明如何复用现有模块，记录开发回合/用时，并在冻结后测试成功率。该文档入口兼容不同模型，不会自动启动实验。

2026-11-10 剩余任务扩展测试已结束：最初排除“打开离心机盖”和“锥形瓶放轨道摇床”，随后按要求跳过显微镜、不开展烧杯任务（注册表无独立烧杯项）。其余11项共61个已评分开发/验证回合，33个正式新位置回合通过18次，失败保留。见 [分类结论与完整用时](results/generalization_20261110/CONCLUSIONS.md)、[阶段用时](results/generalization_20261110/REPORT.md)、[总审计](results/generalization_20261110/completion_audit.json) 和 [运行说明](generalization/README.md)。完整用时包含代码分析/生成、启动、看图、调试、执行和验证；重启中断等待单列，已有任务仅计本轮复测。

本目录只读使用 `/root/Pipette` 的仿真平台。旧恢复入口的四个活动任务使用冻结v2底层技能：取试管、移液器转移、离心管放天平和培养皿取出；关盖在旧入口保持退役，v1可执行源码已按要求删除。本轮 `generalization/` 为独立扩展入口，重新验证关盖，并适配原Nero机器人从摇床取锥形瓶，其余使用Franka Panda；未验证实体机器人。原始需求保留于 [read.md](read.md)。不训练模型、不调用 VLA、不修改 Pipette 源码或资产。

当前接口见 [恢复流程说明](recovery/README.md)，最新结果见 [首轮恢复实验](results/recovery_round1/REPORT.md)。四个自然回合中取试管成功，另外三项分别因接近、搬运或退出异常失败。另一个受控空抓验证在同一回合中完成“确认空抓 → 自动退离张爪 → 新图像定位 → 修正重抓”，第二次夹取成功；该人为失误验证不计入自然成功率。每回合最多两次抓取，恢复预算 30 秒，原任务时限快照另外记录，不能与旧时限成功率直接比较。

## 已完成的实验

| 实验 | 范围 | 结果 |
|---|---|---|
| 初版与改进抓取 | 相同 10 个测试位置，两版共 20 次 | 初版 0/10，改进版 8/10 |
| 固定相机消融 | 另外 20 个测试位置，四组共 80 次 | 旧顶视 10/20；增强顶视、主相机、双视角均 19/20 |
| 分阶段腕部开发 | 四次开发运行，三个代码版本 | 首版成功、第二版失败、第三版两个位置成功；不能合并为冻结策略成功率 |
| 新位置模型反馈比较 | 6 个新位置，三组共 18 次 | 固定反馈、全程三视角、按需腕部均 6/6 |
| 五任务共享模块 | 每任务 1 个开发位置及 3 个独立新测试位置，共 15 次正式测试 | 取试管 2/3、移液器 1/3、关盖 2/3、天平 1/3、培养皿 0/3；两个冻结版本分别报告 |
| v2 四任务首轮恢复 | 四个自然开发回合、一个独立受控空抓回合 | 自然任务完成 1/4；受控验证第二次抓取成功；执行异常仍会停止 |
| 剩余任务扩展与复测 | 11项，每项开发与3个正式新位置；显微镜跳过 | 正式18/33；首次扩展6/18，已有任务复测12/15；全流程计时单列 |

历史三种反馈条件见 [报告](results/feedback_paired_6/REPORT.md)、[逐次指标](results/feedback_paired_6/episodes.csv) 和 [统计及结论](results/feedback_paired_6/analysis.json)；历史五任务结果见 [完整结论](results/modular_summary/CONCLUSIONS.md)，关盖数值保留为历史记录，不属于当前活动任务。

历史相机反馈实验中，平均总输入图像为固定组 15.33 张、全程三视角 24.50 张、按需组 25.33 张；腕部图像分别为 0、8.17、7.00 张。按需组少看了 14.3% 腕部图像，但启用与重新观察的开销使总图像增加 3.4%，每例多一次决定，没有显示成功率或总输入效率收益。按需组最终 6/6 都启用腕部。本轮仅是小样本位置变化比较，各组成功率的 Wilson 95% 区间为 61.0%–100%，不能证明等效，也未验证遮挡、换物体或真机。

前两轮正式实验执行冻结程序。该相机反馈实验由当时模型会话实际查看每步图像后给出决定。三组共用顶视 RGB-D 粗定位与控制器，腕部始终只提供 RGB，不提供腕部外参、内参或深度。仿真在模型看图期间暂停，动作秒数不能解释为端到端真实延迟；模型跨试验保留上下文，六种执行次序各一次只缓和顺序影响。

历史结论：[初版对照](results/paired_10/REPORT.md)、[固定相机消融](results/mv_paired_20/REPORT.md)、[腕部开发](results/staged_summary/REPORT.md)。清理前各次运行的原始数值结果集中在 [historical_outcomes.json](results/historical_outcomes.json)。不同轮次位置不同，不能直接将 8/10、19/20 与 6/6 相减解释为方法提升。

## 空间精简

最新目录清理见 [file_cleanup_20261109.json](results/file_cleanup_20261109.json)。本次去除重复观测副本、失效状态文件、缓存与笔记本检查点，并无损压缩旧日志；深度校验索引合并至 `results/retained_depth_checksums.json.gz`。独立观测 JSON 的内容已逐项确认存在于保留的操作轨迹中。源码、配置、冻结版本及逐次结果保持不变，三类报告重建通过。

按用户要求，核验后删除原始图像、深度、重复通信文件和调试裁图；保留结论、逐次指标、模型文字决定、动作记录、必要代码和冻结版本。历史清理记录见 [space_cleanup.json](results/space_cleanup.json)，五任务清理见 [modular_summary/space_cleanup.json](results/modular_summary/space_cleanup.json)。清理后不能重新查看已删除的图像或复算深度，只能核对已保存的审计与指标。

保留 `releases/baseline_final`、`releases/improved_v5` 与 `releases/mv_study_v1`，单相机消融版本仍可复现。最近三组实验的公共源码快照、布局哈希及执行次序保留在 `results/feedback_paired_6/manifest.json` 和 `source_snapshot/`。

共享模块只保留 `releases/modular_skills_v2`。v1 的可执行源码已删除，仅保留历史清单和 [退役记录](results/modular_summary/release_retirement.json)。原有 53 个回合与新增首轮五个回合均保留结果和失败原因；每轮原始数据在核验后清理。单相机消融版本继续保留。

## 必要代码与复现

- `cap/`：机器人接口、几何、首轮冻结程序运行与只读审计。
- `ablation/`：场景特定 RGB-D 定位、四种固定视角条件与原控制器。
- `staged/`：分阶段开发入口与微步控制辅助，保留开发方案。
- `feedback/`：新位置三组模型反馈实验、接口、审计与结论生成。
- `modular/`：跨任务共享技能、任务适配组合、运行入口与审计报告。
- `recovery/`：复用 v2 的有限重抓调度、原时限快照、首轮运行与审计。
- `config/`：各轮布局；`tests/`：接口、几何与视角边界检查。

```bash
cd '/root/Coding Agent'
export PYTHONDONTWRITEBYTECODE=1
/isaac-sim/python.sh -m unittest discover -s tests -v
# 核对已完成的新实验指标并重建报告（使用精简后记录）：
/isaac-sim/python.sh -m feedback.report --prune
# 核对五任务结果；清理后使用保留的审计与数值记录：
/isaac-sim/python.sh -m modular.report
# 当前四任务恢复实验结果：
/isaac-sim/python.sh -m recovery.report
```

新执行必须使用独立结果目录和冻结配置，不能覆盖正式结果。模型反馈不是无人值守 VLM 服务，启动仿真后需要具备图像查看与工具能力的模型逐步调用控制接口。详细条件与约束见 [feedback/STUDY.md](feedback/STUDY.md)。

历史冻结测试保留原评估器和时限，具体见 [判据](results/modular_summary/CONCLUSIONS.md)。当前恢复试验保留原几何与保持判据，将回合预算显式扩展至 30 秒，同时保存原 7/10/12 秒处的任务状态和是否在原时限内结束。试管要求抬高超过 2 cm、保持至少 0.5 秒、倾角不超过 35°。独立评估器使用物体真值，控制程序不通过真值定位；当前同系统账户下的文件接口不构成恶意代码的 OS 隔离。
