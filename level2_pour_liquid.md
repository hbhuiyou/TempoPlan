# LabUtopia Level 2 Pour Liquid 开发台账

## 开发结果

第 10 轮首次通过 LabUtopia 原生任务判据。第 11 轮首次同时通过原生判据、动作执行和终态 RGB-D 审核，冻结 `experiment_v11`。按 `AGENTS.md` 补入滚动案例参考后，在 `experiment_v12` 和 `experiment_v13` 各完成一次开发验证；`experiment_v13` 冻结学习版策略。随后完成根种子 42 的 30 布局测试，原生评估通过 **10/30**。

| 指标 | 实测 |
|---|---:|
| 首次原生通过 | 第 10 轮，13.62 仿真秒，817 步 |
| 首次完整成功 | 第 11 轮，13.62 仿真秒，817 步 |
| 从开发计时起点到首次原生通过 | 18 分 40.54 秒 |
| 从开发计时起点到首次完整成功 | 20 分 15.73 秒 |
| 首次完整成功回合本身的墙钟 | 15.24 秒 |
| 最终标定探针墙钟 | 2.52 秒 |
| 最终 TCP 标定最大位置和角度误差 | 3.81 毫米，0.00965 弧度 |
| 正式原生评估 | 10/30（33.3%），95% Wilson 区间 19.2%–51.2% |
| 正式测试端到端墙钟 | 17 分 11.35 秒 |

开发墙钟以 2026-11-20 16:40:21 CST 的记录为起点，包含适配、仿真启动、排查和标定。首次原生通过于 16:59:01.536 结束，首次完整成功于 17:00:36.730 结束。第 11 轮源杯最大抬升 20.90 厘米。原生评估器在第 558 步确认倾转，在第 676 步确认回正，第 760 步通过。策略完成预设保持后于第 817 步结束。

## 实验设置

| 项目 | 设置 |
|---|---|
| 任务 | 论文附录 C.1.2 的 Pour Liquid，LabUtopia `206ad8b`，`level2_PourLiquid.yaml`，Lab_001，Franka Panda |
| 仿真环境 | Isaac Sim 5.1，60 Hz。沿用本机 Shake 接入已使用的跳过材质加载选项 |
| 开发布局 | `dev_00`，种子 121，沿用 LabUtopia 源杯和接收杯的布置范围与随机函数 |
| 单回合上限 | 原生配置 1,000 步，16.6667 仿真秒 |
| 策略 | 零样本 RGB-D 几何策略；测试期间按 90/10 案例优先级参考开发成功及本批已完成案例 |
| 预训练模型和数据集 | 未使用 |
| 原生任务判定 | 调用 `PickPourTaskController._check_phase_success` 及其原生阶段切换，根据源杯抬升、接收杯附近倾转和回正保持评分 |
| 全流程开发门槛 | 原生任务通过、时限满足、无动作错误、终态 RGB-D 审核通过。终态审核来源为 `self_reviewed` |
| 抓取次数 | 每回合最多闭爪一次 |
| 正式测试 | 30 个新布局，种子 42，固定冻结版 `experiment_v13` |

测试每轮先以已核验成功案例选择动作结构和参数，再用失败案例检查风险；倾转角在已声明的 78°–84° 范围内调整，其余杯口位置由当轮 RGB-D 重算。30/30 回合均在原生总时限内结束。每轮案例引用和决策记录随回合保存。首次测试批次中断后的案例目录已按要求删除，未进入本批案例库；新批次初始案例来自开发实验，之后只滚动引用本批已完成回合。

原生场景的已加载 USD 没有液体粒子，因此测试核验范围是原生倾倒动作及其判据。实际液体转移量未测。原生流程在源杯仍被夹持时评估回正，论文文字另外描述了释放。

## 正式测试结果

| 项目 | 结果 |
|---|---:|
| 根随机种子 / 回合数 | 42 / 30 |
| 原生评估通过 | **10/30（33.3%）** |
| 原生评估未通过 | 20/30：结束阶段为 `picking` 的 17 回合、`pouring` 的 3 回合 |
| 已启动 / 已计分 / 未完成 | 30 / 30 / 0 |
| 基础设施失败 | 0 |
| Wilson 95% 区间 | 19.2%–51.2% |
| 仿真物理时间 | 合计 246.18 秒，平均每回合 8.21 秒 |
| 测试端到端墙钟 | 17 分 11.35 秒 |
| 案例学习参数 | 倾转角 80°：2 回合，82°：4 回合，84°：24 回合 |

以上通过率只按 LabUtopia 原生 `PickPourTaskController._check_phase_success` 统计。测试的每回合记录也保留 Base 汇总字段及 `self_reviewed` 视觉审核，但它们不替代本次要求的原生判据。

## 开发回合

| 回合 | 仿真耗时 | 原生判定 | 结果 |
|---|---:|---|---|
| 1 | 1.48 秒 | 未通过 | 接近阶段 TCP 跟踪偏差触发保护，未进入抓取 |
| 2 | 16.67 秒 | 未通过 | 抓起并搬运到接收杯附近，倾转中达到整回合时限 |
| 3 | 1.25 秒 | 未通过 | 起始夹爪部分遮挡杯口，杯口深度混入夹爪像素，接近阶段触发跟踪保护 |
| 4 | 13.65 秒 | 未通过 | 从有效杯口像素定位并完成抓取搬运，倾转时触发跟踪保护 |
| 5 | 1.25 秒 | 未通过 | 侧向起始位姿通过空载标定，接近过程触发 TCP 跟踪保护 |
| 6 | 7.48 秒 | 未通过 | 完成侧向夹持，抬升动作触发 TCP 跟踪保护 |
| 7 | 5.02 秒 | 未通过 | 缩短接近行程并降低抬升速度，带载抬升仍触发 TCP 跟踪保护 |
| 8 | 7.17 秒 | 未通过 | 调整驱动增益后完成抬升轨迹，关节未在 2 秒内稳定 |
| 9 | 7.17 秒 | 未通过 | 固定目标复用逆解后，带载关节仍有速度波动 |
| 10 | 13.62 秒 | **通过** | 降低夹持预紧量后完成全部动作。自动视觉审核混淆重叠的两只烧杯 |
| 11 | 13.62 秒 | **通过** | 按接收杯高度分割终态深度，视觉审核通过，冻结成功方案 |

第 1 轮后将接近速度从 0.24 m/s 降至 0.15 m/s。第 2 轮的斜视图确认抬升后仍持有源杯。其接近动作耗时 5.45 仿真秒，后续开发改用源杯工作区上方的固定空载位姿并重新标定。起始位姿对布局固定，抓取和倾倒目标由当轮图像计算。第 3 轮后，深度采样限制在已分割的杯口连通域内。第 4 轮后，改为侧向抓取及沿工具轴倾转，以缩短倾转过程中其它关节的运动。

首次接入检查曾因评估适配器返回的诊断信息类型不符合 Base 接口而结束。输出拆成文字停止原因和结构化原生诊断后通过空载检查。接入和空载标定各有独立日志，不计入开发任务回合。


最终适配使用侧向抓取和沿工具轴倾转。Panda 控制适配使用受限的关节速度前馈，并在本次仿真中调整了机械臂驱动增益和夹持预紧量。标定记录绑定这些设置。原生任务源码、场景资产和评分函数沿用本地 LabUtopia 版本。11 个开发回合的原生轨迹及图像哈希均已核验。第 2 轮触及总时限，动作被停止，计为失败。

## 证据

- [本地论文](../LabUtopia.pdf)
- [任务实现](pour_liquid/)
- [全部开发与标定日志](results/level2_pour_liquid/)
- [首次原生通过](results/level2_pour_liquid/experiment_v10/episodes/development/dev_00/attempt_000/episode.json)
- [首次完整成功](results/level2_pour_liquid/experiment_v11/episodes/development/dev_00/attempt_000/episode.json)
- [倾转画面](results/level2_pour_liquid/experiment_v11/episodes/development/dev_00/attempt_000/observation_003_camera_1.png)
- [回正画面](results/level2_pour_liquid/experiment_v11/episodes/development/dev_00/attempt_000/observation_004_camera_1.png)
- [原生评估逐步记录](results/level2_pour_liquid/experiment_v11/episodes/development/dev_00/attempt_000/native_evaluation.json)
- [最终空载标定](results/level2_pour_liquid/calibration_12/qualification/probes.json)
- [冻结记录](results/level2_pour_liquid/experiment_v11/freeze.json)
- [实验汇总](results/level2_pour_liquid/experiment_v11/summary.json)
- [学习版冻结策略](results/level2_pour_liquid/experiment_v13/freeze.json)
- [正式批次启动入口](pour_liquid/launch_v13_batch.py)
- [正式测试清单、随机种子和案例引用](results/level2_pour_liquid/experiment_v13/test_manifest.json)
- [原生评估汇总](results/level2_pour_liquid/experiment_v13/native_summary.json)
- [每回合决策与案例引用](results/level2_pour_liquid/experiment_v13/episodes/test/)
- [测试条件及种子表](results/level2_pour_liquid/experiment_v13/experiment.json)
