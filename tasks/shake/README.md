# LabUtopia Level-1 Shake

在 Isaac Sim 中使用 Franka Panda 抓取并摇动烧杯，再保持稳定。每次复现使用独立实验目录，以该目录中的 `REPORT.md`、`summary.json` 及逐回合证据为准。

## 实验条件

| 项目 | 设置 |
|---|---|
| 仿真任务 | LabUtopia `206ad8b` 的 `level1_shake`，Franka Panda，Isaac Sim 5.1 |
| 开发布局 | `dev_00`，种子 121 |
| 预登记正式布局 | `test_00` 至 `test_29`，由根种子 42 派生 30 个唯一场景种子 |
| 单回合时限 | 原生 `ShakeTask.step()` 显式使用 2,000 步。以现场物理步长换算。YAML 另声明 1,000 步，原生实现对本任务覆盖该值。 |
| 评分 | 原生 Shake 判据、现场 RGB-D 持物审核、原时限与无动作错误 |
| 重试 | 每回合最多 1 次闭爪，正式基础设施重试上限为 0 |
| 控制 | Base TCP / 夹爪动作，目标与摇动方向由当轮测量计算 |
| 模型与数据 | 本地 RGB-D 几何策略，未加载模型权重或数据集 |
| 审核来源 | 同一方案的图像审核，标为 `self_reviewed` |
| 参考策略 | `frozen_reference`，预登记初始案例列表为空 |

## 复跑入口（复现者自己的实验）

当前策略使用 [公共 TCP 恢复流程](../../docs/WORKFLOW.md#观察执行和反馈)。轨迹偏差、终点超差、收敛窗口耗尽或保持漂移时，停止当前动作并重新观测。接近和抓取用新图定位，持杯阶段先审图确认夹持，再单独恢复动作。恢复和后续步骤共用原回合时限。

策略支持修正粗接近、下降、抬升、摇动和回位阶段的稳定 TCP 终点超差。抓取前用新俯视 RGB-D 重定位烧杯，持杯后用新图确认抓持并按原定摇动幅度和回位锚点继续。已执行的闭爪保留，按新观测恢复未完成的动作。使用独立标定和开发首胜进入正式测试。

本任务只依赖仓库内已提交的代码与预登记文件：

- [任务实现](.)包含实验流程、判据、预算和视觉处理。[Shake 适配器](../../platform_adapter/shake.py) 调用原生 `ShakeTaskController` 判据。
- [预登记文件](experiment.plan.json)：根种子 42、子种子 SHA-256 派生规则、冻结范围、预算与审核来源。

复跑步骤（每一步写进自己的目录，开发回合数不限，失败回合保留）：

```bash
python -m tasks.shake.run calibrate --output results/<your_exp>/calibration
python -m tasks.shake.run development \
  --experiment results/<your_exp>/experiment \
  --qualification results/<your_exp>/calibration/qualification/qualification.json \
  --tool results/<your_exp>/calibration/tool.json \
  --output results/<your_exp>/dev_00
python -m tasks.shake.run test \
  --experiment results/<your_exp>/experiment \
  --qualification results/<your_exp>/calibration/qualification/qualification.json \
  --tool results/<your_exp>/calibration/tool.json \
  --layout test_00 --output results/<your_exp>/test_00
```

`test` 要求该实验目录已有首次完整成功并生成 `freeze.json`，没有就先跑 `development`；每个布局单独一个 `--output` 目录，已存在的目录不能复用。标定与开发不计入正式测试分母。

## 论文实验设置核对

根据本地论文 `LabUtopia.pdf`：LabBench 使用 Franka Emika Panda 进行操作任务；物体在约 15 cm × 15 cm 区域内随机布置，并受物体尺寸和工作空间约束。任务完成后，状态还须在目标容差内连续保持 2 秒；总体指标为成功率。Shake 原子任务要求完成三次左右摇动、回到初始位置并稳定；Shake Beaker 复合任务还要求先抓取并抬升超过 20 cm。当前实现连接的是 Level-1 Shake 原子任务，判定仍以平台原生评估器为准。

论文未明确给出 Shake 评估种子和每个模型的测试轮数。本仓库的根种子和布局数以[预登记文件](experiment.plan.json)为准。

### 原生实现与论文判据差异

LabUtopia 的 `config/level1_shake.yaml` 将烧杯位置范围设为 x=`[0.19, 0.34]`、y=`[-0.075, 0.075]`，即 15 cm × 15 cm。`tasks/shake_task.py` 将任务上限设为 2,000 个物理步，按 60 Hz 换算约为 33.33 仿真秒。

论文的 Level-1 Shake 描述三次完整左右摇动并回到起始位置，通用评估协议要求最终状态连续稳定 2 秒。平台原生 `ShakeTaskController.is_success()` 按 5 次位移事件计数，每次至少 5 cm，并要求连续 60 个稳定样本。适配器使用这一原生判据，集成评分还核验动作反馈、视觉审核和原任务时限。
