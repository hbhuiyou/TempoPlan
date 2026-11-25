# AutoBio 本地复现

代码提供热循环仪开盖、离心管转移和双臂拧紧离心管盖的适配器、公共动作及交互通道。需要安装原 AutoBio 仿真平台及其依赖，当前适配器的平台路径为 `/root/AutoBio/autobio`。全部动作在仿真中执行。开发、调参和正式测试均使用平台原时限，热循环仪开盖为 22.5 秒，离心管转移为 15 秒，拧紧离心管盖为 45 秒。超时回合记为失败。

每个 Agent 使用自己的独立目录。标定文件、观测、决策、成功回合与失败分析在本地生成。任务策略仅使用公共指令、当前审查过的图像、RGB-D 测量和自身机器人状态。平台侧原评估器负责最终任务判据。

## 三个任务共用的 TCP 恢复流程

热循环仪开盖、离心管转移和双臂拧盖全程启用同回合 TCP 恢复。收到 `result_XXX.json` 中的 `tracking_retry_required`、`endpoint_retry_required` 或 `tcp_retry_required` 时，当前动作已经停止，后续步骤暂停。下一轮 `observation_XXX.json` 的 `tcp_retry_status` 指明停止状态，双臂还提供 `tcp_retry_arm`。

查看新 RGB-D 和实测 TCP，用当前 `measurement_id` 提交单独一条 `move_tcp_pose`、`move_relative`、`rotate_relative` 或 `hold`。双臂在原手臂上恢复。修正成功后按新观测继续尚未执行的步骤，已完成的闭爪、释放和保持依原记录计数。热循环仪的阶段计算助手可生成普通计划，恢复时直接写入只含单条动作的决策文件。

轨迹位置超限报告实测误差和阈值。终点位置或姿态超差报告实测误差和稳定性。控制器收敛窗口耗尽、保持漂移和轨迹步数预算耗尽同样进入恢复。各任务原运动阈值和回合时限适用，平台运动保护、状态不可用和回合超时仍结束回合。回合结束时若仍有待恢复动作，按失败计分。正式放行核对恢复的停止反馈、新观测与动作完成记录。

## 热循环仪开盖

首先在已检查有空载运动余量的场景中生成本地标定。

```bash
python -m tasks.thermal_open.run calibrate --directory results/my_thermal
```

运行开发回合。首次完整成功自动冻结当前代码、提示词、配置与本地标定。未成功时，新调用继续创建自己的开发回合。

```bash
python -m tasks.thermal_open.run development dev_0 --directory results/my_thermal
```

首次完整成功时自动冻结。`test` 启动平台前会重新核对本实验的首胜、原生评估、动作日志、图像证据和原时限。`freeze` 可用于补写已成功回合中断的冻结归档。

随后测试并查看进度。默认预先声明 100 个测试种子，从 200 开始；首次创建实验时可用 `--test-count` 修改数量，用 `--test-seed-start` 指定起始种子。

```bash
python -m tasks.thermal_open.run test test_200 --directory results/my_thermal
python -m tasks.thermal_open.run status --directory results/my_thermal
```

运行器输出当前回合的 `decisions/` 路径。下面命令中的 `ATTEMPT` 取该路径的父目录。Agent 实际查看 `decisions/observation_XXX.json` 中的图像后，再提交对应决策。可使用参数辅助入口，阶段、像素与参数均由 Agent 根据当前观测确定。

```bash
python -m tasks.thermal_open.decide 0 start --channel "$ATTEMPT/decisions" \
  --pixel U V --reason "当前图像中的定位与动作理由"
```

完成后查看 `decisions/review_observation.json` 的图像，再写入 `decisions/review.json`，提供 `measurement_id`、实际查看的 `viewed_images`、`reason` 和 `verdict`。完整成功要求原评估器通过、动作成功或已完成恢复，并有释放、退出与稳定的最终视觉证据，全部在原 22.5 秒内。视觉来源记录为 `self_reviewed`。

## 离心管转移

同样先生成自己的标定，再跑开发回合；首次成功后自动冻结。

```bash
python -m tasks.transfer_tube.run calibrate --directory results/my_transfer
python -m tasks.transfer_tube.run development dev_0 --directory results/my_transfer
```

没有开发成功时，`freeze` 会报错；测试前必须先取得首次完整成功。

随后进行测试并查看进度。

```bash
python -m tasks.transfer_tube.run test test_200 --directory results/my_transfer
python -m tasks.transfer_tube.run status --directory results/my_transfer
```

Agent 根据 `decisions/instruction.json` 的公开任务指令和本轮图像选取源物体及目标孔位，提交 `decision_XXX.json`。完成后提交最终视觉审核，要求试管落座、释放、工具退出与稳定，并满足原 15 秒时限。

## 拧紧离心管盖

使用 AutoBio 原生 `screw_tighten` 场景和评估器，两台 Aloha VX300s 共用 45 秒仿真预算。先审查初始场景，再分别做空载探针。

```bash
python -m tasks.screw_tighten.run inspect dev_0 --directory results/my_screw
python -m tasks.screw_tighten.run calibrate --directory results/my_screw
python -m tasks.screw_tighten.run development dev_0 --directory results/my_screw
python -m tasks.screw_tighten.run status --directory results/my_screw
```

运行器在每个回合自己的 `decisions/` 写入能力、公开指令和 `observation_XXX.json`。查看本轮 RGB 后，提交对应的 `decision_XXX.json`。公共动作填写 `measurement_id`、`viewed_images`、`reason`、`arm` 和 `actions`，其中 `arm` 取 `cap_arm` 或 `tube_arm`。动作条目使用公共动作名 `name` 和参数字典 `parameters`。相机名和动作参数见 `capabilities.json`。`observe` 可在不推进仿真时间的情况下切换视角；`cap_align` 和 `cap_turn` 可由当轮 RGB-D 选点生成盖臂动作。请原子写入决策文件。被拒绝的输入归档至同目录的 `*.rejected_*.json`，可按错误提示针对同一个观测重新提交。

拧盖全程按[共用恢复流程](#三个任务共用的-tcp-恢复流程)处理 TCP 停止。恢复时根据新图决定使用同臂公共动作或盖臂的 `cap_align`、`cap_turn`。

两臂释放并退离后，观察并单独执行至少 0.7 秒的 `hold`，再提交当前测量的 `finish: true`。终审使用 `review_observation.json` 中的新测量号。提交成功判据时同时提供终态的 `viewed_images` 和相同视角的静置前 `stability_images`。操作参数及终审格式见 [任务提示词](../tasks/screw_tighten/PROMPT.md)。

首次在 45 秒内经原任务评估和视觉审核成功后自动冻结，再用 `python -m tasks.screw_tighten.run test test_200 --directory results/my_screw` 开始独立测试。默认正式种子为 200 至 299。创建实验前可用 `--directory`、`--test-count`、`--test-seed-start` 和 `--model` 声明本地条件。中断的回合用 `reconcile` 保留并归类，提供布局 ID、`--interrupted-phase` 和 `--reason`。

需要按 AutoBio 官方评测脚本的随机 episode-seed 方式开展 100 轮测试时，在**同一个新的实验目录**依次执行 `calibrate`、`development` 和 `test`。`calibrate` 在该目录下生成两只机械臂各自的 `qualification.json` 和 `probes.json`。`development` 首次成功时自动冻结，并在创建实验时按 master seed 生成 100 个不同的 episode seeds；没有成功就没有冻结，`test` 会被拒绝。按 `run/experiment.json` 中的 `test_layouts` 逐项传给 `test`，每个 episode seed 只评估一次。

```bash
python -m tasks.screw_tighten.run calibrate \
  --directory results/my_screw_masterseed200
python -m tasks.screw_tighten.run development dev_0 \
  --directory results/my_screw_masterseed200 \
  --master-seed 200 --test-count 100
python -m tasks.screw_tighten.run test test_163480228 \
  --directory results/my_screw_masterseed200
```

`test` 的布局 ID 必须取自冻结后的 `run/experiment.json`，示例中的 ID 是 master seed 200 清单的首项。项目论文的“3 个 seed”指训练运行的随机种子，其结果各自再评估 100 个 episode 后汇总；这和本地固定一个策略、用 100 个 episode seeds 测试是不同统计层次。

## 参数调整与版本

每轮可按当前观测选择已声明范围内的目标、速度、途经点等参数。参数计算辅助属于提供的代码，Agent 负责实际选点、阶段选择和视觉判断。

修改固定源码、提示词或参数范围后，以新的 `--directory` 建立版本，先跑开发回合取得首次成功（自动冻结），再继续测试。新正式批次可用 `--test-seed-start 400` 声明与调参测试不同的种子。硬件与控制器匹配时，可通过 `--qualification` 显式复用复现者自己的有效标定。

```bash
python -m tasks.thermal_open.run development dev_0 --directory results/my_thermal_v2 \
  --qualification results/my_thermal/calibration/qualification.json
```

各版本的回合和失败保持独立。用来调整参数的测试记录应标记为调参测试；调整完成后的正式泛化成绩使用另行声明的新种子和布局。`summary()` 分别记录开发首次成功和本版本首次测试成功；没有开发成功的实验不会被标记为完成。

每次 `test` 命令启动一个待交互回合。各任务的 `run/summary.json` 与 `run/REPORT.md` 保存开发、测试分母、未完成数与时限内得分。原始 AutoBio 随机化的覆盖范围由平台决定，种子变化本身不能证明仪器位置泛化。
