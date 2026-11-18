# AutoBio 本地复现

代码提供热循环仪开盖和离心管转移的适配器、公共动作、交互通道与参数计算辅助。需要安装原 AutoBio 仿真平台及其依赖，当前适配器的平台路径为 `/root/AutoBio/autobio`。全部动作仅用于仿真。开发、调参和正式测试均使用平台原时限，热循环仪开盖为 22.5 秒，离心管转移为 15 秒。超时回合记为失败。

每个 Agent 使用自己的独立目录。标定文件、观测、决策、成功回合与失败分析在本地生成。任务策略仅使用公共指令、当前审查过的图像、RGB-D 测量和自身机器人状态。平台侧原评估器负责最终任务判据。

## 热循环仪开盖

首先在已检查有空载运动余量的场景中生成本地标定。

```bash
python -m tasks.thermal_console_v2 calibrate --directory results/my_thermal
```

选择自行开发时，运行开发回合。首次完整成功自动冻结当前代码、提示词、配置与本地标定。未成功时，新调用继续创建自己的开发回合。

```bash
python -m tasks.thermal_console_v2 development dev_0 --directory results/my_thermal
```

选择直接测试发布代码时，在标定后直接冻结。该操作产生源码快照，首次开发成功字段保持为空。

```bash
python -m tasks.thermal_console_v2 freeze --directory results/my_thermal
```

两种入口随后均可测试，并查看进度。默认预先声明 100 个测试种子，从 200 开始；首次创建实验时可用 `--test-count` 修改数量，用 `--test-seed-start` 指定起始种子。

```bash
python -m tasks.thermal_console_v2 test test_200 --directory results/my_thermal
python -m tasks.thermal_console_v2 status --directory results/my_thermal
```

运行器等待 Agent 交互。Agent 实际查看 `channel/observation_XXX.json` 中的图像后，再提交对应决策。可使用参数辅助入口，阶段、像素与参数均由 Agent 根据当前观测确定。

```bash
python -m tasks.thermal_decide_v2 0 start --directory results/my_thermal \
  --pixel U V --reason "当前图像中的定位与动作理由"
```

完成后查看 `channel/review_observation.json` 的图像，再写入 `channel/review.json`，提供 `verdict`。完整成功要求原评估器通过、无动作失败，并有释放、退出与稳定的最终视觉证据，全部在原 22.5 秒内。视觉来源记录为 `self_reviewed`。

## 离心管转移

同样先生成自己的标定，再选择开发或直接冻结。

```bash
python -m tasks.transfer_console calibrate --directory results/my_transfer
python -m tasks.transfer_console development dev_0 --directory results/my_transfer
```

直接冻结路线使用下面的命令替代开发命令。

```bash
python -m tasks.transfer_console freeze --directory results/my_transfer
```

随后进行测试并查看进度。

```bash
python -m tasks.transfer_console test test_200 --directory results/my_transfer
python -m tasks.transfer_console status --directory results/my_transfer
```

Agent 根据 `channel/instruction.json` 的公开任务指令和本轮图像选取源物体及目标孔位，提交 `decision_XXX.json`。完成后提交最终视觉审核，要求试管落座、释放、工具退出与稳定，并满足原 15 秒时限。

## 参数调整与版本

每轮可按当前观测选择已声明范围内的目标、速度、途经点等参数。参数计算辅助属于提供的代码，Agent 负责实际选点、阶段选择和视觉判断。

修改固定源码、提示词或参数范围后，以新的 `--directory` 建立版本并重新冻结，再继续测试。新正式批次可用 `--test-seed-start 400` 声明与调参测试不同的种子。硬件与控制器匹配时，可通过 `--qualification` 显式复用复现者自己的有效标定。

```bash
python -m tasks.thermal_console_v2 freeze --directory results/my_thermal_v2 \
  --qualification results/my_thermal/calibration/qualification.json
```

各版本的回合和失败保持独立。用来调整参数的测试记录应标记为调参测试；调整完成后的正式泛化成绩使用另行声明的新种子和布局。`summary()` 分别记录开发首次成功和本版本首次测试成功，直接冻结的实验不产生虚构的开发成功记录。

批量脚本沿用上述本地实验生命周期，热循环仪使用 `python -m tasks.thermal_batch test_200 --directory ...`，转移使用 `python -m tasks.transfer_batch 200 --directory ...`。每次命令启动一个待交互回合。原始 AutoBio 随机化的覆盖范围由平台决定，种子变化本身不能证明仪器位置泛化。
