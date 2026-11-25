# 用已冻结的首胜测试新布局

首次完整成功后，原实验的 `freeze.json`、开发回合、执行源码、策略身份、标定和任务条件作为后续批次的依据。正式布局在各批次启动前单独声明。换一组布局时创建一个新批次，即可沿用同一任务的首胜。

从平台任务入口取得原有的适配器、控制器、资格身份、策略和审核函数后，可用以下接口声明和执行正式批次。

```python
from formal_testing import FormalBatch
from robot_base.experiment import Experiment

origin = Experiment("results/run_001", ".")
batch = FormalBatch.declare(origin, "new_layouts", ["test_400", "test_417"])

batch.run("test", "test_400", arm=arm, platform=adapter, identity=identity,
          policy=policy, review=review)
batch.report("your_task", "任务名称")
```

后续进程用 `FormalBatch(origin, "new_layouts")` 打开已有批次。批次数据与各回合写在 `test_batches/new_layouts/`，包括 `batch.json`、`experiment.json`、`episodes/test/`、`summary.json` 和 `REPORT.md`。

平台按声明的 ID 复位，并沿用原任务时限。若平台需要种子表或场景偏移，可通过 `layout_data=` 写入本批次的 `layouts.json`。接入端用 `batch.layout_data()` 读取经哈希核对的数据，再交给平台复位。平台应确保实际布局与开发布局独立，并限制策略从当轮观测选择目标与动作。

批次每次启动都会重新核对原任务首胜与冻结源码，同时单独核对本批布局。原实验中的测试记录和统计继续归原批次。更换布局时使用新批次名，让各批次保留各自的分母、未完成数和证据。
