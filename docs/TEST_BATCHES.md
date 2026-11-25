# Pipette 独立正式布局批次

五项任务各用本任务已有且可核验的开发首胜。正式批次单独保存场景布局，可以更换实际偏移、增加布局或调整批次大小。运行使用原研究的源码快照、模型、控制后端、任务评估器和原时限。

`--study` 指向已有的研究目录。目标任务子目录须有该任务自己的 `freeze.json`。先为目标任务声明批次，然后按 ID 逐回合测试。

```bash
python -m formal_testing declare new_layouts --task pick_up_the_tube \
  --study results/my_study --seed 400 --test-count 100
python -m formal_testing test new_layouts --task pick_up_the_tube \
  --study results/my_study --layout test_000
python -m formal_testing status new_layouts --task pick_up_the_tube \
  --study results/my_study
```

`--seed` 使用 Pipette 的原生布局采样方法，需要能导入 Pipette 的任务注册表。已有布局清单时可用 `--layout-file <路径>`，格式沿用研究布局的 `placements` 数组，每行提供 `task`、`id`、`split: "test"` 和 `group_offsets`。入口选出当前任务的正式布局，核对实际偏移与开发布局不同。布局偏移由仿真环境加载，Agent 根据当轮图像和机器人状态选择模块与参数。

启动器输出 `ready` 后，从另一终端按该任务既有的控制和审图流程操作。基础设施在开始评价前失败时，按原研究预先声明的上限重试。评价启动后的中断保留为未完成。确认相关进程停止后，可用 `reconcile`、`--layout` 和 `--reason` 登记遗留中的回合。

批次位于 `<研究目录>/<任务>/test_batches/new_layouts/`。查看 `layouts.json`、`batch.json`、`episodes/test/`、`summary.json` 和 `REPORT.md`。原 `tasks` 入口继续服务原计划中的测评与记录，新的场景清单按本页入口声明。要换清单时选新的批次名。
