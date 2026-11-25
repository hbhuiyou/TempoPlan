# 使用已冻结首胜测试新布局

AutoBio 的开发首胜、源码、适配器、原生评估器和标定继续按原实验核验。正式种子清单在每个测试批次单独声明。已有可核验首胜时，可以为同一任务创建一个使用不同种子的批次。

以下以已经取得开发首胜的双臂拧盖任务为例。`--directory` 指向原实验目录，`new_layouts` 是新正式批次名。

```bash
python -m tasks.formal_batch declare new_layouts --task screw_tighten \
  --directory results/my_screw --seed-file results/new_seeds.json
python -m tasks.formal_batch test new_layouts --task screw_tighten \
  --directory results/my_screw --layout test_400
python -m tasks.formal_batch status new_layouts --task screw_tighten \
  --directory results/my_screw
```

种子文件接受 JSON 数组，例如 `[400, 417, 482]`。也接受 `test_400` 形式的 ID。生成新清单时，可改用 `--seed-start 400 --test-count 100`，或 `--master-seed 400 --test-count 100` 生成随机 episode seeds。AutoBio 按数字种子复位，`dev_0` 与 `test_0` 都会使用种子 0，批次会拒绝这种重叠。

批次保存在原实验的 `run/test_batches/new_layouts/`。其 `batch.json` 保存本批声明的布局，测试结果写入各自的 `episodes/test/`、`summary.json` 和 `REPORT.md`。原实验中的正式回合或中断记录继续留在原目录。新批次的统计按新清单计算。需要另一份清单时，使用新的批次名。

`--task` 也可指定 `thermal_open` 或 `transfer_tube`。如发生中断，确认仿真进程已停止后，用 `reconcile` 和 `--layout`、`--reason` 登记该批次的中断。
