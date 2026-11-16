# 冻结的相机消融版本

同一份 `ablation/policy.py` 保留四种模式：`legacy_top`（原顶视识别）、`top`（增强顶视）、`main`（主相机单视角）、`top_main`（双视角）。单相机版本、共用动作代码和感知代码均保留；运行时通过 `CAP_VIEW_MODE` 选择，不能直接编辑冻结文件。

推荐由工程根目录的 `ablation.run` 启动，它会核对代码、控制器和布局哈希，并为每次试验创建独立仿真。使用新的输出标签复现：

```bash
cd '/root/Coding Agent'
PYTHONDONTWRITEBYTECODE=1 /isaac-sim/python.sh -u -m ablation.run compare mv_study_v1 --tag NEW_TEST_TAG
```

本版本对应正式记录 `results/mv_paired_20/`。完整方案见 `ablation/STUDY.md`，结果以该目录最终 `REPORT.md` 与 `completion_audit.json` 为准。运行中的中间统计不代表最终结论。
