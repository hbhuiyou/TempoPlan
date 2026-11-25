# LabUtopia 独立正式布局批次

Shake 与 Pour Liquid 各用本任务已冻结的开发首胜。在同一实验下，可声明新的布局 ID 和种子，继续用原策略、适配器、工具标定、评估器和原任务时限。批次启动时核对首胜、执行冻结和该批布局。

准备一个 JSON 对象，每个键是布局 ID，每个值是无符号 32 位整数种子。例如 `{"new_01": 731, "new_02": 812}`。同一批次的种子应互异，并避开开发布局的实际种子。以下以 Shake 为例，`--experiment` 直接指向该任务已有 `freeze.json` 的目录。

```bash
python -m formal_testing declare new_layouts --task shake \
  --experiment results/my_shake/experiment --layout-file results/shake_seeds.json

PYTHONPATH="$PWD:${LABUTOPIA_DEPS:-/root/work/verify_gpu/deps}:${PYTHONPATH:-}" \
  "${ISAAC_SIM_PYTHON:-/root/isaacsim/python.sh}" -m formal_testing test new_layouts --task shake \
  --experiment results/my_shake/experiment --layout new_01

python -m formal_testing status new_layouts --task shake \
  --experiment results/my_shake/experiment
```

实际执行使用项目配置的 Isaac Sim Python。LabUtopia 安装在非默认位置时设置 `LABUTOPIA_REPO`。如果 Shake 开发时传入了自定义工具文件，正式运行也用 `--tool` 传入该冻结文件。Pour Liquid 将 `--task` 改为 `pour_liquid` 并指定自己的实验目录与种子表。Pour Liquid 保留 90/10 参考方式，案例取自原实验的开发回合以及本批已计分的正式回合。

批次记录位于 `<实验目录>/test_batches/new_layouts/`。布局与报告分别保存于 `layouts.json`、`batch.json`、`summary.json` 和 `REPORT.md`，正式证据位于 `episodes/test/`，入口输出与倒液决策记录位于 `launches/`。更换清单时创建另一批次。发生中断时，确认进程停止后，用 `reconcile` 和 `--layout`、`--reason` 登记。
