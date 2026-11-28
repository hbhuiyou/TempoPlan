# 模型切换后的正式评测

系统报告模型切换时，记录切换边界并核对运行中的回合。记录按模型段保存，报告注明精确部署名称与会话上下文的可核验范围。
历史入口用于复核当时声明的模型分段协议。新实验按[当前任务流程](../../../tasks/README.md)声明模型、布局和证据目录。

```bash
PYTHONDONTWRITEBYTECODE=1 python3 experiments/model_segment_20261115/runner.py status
PYTHONDONTWRITEBYTECODE=1 python3 -u experiments/model_segment_20261115/runner.py run --task TASK --index INDEX
PYTHONDONTWRITEBYTECODE=1 python3 experiments/model_segment_20261115/archive.py
```

按所属模型段的台账核对布局。逐回合实际审图并使用已有模块，保留失败和中断，按该段冻结的代码和原任务时限计分。

若系统再次报告模型切换，应记录发生边界，先完成或核对运行中的回合，再建立新的独立模型段，避免合并不同模型；精确部署 ID 无法核实时如实记录。冻结校验通过不代表模型身份已经独立核实。
