# Pipette 历史源码和发布快照

本目录保留早期实验、脚本和冻结发布的原始文件内容。历史脚本使用原目录和模块名。复核旧批次时从迁移前提交创建独立工作树，在其根目录使用当时的命令、源码路径与记录。

```bash
git worktree add --detach ../pipette-historical 855cf33
```

当前五项任务使用 [Pipette 任务入口](../tasks/README.md)，新实验记录在项目内独立的结果目录中。

`config/` 保存旧布局，`docs/agent_benchmark/` 保存原文档审计记录。`generalization/` 保存清理前的完整阶段配方与移液枪上架辅助器，`cap/equipment.py` 保留旧固定布局生成器。清理前源码可从提交 `5b031c4` 核对。
