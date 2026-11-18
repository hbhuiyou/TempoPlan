# v2 四任务有限重抓

当前任务为取试管、移液器转移、离心管放天平、培养皿取出。关盖已从活动入口与工作区任务组合移除，`releases/modular_skills_v1` 已删除，历史结论与退役清单保留。`releases/modular_skills_v2` 保持原哈希，其原始快照不作为活动任务列表；工作区的任务组合只包含四项。

底层运动、感知、夹取、连续轨迹和桥接器共 13 个运行文件逐项匹配 v2。新增 `recovery.control` 负责恢复状态与次数限制，`recovery.bridge` 仅封装恢复时间预算及原时限评估快照，`recovery.run` 提供四任务入口和独立布局。每回合保存恢复层及辅助依赖的源码快照与哈希，不把新调度层冒充旧 v2 原本就具有的能力。

```text
ready → attempt → pending_verification
                    ├─ held → holding → 后续任务
                    ├─ empty/lost → 自动退离、张爪 → needs_relocalization
                    │                                  → 新图像选点与参数修正 → 第二次 attempt
                    └─ uncertain / 运动执行异常 / 次数耗尽 → stopped → finish
```

视觉判断由实际查看顶视与主视图的当前模型给出，程序根据判断自动调度恢复；未接入无人值守视觉分类服务。每次抓取必须来自当前观测中的新定位，不允许沿用旧锚点。第二次必须解释如何修正，目标需改变至少 3 mm，或有明确姿态/接近方向修正；不能原样盲重试。最多两次抓取；开发、恢复和测试均使用平台原任务时限，重抓共用本回合剩余时间。夹爪开口只是辅助证据，必须观察物体是否随抬升或退出移动。

空抓判断后，程序沿上次接近方向退离 4 cm 并额外上移 2 cm，再张开夹爪、生成新观测。剩余时间不足时停止。控制异常会保留失败标志并结束，当前尚不恢复 IK 不收敛、轨迹限幅错误或已经触发原评估器的跌落失败；不会清除错误、重置物体或重置评估器来制造成功。

```bash
cd '/root/Coding Agent'
export PYTHONDONTWRITEBYTECODE=1
/isaac-sim/python.sh -m unittest discover -s tests
/isaac-sim/python.sh -m recovery.report
# 使用独立 tag，不能覆盖已有回合：
/isaac-sim/python.sh -m recovery.run run --task pick_up_the_tube --layout pilot_00 --tag NEW_TAG
# 启动后由模型获取并实际查看图像：
/isaac-sim/python.sh -m recovery.control --run RESULTS_DIRECTORY
```

`modular.run` 已转为上述四任务入口，不再提供创建新技能版本的 freeze 命令。`recovery.run prepare` 只在布局不存在时准备一次；本轮布局 `config/recovery_round1_layouts.json` 使用种子 2026110901，四个自然位置加一个独立试管受控验证位置，与此前同任务位置至少间隔 3 cm。当前是开发试运行，不宣称冻结策略新位置泛化。

决定提交给 `recovery.control --decision JSON`，通用字段为 `phase`、`measurement_id`、`inspected_views` 和 `visual_reason`：

- `phase=attempt`：steps 包含当前图像 ground、恰好一次 grasp 及验证所需抬升/短退出；第二次附加 `change_reason`。
- `phase=assess`：不给 steps，由模型提供 `verdict=held/empty/lost/uncertain`，程序生成对应动作。
- `phase=continue`：已确认持有后执行移动、旋转或放置；准备阶段也可先旋转。
- `phase=finish`：单独提交最终观测结论，结束同一评估回合。

第一轮四个自然回合中，取试管成功（4.75 s），移液器、天平、培养皿分别在接近、搬运或退出时失败。三个自然回合曾确认持有目标，但只有一个完成完整任务。单独的受控空抓验证第二次夹取成功（7.117 s），不能用来估计自然恢复成功率。

原几何、保持判据与任务时限均按平台配置执行，截止快照单独写入 `private/original_deadline.json`。受控验证在 7 秒快照已达标，但完整回合结束稍晚于 7 秒，所以严格的原时限内结束结果仍为否。本轮没有配对单次组，且预算与部分组合参数变化，不能直接与旧成功率相减解释为重试收益。详见 [首轮报告](../results/recovery_round1/REPORT.md)。

42 项检查通过。原始图片和深度在审计后清理，保留逐次指标、文字判断、图像哈希、定位锚点、技能调用、压缩轨迹及调度层源码快照。清理后可以重建报告，但不能重新查看已删除图像。
