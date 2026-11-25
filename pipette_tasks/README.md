# Pipette 任务入口

每个任务有自己的可运行包、开发布局、首胜归档和测试台账。目标位姿与动作参数根据当轮图像和机器人状态计算。正式测试期间，代码、配置、模型条件及模块可用范围保持冻结。

| 任务包 | 后端 | 原策略入口与参数来源 |
|---|---|---|
| [抓取试管](pick_up_the_tube/) | TCP | [抓取配方](../platform_adapter/cross_robot/recipes.py)和[交互控制](../platform_adapter/cross_robot/control.py)。两次抓取的管口偏移、抬升和速度由配方提供。 |
| [抓取并转移移液枪](pick_up_the_pipette/) | `frozen_v2` | [抓取、退离和搬运阶段](pick_up_the_pipette/policy.py)。以当前图像定位白色手柄，抬升后退离并审图，搬运途中及到达时核对夹持。 |
| [关闭离心机盖](close_the_centrifuge_lid/) | `frozen_v2` | [接近、力控下压和稳定阶段](../platform_adapter/generalization/programs.py)。从当前俯视图定位盖的自由边。 |
| [从培养箱取出培养皿](take_out_the_petri_dish/) | `frozen_v2` | [取皿配方](../platform_adapter/generalization/programs.py)复用[侧向抓取与退出动作](../platform_adapter/modular/programs.py)。重新定位培养皿边缘，再完成取出。 |
| [离心管放电子天平](place_the_centrifuge_tube_on_the_balance/) | `frozen_v2` | [取管与放置阶段](place_the_centrifuge_tube_on_the_balance/policy.py)。从当前图像定位管盖和秤盘轮廓。固定视角难以确认夹持时用腕部图像核验。释放、退离后审图确认稳定。 |

统一入口和回合目录见[项目 README](../README.md)。上述五个任务已有历史完整批次。新实验仅以自己的评估、动作和图像记录放行并计分。

移液枪抓取阶段通过 `platform_adapter.generalization.act.act` 的 `attempt` 执行，以 `assess` 提交抬升后的视觉结论。确认 `held` 后，用 `continue` 分段调用搬运，每段之后重新观察。天平任务的放置阶段复用同模块的 `skills`，在已核验夹持后执行运输、释放和退出。每轮最多两次真实抓取，重抓从当轮的新图像确定接触点。
