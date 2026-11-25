# 单任务跨机械臂可行性测试

最新优化见[迁移故障诊断手册](MIGRATION_DIAGNOSTICS.md)与[优化测试报告](../results/cross_robot_20261111/OPTIMIZATION_REPORT.md)。Nero与xArm7已在开发预算内抓取成功；xArm7仍超过原7秒任务时限。可用`python3 -m cross_robot.diagnose --run 回合目录 --compare 历史回合目录`进行基于日志的症状对照，用`python3 -m cross_robot.planning`离线检查姿态可行性。

以下记录保留先前一轮的测试边界；当前结果以优化报告中的最终确认回合为准。

当前范围为`pick_up_the_tube`单任务。已完成Franka、Nero、xArm7三臂尝试和六轴UR5e空载关节/闭环位姿验证，均在Isaac Sim中进行。共同调整版配方下，Franka抓取成功，Nero和xArm7在闭爪前触发运动保护；UR5e基础位姿控制通过，尚未验证抓取。最终证据与限制见[三臂及六轴报告](../results/cross_robot_20261111/THREE_ARM_GENERALIZATION.md)。

本目录为独立实验实现，冻结v2和Pipette源码不改写。桥接器沿用任务评价和交互接口，在独立后端实现Jacobian质心到link参考点转换、完整位姿前馈、按本机配置的重力前馈与限位处理。新增接口以完整TCP位姿表达轨迹，每个采样点换算为受控末端位姿；关节维数按运行时模型确定。夹爪状态按本机型关节开闭设定归一化，不把xArm7旋转读数当作米。

`recipes.py`只定义共同取试管配方，不读取机型；`control.py`只接受实际图像审阅后的像素/区域、阶段和视觉结论。`calibrate.py`根据机器人自身手指几何生成初步工具配置，`probe.py`在任务计时开始前检查张闭爪、平移和保持TCP位置的旋转。几何估计与空载通过不等于实际抓取标定完成。

最终三臂回合使用共同调整版配方及配对开发布局`dev_00`，历史回合采用当时配置。当前开发和测试统一使用平台原始时限。Franka成功回合实际4.77秒，Nero和xArm7分别在2.68秒、0.53秒停止。所有结果标记为开发验证，不用于报告泛化成功率。六轴UR5e四次空载位姿动作终点误差约0.19–1.35毫米，控制参考为末端link，不能当作已标定夹持中心或抓取成功。

启动新开发回合的例子（需要可访问GPU的环境与唯一attempt名）：

```bash
cd '/root/Coding Agent'
PYTHONDONTWRITEBYTECODE=1 /isaac-sim/python.sh -m cross_robot.run \
  --task pick_up_the_tube --robot franka_panda --layout dev_00 \
  --attempt NEW_UNIQUE_NAME --kind task \
  --tool config/cross_robot_tools/franka_panda.json
```

入口会输出交互目录，随后由当前模型调用`cross_robot.control.observe`、实际查看图像，再分别调用`execute`提交选点及阶段。不能只运行启动命令就宣称测试完成。`start_evaluation`仅允许调用一次，重抓不重置评估器。最终用`finish`保存原评分并关闭进程。

新机型可通过`--robot-spec`导入JSON描述；任务回合必须提供`--tool`，校验回合允许以末端link为参考。示例六轴描述为`config/cross_robot_robots/ur5e_gravity40.json`，不含任务抓取深度。尚需完成其工具和夹爪验证后才可用于抓取。

`config/cross_robot_20261111_layouts.json`和`protocol.json`保留将来批量实验的预备设计；本轮没有正式批量回合。`three_arm_adapted_freeze.json`记录最终三臂任务前共同版本，`three_arm_summary.json`记录实际证据与任务后源码修订。每个回合另存源码快照、原始评分、RGB-D、请求和模型决策。旧失败不覆盖；先前单任务可行性报告保留为历史记录。
