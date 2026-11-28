# 单任务跨机械臂可行性测试

迁移排查见[迁移故障诊断手册](MIGRATION_DIAGNOSTICS.md)。
适用范围为 Isaac Sim 中的 `pick_up_the_tube` 单任务及新机械臂的空载接入检查。

本目录为独立实验实现，冻结v2和Pipette源码不改写。桥接器沿用任务评价和交互接口，在独立后端实现Jacobian质心到link参考点转换、完整位姿前馈、按本机配置的重力前馈与限位处理。新增接口以完整TCP位姿表达轨迹，每个采样点换算为受控末端位姿；关节维数按运行时模型确定。夹爪状态按本机型关节开闭设定归一化，不把xArm7旋转读数当作米。

`recipes.py`只定义共同取试管配方，不读取机型；`control.py`只接受实际图像审阅后的像素/区域、阶段和视觉结论。`calibrate.py`根据机器人自身手指几何生成初步工具配置，`probe.py`在任务计时开始前检查张闭爪、平移和保持TCP位置的旋转。几何估计与空载通过不等于实际抓取标定完成。

开发和测试统一使用平台原始时限。空载位姿验证的末端参考点取 link，抓取任务使用另行标定的工具中心点。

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

`config/cross_robot_20261111_layouts.json` 保存实验布局。每个回合单独保存源码快照、原始评分、RGB-D、请求和模型决策。
