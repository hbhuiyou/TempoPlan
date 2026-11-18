# AutoBio：Open thermal cycler lid

最新状态：v2 已取得 **22.47秒原限时内开发成功**，并按用户要求暂停，尚未正式测试。
成功方法、关键参数和原始证据见 [开发成功记忆](THERMAL_OPEN_SUCCESS.md)。
下文“实际结果”为 v1 历史批次，不代表最新开发状态。

实现位于本仓库 `Base-AutoBio` 分支，AutoBio 安装目录只读使用。运行环境为
`/root/autobio-env/bin/python`、MuJoCo 3.3.0、EGL 离屏渲染。

- [平台适配器](../platform_adapter/autobio.py)：同步 RGB-D、世界坐标 TCP、
  实测夹爪开度、数值 Jacobian 笛卡尔伺服、物理步和预算保护。
- [模型交互入口](../tasks/thermal_console.py)：通过 Base `RobotSession` 观察和发令，
  `Experiment` 记录、首次成功冻结、独立种子计分。
- [公开 CAD 运动学](../tasks/thermal_geometry.py)：只计算所提议的关节角对应的几何关系，
  不读取当前仪器关节真值。目标位置由当前图像选点和 Base RGB-D 定位提供锚点。
- [冻结提示词](../tasks/thermal_prompt.md)、[批次核查工具](../tasks/audit_thermal_results.py)。
- [实际实验报告](../results/thermal_open/REPORT.md)、
  [机器可读核查结果](../results/thermal_open/audited_summary.json)。

## 实际结果

按原任务 **22.5 秒限时，当前成功案例为 0，尚未取得有效首次成功**。
第 11 回合在 28.62 秒完成动作，属于超时失败。从目标创建到该超时完成记录为
35 分 57.38 秒，不能报告为“首次成功用时”。有效首次成功所需回合数和用时尚未取得。

因此历史冻结没有满足“先取得有效首次成功”的前置条件；以下保留实际执行结果，
不能据此宣称开发成功或完成合格正式验收。

冻结后的测试记录为 **0/5 次尝试成功**。其中 4 回合有原评估器完整评分，
1 回合进程退出 143、末态评估未测。原生随机化仅改变机械臂初始状态；
测试种子 100–104 与开发种子 0 分离，仪器位置固定。视觉审核为 `self_reviewed`。
空间布局泛化和独立人工视觉审核均未测。

## 接口与操作

位置为米，四元数为 `w,x,y,z`，TCP 为原机器人 `2f85:pinch` site。
相机提供光学坐标的 Z 深度、内参和世界外参；观察不推进时钟。
每个观测令牌只用于一条动作或一个显式计划。动作失败后结束回合。

优先使用 Base 的 TCP、夹爪、保持、观测和计分接口。AutoBio 控制器额外公开
`set_gripper_opening(opening)`，其中 0 为闭合参考，1 为全开参考。
部分开度用于狭窄把手接近和松开；此时运动声明 `contact_possible`。
最终完全释放后，才能用符合实测开度要求的 `empty` 运动。
全开动作有实测完成门槛，无法达到时返回明确限制，不绕过 Base 的保护。

策略在文件通道中请求模型决策。必须先实际查看当前 `observation_XXX.json`
指向的图像，再单独提交 `decision_XXX.json`，例如：

```json
{
  "reason": "当前图像中的目标与该动作选择依据",
  "viewed_images": ["当前回合图像的绝对路径"],
  "actions": [
    {"name": "hold", "parameters": {"seconds": 0.2}}
  ]
}
```

结束时提交 `{"finish": true}`。审核先查看 `review_observation.json` 对应图像，
再提交含 `verdict` 的 `review.json`。通道文件和回合目录均须保留。
不得在显示图像的同一次工具执行中提前提交依赖该图像的动作。

原评估器调用未修改的 `ThermalCyclerManipulate.check()`，开盖要求盖角与锁杆角
分别满足绝对值小于 0.003 rad。策略不读取这些评估真值。

## 核查与复现

```bash
PYTHONDONTWRITEBYTECODE=1 RUN_AUTOBIO=1 /root/autobio-env/bin/python -m unittest discover -s tests -v
PYTHONDONTWRITEBYTECODE=1 /root/autobio-env/bin/python -m tasks.audit_thermal_results
```

已执行 46 项测试，全部通过，包含真实 AutoBio 的相机、Jacobian、CAD 几何和
夹爪子步限时检查。核查脚本验证冻结源码、快照、实验条件、外部 Python/XML/插件
哈希和视觉证据，并输出独立于 Base 分母字段的未完成回合统计。

运行器命令为 `python -m tasks.thermal_console development dev_0` 或
`python -m tasks.thermal_console test test_100`。现有实验已冻结且测试种子已消费，
运行器会阻止覆盖或重跑。新实验须在开发前选择新的 `RUN`、`CHANNEL`、布局分组、
预算和完整允许模块列表（含 `set_gripper_opening`），重新标定并创建实验定义。
已有冻结文件和证据应保持不变，原始版本保存在 `run_v1/source_snapshot/`。
