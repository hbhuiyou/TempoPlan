# 现有模块与参数手册

先确定后端，再调用模块。当前模块统一位于 `platform_adapter/`，例如 `platform_adapter.cap.client`。表中能力来自现有源码，不意味着每个任务、每台机器人已经测试成功。

## 1. 公共层与两套执行协议

| 模块 | 作用 / 主要入口 | 关键输入、输出及边界 |
|---|---|---|
| `cap/client.py` | `RobotAPI(run).call(op, **args)` 文件 RPC | 连接已经启动的仿真。默认回复等待 180 秒；这是通信等待上限，不是任务的仿真限时。返回错误必须处理，不重复发动作掩盖未知执行状态。 |
| `cap/geometry.py` | 原几何校验、反投影 | 世界坐标、米、弧度、wxyz。只做数值几何，不判断物体语义。 |
| `modular/perception.py` | `point_from_pixel`、`point_from_region` | 当前观测 + 原图像素/区域 → 世界点和来源证据；仅 `top/main` 有标定 RGB-D。 |
| `ablation/io.py` | `write_json/sha256/load_depth/archive_depths` | 记录、哈希、读取及无损归档；复用它读取已压缩深度，不假设所有历史 `.npy` 仍存在。 |
| `modular/skills.py` | `MotionSkills`：抓取、搬运、放置、按压 | 旧执行协议，主要面向原 Franka 后端，含手掌参考点和米制手指假设；不是任意夹爪的通用接口。 |
| `cross_robot/geometry.py` | `tcp_from_ee/ee_from_tcp/gripper_state` | 完整工具平移与旋转、按自身单位归一化夹爪状态；`aperture_m=None` 时不能声称已知夹爪实际宽度。 |
| `cross_robot/bridge.py` | 新 TCP 执行后端，`move_tcp_pose` | 每物理步换算 TCP→EE，修正 link/COM Jacobian 参考点，按本机配置控制；拒绝旧移动和推压指令。 |

统一 TCP 的工具轴定义是 `+z` 接近轴、`+x` 闭合轴；它们随姿态旋转，不恒等于世界轴。任务目标以世界坐标输入，但姿态是“世界从 TCP”的旋转。

## 2. RGB-D 定位：值从哪里来

### `point_from_pixel(observation, view, pixel, ...)`

默认 `radius=2`：在所选深度像素周围取 5×5 邻域；`quantile=.5`：使用有效深度中位数；`max_spread_m=.03`：邻域深度跨度过大则拒绝。返回 `point_world_m`、`measurement_id`、像素、深度与样本数量。

`depth_pixel` 可指定相邻真实表面的深度采样点，反投影仍沿目标 `pixel` 的射线。只有在几何假设合理并记录来源时才这样使用；不等于已测得不可见目标的真实三维位置。

### `point_from_region(observation, view, pixel, box, band_m=.008)`

`box=[x0,y0,x1,y1]` 必须紧贴同一目标，`pixel=[u,v]` 必须在框内。它从区域前表面深度带取样，处理空心管口中心射线穿透问题。它不是自动检测器，也不能分离框内重叠物体。

### 选点与证据

- 先实际查看当前 RGB，再给像素；模型不直接猜世界坐标。
- 原图坐标从左上角开始：u 向右，v 向下。
- 当前双视图拼图有 28 像素标题。顶视原图坐标为 `(panel_x, panel_y-28)`；主视为 `(panel_x-640, panel_y-28)`。此换算只适用于当前 640×640 图像的 1280×668 拼图。
- 看图函数返回路径不代表模型看过图。把图像实际交给模型的视觉工具。
- 腕部相机当前只提供 RGB；可补充夹持/遮挡判断，不能调用上述函数获得腕部三维点。
- 相机移动后检查图像与外参同步；禁止用旧外参计算新画面。

## 3. 旧后端的已有组合技能

入口：`MotionSkills(run, measurement_id)`。由 `modular.control` 审核当前测量、记录选点与技能调用；推荐经该调度层使用，不绕过审计直接操作。

| 方法 | 参数含义 | 已有行为 |
|---|---|---|
| `grasp(point_world_m, clearance_m=.05, descent_speed=.12, continuous=False, approach_direction_world=(0,0,1))` | `point_world_m` 是工具夹取点，不是管口表面；clearance 是接近点到夹取点的距离；direction 从夹取点指向预接近点 | 张爪 → 接近 → 下降 → 闭爪。**不包含证明抬升，也不证明夹住。** |
| `approach(point_world_m, clearance_m=.05, speed=.25, continuous=False, direction_world=(0,0,1))` | clearance 单位米，允许 .01–.25；方向会归一化 | 根据工具偏移算手掌目标，移动到目标外侧；世界 +Z 接近时先升到较高处 |
| `descend(point_world_m, speed=.12, continuous=False)` | 工具夹取点及米/秒速度 | 换算工具点为手掌参考目标，移动到位 |
| `lift(height_m=.05, speed=.25, continuous=False)` | 世界 +Z 抬升高度，.005–.25 米 | 只执行抬升，随后仍须审图 |
| `place(point_world_m, clearance_m=.05, descent_speed=.12, retreat_m=None, continuous=False)` | 目标是最终工具点；不是直接把物体底面贴到支撑面 | 接近 → 下降 → 张爪 → 世界 +Z 退出；狭窄箱体需定制阶段组合，不能机械套用竖直退出 |
| `move(delta_m, speed=.20)` | 世界系手掌位移，范数不超过 .8 米 | 分成不超过约 .095 米的小段 |
| `move_continuous(delta_m, speed=.25)` | 同上，但走连续轨迹 | 不等于新 TCP 后端的 `move_tcp_pose` |
| `move_to(position_world_m, speed=.20, tolerance=.008, continuous=False)` | 目标是手掌位置；容差 .001–.015 米 | 有界迭代收敛，非工具点接口 |
| `rotate(rotation_vector_rad)` | 世界系轴角，左乘，弧度 | 自动分段；不是欧拉角，也不是 wxyz |
| `gripper(closed)` | Python 布尔值 | 开闭夹爪；闭合后的间隙只是证据，不是抓取结论 |
| `hold(seconds=.5)` | 保持仿真秒，0–4 | 执行物理保持，算入任务时间 |
| `push(delta_m, speed=.05, tracking_lead_m=.015)` | 有界接触推进；tracking_lead 是跟踪领先距离 | 返回是否完成，不能把接触受阻写成到位 |
| `force_push(direction=(0,0,-1), force_n=10, travel_m=.10, seconds=1)` | 指令力、行程与时长 | 指令力不是实测接触力；只在支持此动作的旧后端使用 |
| `press(point_world_m, direction=(0,0,-1), travel_m=.015, dwell_s=2.1)` | 目标、按压方向/行程、保持时间 | 推进到目标 → 按压 → 保持；行程 .001–.05 米 |

抓试管可使用 `grasp(管口点 + [0,0,-.025])`，然后已有 `lift(.05)`、`hold(.5)`。这里 25 毫米是任务偏移，50 毫米是接近间隙或抬升高度；数值相等也不是同一个参数。不要新增 `grasp_tube_v2` 来重复实现这些步骤。

## 4. 新 TCP 后端：推荐跨机械臂路线

| 模块 / 接口 | 作用 | 边界 |
|---|---|---|
| `cross_robot.recipes.pickup_commands(rim, current_tcp, retry=False)` | 将当前管口世界点变为共同抓取命令序列 | 任务限定为试管；`PARAMETERS` 为模块内默认参数字典，**当前函数没有每次调用的 parameters 参数**。`current_tcp` 当前实现未用于计算，不能假定它提供避障。 |
| `cross_robot.control.observe(run)` | 读取顶视/主视，存当前状态与审图拼图 | 返回 `panel/robot/phase`；模型仍需实际打开图像 |
| `cross_robot.control.execute(run, stage, reason, target=None, verdict=None)` | 调度 `pickup/retry/assess/finish`，记录决定、来源与有限恢复 | 只支持试管；默认最多两次抓取；有新图选点与状态机约束 |
| `RobotAPI.call('move_tcp_pose', ...)` | 完整 TCP 位姿运动 | 参数：`measurement_id`、`position_world_m`、`quaternion_wxyz`、`speed_m_s`，可带 `angular_speed_rad_s`、`motion_context`；省略姿态按实现保持当前姿态 |
| `cross_robot.motion` | `MotionContract/SmoothGovernor/SettlingMonitor` | 反馈调速和有界收敛；不修改任务判据，不负责判断是否抓住 |
| `cross_robot.planning.SerialModel` | 自身串联旋转链 FK、限位 IK 筛选 | 输入自身测量模型，不接收目标真值；IK 可行不等于整个路径可达或无碰撞 |
| `cross_robot.kinematics` | 限位相关运动学计算 | 不按某一台机器人固定七轴写任务 |
| `cross_robot.qualification` | 实测自身模型、空载运动与夹爪适配，绑定配置与源码 | 新硬件/工具/驱动/源码不匹配则旧资格失效；`motion_only` 不等于抓取适配 |
| `cross_robot.calibrate/probe/robots` | 工具初估、空载探针、机器人描述适配 | 工具几何初估不是所有物体的抓取标定 |
| `cross_robot.response_probe/diagnose` | 持物/空载响应测试、日志诊断 | 单独的诊断回合，不混入主任务计时或正式成功率 |
| `cross_robot.verification.verify_grasp` | 原结果与最后视觉 `held` 结合 | 必须保留真实 `held` 证据，不从夹爪开度自动推断 |

默认试管配方参数：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `approach_tilt_rad` | .65 rad | 任务工具接近倾角，通过完整姿态转换实现 |
| `clearance_m` | .05 m | 抓取点上方预接近间隙 |
| `grasp_below_rim_m` | .025 m | 第一次夹取点低于当前管口的距离 |
| `retry_below_rim_m` | .04 m | 第二次夹取点低于重新观测管口的距离 |
| `proof_lift_m` | .05 m | 证明抬升高度 |
| `hold_s` | .5 s | 抬升后保持时间 |
| `transit_speed_m_s` | .25 m/s | 接近/抬升的共同峰值参数 |
| `descent_speed_m_s` | .12 m/s | 下降速度 |
| `max_attempts` | 2 | 单回合最大真实抓取次数 |

实际策略不是“像素直接当机械臂坐标”：先反投影，再施加任务偏移，再把 TCP 位姿转换为机器人自己的末端参考位姿。

若要改变这些任务参数，优先在独立任务适配器/配置层组合已有动作。当前默认配方没有参数对象入口，不能假装传入一个不存在的关键字。若确需扩展公共接口，应另存版本、记录差异并重新冻结；使用可选运动资格时，重新生成与源码匹配的记录。不要在共享工作区直接改全局字典让其他 Agent 隐式继承。

### 运动上下文

| `motion_context` | 使用条件 |
|---|---|
| `empty` | 实测夹爪张开且图像确认周围为空载运动；闭合空爪也不能使用此标记 |
| `contact_possible` | 闭爪后尚未确认夹持，或存在可能接触 |
| `visually_held` | 已有当前任务视觉 `held` 记录；工具稳定不等于视觉确认 |
| `unknown` | 无法确定负载状态，使用保守条件 |

硬保护目前包括路径位置误差 40 毫米、终点位置 15 毫米、终点姿态 .08 rad。它们不是鼓励使用的夹取误差；小把手/薄边抓取需要更严格的到位检查。不得为了让成绩通过而放宽。

## 5. 多任务组合与恢复模块

| 模块 | 作用 | 适合复用的内容 |
|---|---|---|
| `modular.programs` | `step/anchor/program_steps` | 用命名观测点 + 相对偏移描述任务；活动旧入口只含四任务，别把发布快照当作当前任务列表 |
| `modular.control` | `observe/decide/resolve/validate` | 旧技能的观测校验、锚点解析、动作调度和审计 |
| `recovery.control` | 有限重抓状态机 | 先判断空抓再退离张爪；新图重新定位；修正需有实质变化；最多两次，不能重置评价 |
| `generalization.programs` | 多任务阶段配方 | 关离心机/分光光度计、取放培养皿、天平、移液枪等历史阶段；配方存在不等于开发或泛化成功 |
| `generalization.alignment` | 物体观察点到工具运动目标换算 | 根据当前物体点与工具状态调整；物体若滑移或转动需要重测 |
| `generalization.observe` | 按需腕部 RGB | 保留固定 RGB-D 几何，不以腕部图像臆造深度 |
| `generalization.act` | 旧多任务的交互入口和源码记录 | 使用 `planner_state.json`，与新 `controller_state.json` 不兼容 |
| `recovery.run.verify_base` | 核对冻结 v2 的 13 个执行文件及发布目录 | 新任务组合可以扩展，冻结底层保持原哈希 |
| `generalization.timing` | UTC/monotonic/boot_id 时间事件、阶段账本 | 可理解其时间机制，但路径绑定历史实验；新比较使用独立账本，不能改写历史完结时钟 |

`recovery.control` 的命令阶段是 `attempt/assess/continue/finish`，新 `cross_robot.control` 是 `pickup/retry/assess/finish`；不得将阶段名称和状态文件互换。

## 6. 近期开发辅助模块

| 模块 / 函数 | 输入与作用 | 尚未保证的部分 |
|---|---|---|
| `redevelopment.actions.ground` | 当前图像点/区域 → 保存命名世界点 | 不自动识别语义 |
| `perform` | 一组受审查 TCP 命令、理由 → 执行及源码/图像记录 | 会捕获异常并返回 `execution_error`，调用者必须检查；它不是完整的有限重抓调度器 |
| `verify_grasp_pose`（`perform` 的本地命令） | 目标 TCP 与实际 TCP 比较，默认 3 毫米/.03 rad | 不满足则跳过后续闭爪；不能证明物体位置或接触正确 |
| `assess_grasp/assess_release/finish` | 显式夹持、释放、最终结论记录 | `finish` 只接受其规定的最终结论，不直接替代试管管线的结束接口 |
| `gap_on_support_plane` | 当前开口像素射线与附近已测水平支撑面相交 | 是带假设的几何推断，开口背景深度不能当支撑高度 |
| `redevelopment.programs.pose` | 构造 `move_tcp_pose` 字典，默认速度 .18、context unknown | 只是命令工厂，不执行动作、不证明可达 |
| `petri_pickup` | 前缘点、roll/pitch、默认向内 .020 米 → 抓边动作 | 默认抓点还下降 .008 米；不含抬升证明及最终放置 |
| `pipette_pickup/carry_object_point` | 由当前表面点估算抓点 / 由物体点偏差调整工具 | 偏移是几何假设；夹持不刚性时需重新观察 |
| `water_bath_pickup` | 圆柱把手抓取及上提动作组合 | 目前没有水浴锅完整成功证据，不能当作已验证开盖模块 |
| `redevelopment.clearance.shelf_clearance` | 自身手掌/手指包围盒、已测搁板、物体尺寸 → 可用 TCP 高度/姿态区间 | 不是全臂扫掠碰撞检查；物体可能相对工具旋转 |
| `cylinder_pad_inset` | 自身手指/手掌几何 + 感知半径 → 夹持插入距离区间 | 包围盒估计不是接触保证 |
| `redevelopment.perception.fit_vertical_cylinder` | 已审查 ROI、Z 高度带、初始中心 → 圆柱轴/半径与残差 | 仅近竖直圆柱，非自动检测器；倾斜/扩口形状需拒绝或另建模型 |
| `redevelopment.diagnostics/bridge` 诊断接口 | 接触报告、自身工具几何、只读射线和观察视角调整 | 场景射线/接触信息用于单列的特权诊断，不能混入纯 RGB-D 感知条件；观察视角变动也必须声明 |

归档中的扩展桥接器还有 `set_gripper_fraction`，0 表示按本机描述闭合、1 表示张开；它并非所有后端都提供，而且继承的动作清单尚未列出该扩展。只有明确确认支持此扩展的桥接器才调用；不能假设任何夹爪都有该指令。

## 7. 其余目录的定位

| 目录 | 用途 | 新 Agent 应如何处理 |
|---|---|---|
| `platform_adapter/config/` | 各实验布局、机器人工具与驱动描述 | 硬件描述可验证后复用；布局真值不作为策略输入 |
| `archive/releases/` | 冻结的历史发布 | 保持原样；比对基线，不覆盖 |
| `tests/` | 已有接口、几何和控制约束检查 | 修改相应代码时运行相关检查；文档修改不启动仿真 |
| `archive/policies/`、`archive/cap/vision.py` | 早期试管策略/感知实现 | 历史条件专用；不能无声明替换共同感知模块 |
| `ablation/` | 固定相机消融与场景特定定位 | 用于相机实验历史复现，非通用语义定位服务 |
| `archive/staged/`、`archive/feedback/` | 分阶段开发、模型反馈与腕部相机比较 | 保留独立条件，不把旧成绩混为当前 Agent 的测试 |
| `results/` | 原始结果、源码快照、结论 | 评价证据；旧数据是否对 Agent 可见由实验条件预先决定 |

## 8. 新任务优先修正什么

1. 目标是否来自当前图像？空心处深度是否取到了背景？单位、像素与外参是否一致？
2. 抓取点的语义是否正确？表面点、圆柱中心、边缘和夹取中心不能混用。
3. 目标 TCP 是否真正到位？端点容差足以通过运动检查，未必足以夹住薄边。
4. 自身手掌、手指、物体和整条路径有没有空间？先检查几何，不反复盲调姿态。
5. 抬升后是否真的持物？物体是否滑动或绕夹爪转动？
6. 是否误用了后端动作、状态字段、夹爪单位或 motion_context？
7. 只有这些排查仍显示共享能力缺失时，才记录模块缺口并单独评估扩展；不要每次失败就新增抓取实现。
