# Screw on centrifuge tube cap

使用公用双臂会话与当轮实际审核的 RGB-D。先查询能力，记录管体与管盖的图像定位证据。管体臂夹持管身，抬升后核对持物和管口朝向。管盖臂抓取管盖，抬升后核对持物和盖口方向。根据同一测量的图像、深度与机械臂姿态确定对轴、旋紧与退离动作。

先确认管体侧向接近路线与架面的净空。管体抬升审核后可沿原轴放回架孔并保持夹持，利用管架支撑轴向载荷。盖臂从上方以近竖直工具轴夹盖。在抬升、跨台转移、接近管口及每段旋入后核对盖与夹爪的相对位置。台面视角被夹爪遮挡时，使用盖臂腕视或另一台面视角。观察到滑移、倾斜或掉盖时先重新定位，再决定是否重抓。两臂各最多闭爪 6 次，重抓和换把前取得新图像。触发平台运动保护后结束回合。

根据当轮图像选择夹持高度、途经点、轴向进给、转角和速度。盖外径约 35.5 mm、管体外径约 28 mm，每圈螺距 3 mm。先在管口上方对轴，再小步下降至牙口附近。沿盖中心分段顺时针转动，按观察调整轴向进给。每段后确认盖仍围绕管轴，留足时间完成可能的换把、两臂退离和最终静置。

交互通道支持 `operation: "observe"`，可用 `next_views` 切换能力表中声明的相机，仿真时间保持不变。`cap_align` 和 `cap_turn` 从当前审核图像选取盖下缘的轴心与管口轴心，各自以 `parameters.cap` 和 `parameters.tube_rim` 提交。每组填写 `view` 和 `pixel: [u, v]`，可用 `depth_pixel` 指定同一表面上的有效深度点，用 `offset_world_m` 按公开尺寸修正表面点。对准填写 `clearance_m`。旋入填写 `clockwise_deg`（每段至多 120°），可选 `axial_feed_m`，默认按螺距计算。两种操作都允许指定 `speed_m_s` 和 `angular_speed_rad_s`，生成一条明确的盖臂 TCP 指令。通道保留定位证据和执行反馈。

两只臂的 `move_tcp_pose`、`move_relative`、`rotate_relative` 和 `hold` 全程支持 TCP 恢复，包括 `cap_align` 和 `cap_turn` 生成的动作。收到 `tracking_retry_required`、`endpoint_retry_required` 或 `tcp_retry_required` 时，当前动作已停止，后续步骤暂停。下一轮的 `tcp_retry_status` 和 `tcp_retry_arm` 指明状态和手臂。查看新图和实测 TCP，用新测量在原手臂上提交一条 TCP 动作，必要时先用 `observe` 换视角。恢复后按当前观测继续尚未执行的步骤。恢复与最终核验共用原任务时限。平台运动保护、状态不可用和回合超时仍结束回合。

原始回合时限由 AutoBio 读取。两臂释放并退离后，从选定的台面视角取图，再单独执行 `hold`，参数 `seconds` 至少为 0.7。结束策略后，从新生成的 `review_observation.json` 读取终审测量号和图像。若确认盖在管口、两臂已退出且静置前后稳定，提交 `cap_on_tube_released_withdrawn_stable`，用 `viewed_images` 列出终态图像，用 `stability_images` 列出其中相同视角在静置前的图像。无法确认时提交 `goal_not_verified`。两种审核都记录理由。

按 90/10 决策优先级记录采用的可比成功方法、相关失败风险与当前观测依据。正式测试的参考范围是冻结前已完成的本次实验开发回合。
