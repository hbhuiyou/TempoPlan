# 固定相机粗定位、按图像判断引入腕部反馈

本轮是交互式开发验证，不覆盖前一轮单视角/多视角的冻结版本、布局或结果。使用既有开发位置，不能作为未见位置成功率或与上一轮 20 次结果的直接统计比较。

## 实际模型在环

模型是当前 Codex 会话。它通过 `view_image` 查看本次实际仿真的 RGB 图像，然后给出带图像依据的结构化动作，由 `staged.control` 执行；不存在后台自动调用外部 VLM 的服务。程序不会伪造模型回答，也不会用颜色阈值自动决定切换时机。

流程为：固定相机图像审查 → 批准粗接近 → 再次审查固定视角 → 若模型认为局部证据不足，则说明原因并启用腕部视角 → 查看后续三视角或选择腕部近景 → 小步运动后重新观察 → 合爪、抬升、保持、结束。若模型认为固定视角足够，也可以保留固定视角继续抓取，无须启用腕部。每个外部模型决定消耗一个观测，下一次必须重新获取图像。模型可以根据图像决定继续观察、微调或停止，不按预设距离自动启用腕部。

固定相机粗定位复用已验证的 RGB-D 和标定，用于给出接近位置建议，须由模型观察图片后批准。腕部阶段只提供 RGB：不读取、保存或提供腕部相机世界位姿、内参、深度，全部相机在此阶段的输出也仅为 RGB。渲染器仍有生成图像所需的内部相机变换；这不等于控制器获取变换。机器人自身位姿可用，用于执行相对位移。

腕部微调由模型根据可见管口、夹爪和图像变化选择相对运动。可通过小幅试探建立运动与像素变化的对应，而不将腕部像素反投影为世界坐标。图像视觉伺服与基于三维位姿的视觉伺服是不同实现路线。[Chaumette 与 Hutchinson 的教程](https://web.mit.edu/amcp/OldFiles/drg/Chaumette_Part_I.pdf)

## 约束与证据

保留原物理控制器及评估器：抬高超过 2 cm、保持至少 0.5 秒、倾角不超过 35°、7 秒仿真动作预算，执行异常计失败。腕部横向修正每步最多 6 mm，总平移每步最多 20 mm；每步后重新看图。视角启用本身不计为成功，观察不能代替实际抓取与评估。

开发首例发现原位置动作会在误差小于 6 mm 时提前返回，3 mm 试探实际仅执行约 0.22 mm。首例通过模型要求保持目标后再观察完成成功抓取，完整保留于 `results/staged_development_01/dev_00/`。第二版将所有腕部阶段移动的到位误差收紧，横向微调达到约 0.7 mm，但在带载抬升时因 4.28 mm 的误差触发执行失败；记录完整保留于 `results/staged_development_02/dev_01/`。

第三版仅在夹爪张开、横向小步不超过 6 mm 且不含竖直移动时，额外跟踪同一个 IK 目标至误差不超过 0.8 mm；24 步后仍超过 1.5 mm 则停止并报错。下降和带载抬升沿用原控制容差。这些改动仅在新 `staged/bridge.py` 中生效，不修改上一轮控制器，也不改变独立评估标准。开发版本按各自源码快照分开报告，不混算为同一冻结策略成功率。

保存每次模型实际使用的图像、SHA-256、判断理由、动作、阶段切换、机器人反馈与独立评估结果。模型视图不含物体真值，模型不用 `private/` 下的物体位姿控制动作。复用原控制器的接口边界，不宣称 OS 级恶意代码隔离。

仿真只在动作指令期间推进，模型看图和思考时物理暂停，因此 7 秒是仿真动作时间，不能代表真实机器人上的端到端延迟。模型推理墙钟时间另行记录在交互日志/试验总耗时中。

## 启动与交互

```bash
cd '/root/Coding Agent'
export PYTHONDONTWRITEBYTECODE=1
/isaac-sim/python.sh -u -m staged.run --layout dev_00 --tag NEW_TAG
# 另一终端，读取当前阶段图像包；粗定位时才允许 --geometry：
/isaac-sim/python.sh -m staged.control --run 'results/NEW_TAG/dev_00' observe --views top main --geometry
# 模型必须实际查看包中 RGB，再提交含 measurement_id、inspected_views、
# visual_reason、action（必要时 xyz_m）的 JSON：
/isaac-sim/python.sh -m staged.control --run 'results/NEW_TAG/dev_00' decide --file DECISION.json
```

此入口需要具备图像查看与工具调用能力的模型来继续交互；单独启动服务不会自动生成模型判断。旧冻结代码仍可独立复现。

## 实测开发结果

共完成四次真实仿真开发运行，按三个源码版本区分：首版 `staged_development_01/dev_00` 成功，6.47 秒；第二版 `staged_development_02/dev_01` 在带载抬升时误用微调误差门限，记失败；第三版 `staged_development_03/dev_01` 与 `dev_02` 均成功，分别为 5.90 秒和 6.92 秒。每例只合爪一次，未延长原 7 秒时限。不同版本不合并计算策略成功率。

第三版两个位置的图像导致不同的横向决定：第一例管口略偏右，选择 -Y 3 mm；第二例管口偏左，选择 +Y 6 mm。修正后均重新看图，到位误差分别约 0.71 mm 和 0.75 mm。它验证了模型根据当前图像选择方向与步幅、随后检查反馈的可行性；没有用固定动作序列替代这两个决定。

源码快照、每次模型决定及图像哈希、各阶段图像、动作反馈、独立评估结果都保留。完整结果见 `results/staged_summary/REPORT.md`，每例的 `VISUAL_TIMELINE.md` 可逐步核对模型看到的图像和选择。18 项单元测试通过；四例运行均已通过腕部字段限制、阶段顺序、图像来源、源码快照和原评估标准的审计，原 Pipette 725 个受检文件未改动，上一轮冻结版本仍有效。复现时也应执行以下审计命令。

重建并核验上述记录：

```bash
PYTHONDONTWRITEBYTECODE=1 /isaac-sim/python.sh -m staged.report \
  --runs results/staged_development_01/dev_00 results/staged_development_02/dev_01 \
         results/staged_development_03/dev_01 results/staged_development_03/dev_02 \
  --output results/staged_summary
```

存储状态更新：历史原始图像、深度与逐次开发目录已按用户要求精简，仅保留结论和数值汇总；上文原始数据路径是历史记录。最新三种模型反馈条件已完成 6 个新位置、18 次配对运行，见 results/feedback_paired_6/REPORT.md。
