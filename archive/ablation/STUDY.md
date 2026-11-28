# 单视角与多视角消融方案

本实验使用 `Coding Agent` 的独立控制代码，通过只读接口接入 Pipette。

## 预先确定的对照

| 条件 | 定位输入 | 识别方法 | 用途 |
|---|---|---|---|
| `legacy_top` | 仅 top RGB-D | 原 v5 使用的最大浅色连通区域及其上缘点 | 保留历史单视角基线 |
| `top` | 仅 top RGB-D | 多候选、背景排除、相对支架的突出高度检查 | 排除识别算法改进带来的混淆 |
| `main` | 仅 main RGB-D | 与增强顶视共用候选生成及评分代码 | 判断主相机单独是否已足够 |
| `top_main` | top + main RGB-D | 同样的候选生成，加世界坐标和双向重投影一致性检查 | 主对照：增加视角的贡献 |

主要比较是 `top` 对 `top_main`；`legacy_top` 对 `top` 是识别改进消融，`main` 对 `top_main` 是补充相机消融。不得只比较历史顶视与新多视角后把全部差异归因于相机数量。

四组共用同一份 `ablation/policy.py` 动作程序：工具倾角 0.5 rad、手掌到抓取点 0.1034 m 标定、接近轨迹、速度、夹爪动作、5 cm 抬升与 0.5 秒保持完全相同。保留原评估器、7 秒仿真时限和 15 mm 跟踪误差门限。每个 episode 只尝试抓取一次。

目标定位仅在首次观测时执行。随后各段移动重新读取机械臂自身位置，用于计算剩余位移，但不重新定位试管。本轮检验初始定位视角的贡献，没有实现持续视觉伺服或动态腕部相机修正。

单视角指定位使用的数据子集。记录层仍为所有组保存三路图像与深度，以便诊断并保持渲染负载一致；`ViewAPI` 在交给感知函数前只保留该组允许的相机。wrist 不用于本轮定位，也不宣称本轮解决了 wrist 启动外参问题。

增强感知保留场景先验：蓝色支架、浅色试管、试管高于支架。没有调用 VLM、物体真值、实例 ID、示教轨迹或训练接口。双视角在候选不一致时拒绝下探，不静默回退或放宽判据。本轮主要研究清洁场景的位置变化，不声称解决任意遮挡或标定误差。

## 开发与未见位置

`config/multiview_layouts_20261106.json` 使用 Pipette 原平移分布和种子 20261106，声明 4 个开发位置、20 个测试位置和独立回归位置。测试位置不用于阈值调试。

开发验证后锁定整个 release；正式运行每个位置各执行四组，共 80 次，从全新仿真开始。每个位置按四组循环移位顺序执行，20 个位置恰好使每组各有 5 次处于每种顺序。正式测试开始后冻结所有感知、动作、控制器和布局；失败保留，不能按结果修改程序并继续混算。

## 保存与复现

新增仿真入口 `ablation/bridge.py` 从原 `cap/bridge.py` 单独复制，控制与评估逻辑不变，仅增加新布局文件参数与原子 JSON 输出。旧控制器文件及旧 release 哈希不改变。

每次运行保存原始 RGB、深度、内外参、测量编号、候选及跨视角距离、动作反馈、失败日志、环境版本和原评估指标。完成的深度 NPY 会无损压缩为 `.npy.gz`，`depth_archive.json` 保存原始数据 SHA-256；`ablation.io.load_depth` 自动读取原路径或压缩文件。只有完整解压校验成功后才删除对应未压缩 NPY。

```bash
cd '/root/Coding Agent'
export PYTHONDONTWRITEBYTECODE=1
/isaac-sim/python.sh -m unittest discover -s tests -v
# 布局已生成；不要重新 prepare 覆盖。
python3 -m ablation.run freeze RELEASE_NAME
/isaac-sim/python.sh -m ablation.run dev RELEASE_NAME --mode top_main --layout dev_00 --tag NEW_DEV_TAG
/isaac-sim/python.sh -u -m ablation.run compare RELEASE_NAME --tag NEW_TEST_TAG
```

本轮不更新模型权重。测试运行冻结后的代码，不逐次调用大模型重新生成策略。最终应报告各组成功数、配对差异、失败原因、耗时，以及主要比较的配对精确检验；不能把感知一致性或错误拦截当作成功抓取。
