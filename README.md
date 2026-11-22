# VirtualCamera-YOLO26-Robot

基于 **ABB RobotStudio + C# 虚拟相机插件 + YOLO26** 的工业机器人视觉识别与**静态定位抓取**仿真项目。

项目在 RobotStudio 仿真环境中，通过一个独立的第二视图虚拟相机采集传送带工件图像，由 YOLO26 模型识别工件，再通过 Homography 单应性标定将检测框中心的像素坐标转换为世界坐标，最后通过 TCP Socket 下发坐标给 RAPID 程序，驱动 IRB2600 机器人完成吸附抓取与释放搬运。

## 系统技术路线

```
第二视图图像采集 → YOLO26 工件识别 → Homography 坐标转换 → RAPID 机器人控制 → RobotStudio 仿真抓取与释放
```

各环节对应的实现模块：

| 环节 | 实现 | 文件 |
|------|------|------|
| 第二视图图像采集 | C# RobotStudio Add-In（独立视图 + 信号触发截图） | `src/CSharp-VirtualCamera/AddInMain.cs` |
| YOLO26 工件识别 | Python + Ultralytics YOLO26n | `src/Python-YOLO/infer_one.py` |
| Homography 坐标转换 | OpenCV `perspectiveTransform`（像素 → 世界） | `src/Python-YOLO/infer_one.py` |
| RAPID 机器人控制 | TCP Socket 接收坐标 + 动态更新抓取点 | `src/RAPID/Module1.mod` |
| 仿真抓取与释放 | RobotStudio Smart Components + DO 信号 | 工作站内配置 |

## C# 第二视图虚拟相机

`AddInMain.cs` 是一个 RobotStudio General Add-In 插件，主要能力：

- 创建**独立的第二视图**（虚拟相机），配置透视相机参数（视角、位姿、FOV）模拟真实工业相机；
- 监听工件到料信号（`cameratrigger.trigger`），触发截图；
- 将截图保存到本地目录；
- 启动外部 Python 进程调用 `infer_one.py` 做 YOLO 推理；
- 读取推理结果 JSON 中的世界坐标，通过 Socket 发回 RAPID。

> 本仓库只包含插件源码，**不包含 ABB RobotStudio SDK 与编译产物**。当前源码尚未在本次审查环境中完成独立编译验证，编译运行需自行安装兼容版本的 ABB RobotStudio SDK（`ABB.Robotics.*` 命名空间）。

## YOLO26 工件识别

`infer_one.py` 加载 YOLO26n 模型，对输入截图执行目标检测，输出每个工件的检测框（bbox）、置信度与像素中心坐标。

- 模型：YOLO26n（约 239 万参数，5.4 GFLOPs）
- 训练：单类别「工件」检测，500 张仿真图像（400 训练 / 100 验证）
- 最终指标（训练记录最终值）：Precision = 0.9995，Recall = 1.000，mAP50 = 0.995，mAP50-95 = 0.994

> 训练指标来自当前仿真数据集，**不代表真实工业环境的泛化性能**。模型权重（best.pt）与完整训练数据集不包含在本仓库中。

## Homography 坐标转换

针对固定高度平面（工件顶面 Z=0.25、传送带顶面 Z=0.05）分别标定，得到像素到世界的 3×3 单应性矩阵 H。推理时取检测框中心像素坐标，经 `cv2.perspectiveTransform` 变换得到世界坐标：

```
[wx, wy, w]ᵀ = H · [u, v, 1]ᵀ
world_x = wx / w,  world_y = wy / w
```

工件平放，顶面 XY 即底面 XY，故世界抓取点取底面 Z=0.05。

**标定误差**（每个平面 25 个参考点拟合 + 8 个独立测试点验证）：

| 标定平面 | 参考点平均误差 | 参考点最大误差 | 测试点平均误差 | 测试点最大误差 |
|---------|:-------------:|:-------------:|:-------------:|:-------------:|
| 传送带顶面（Z=0.05） | 0.56 mm | 1.29 mm | 0.75 mm | 1.32 mm |
| 工件顶面（Z=0.25） | 0.57 mm | 1.06 mm | 0.70 mm | 0.91 mm |

> 标定矩阵与原始标定数据不包含在本仓库中（涉及本机路径与具体标定现场）。

## RAPID 机器人控制

`Module1.mod` 是当前工作站实际使用的正式控制程序，核心逻辑：

1. 建立 Socket 服务器（`127.0.0.1:5000`），等待插件下发视觉坐标；
2. 解析 `"x,y"` 字符串，动态写入抓取点 `pGrab.trans.x/y`（高度 `zGrab=461.98` 固定）；
3. 按示教路径走接近点 → 动态下降 → 吸附抓取（`DO_Attach`）→ 搬运 → 释放（`DO_Detach`）→ 回原点。

**工作站依赖的信号与 Smart Components**（部署本程序前需在工作站中配置）：

| 名称 | 类型 | 作用 |
|------|------|------|
| `DO_Attach` | 数字输出 | 吸附工件（脉冲触发） |
| `DO_Detach` | 数字输出 | 释放工件（脉冲触发） |
| `pz.SensorOut` | LineSensor 输出 | 工件到料检测 |
| `cameratrigger.trigger` | LogicGate 输出 | 触发虚拟相机拍照 |

## 仿真运行截图

| 工作站运行视图 | 工作站局部组件 | 仿真抓取画面 |
|:---:|:---:|:---:|
| ![工作站运行视图](assets/workstation_01.png) | ![局部](assets/workstation_02.png) | ![抓取](assets/workstation_03.png) |

标定点分布（25 参考点 Homography 标定）：

![标定点](assets/calibration_25points.png)

## 训练指标

![训练曲线](assets/yolo_metrics.png)

YOLO26n 训练过程指标（129 epochs），三条 loss 平稳收敛、验证集 loss 同步下降（无过拟合）、mAP 稳定在 0.995。

## 运行依赖和使用限制

**运行依赖：**

- ABB RobotStudio（含 SDK，用于编译并加载 C# 插件）
- Python 3.11 + Ultralytics + PyTorch + OpenCV + NumPy
- 已训练的 YOLO26n 权重 `best.pt`
- 标定矩阵 JSON 文件（`calib_top_result.json` / `calib_result.json`）

**当前限制（重要）：**

- 当前实现的是**静态定位抓取**：工件静止于拍照位，机器人再移动抓取；
- **尚未实现**动态跟踪抓取和传送带运动补偿；
- 训练指标来自当前仿真数据集，不代表真实工业环境的泛化性能；
- RobotStudio 工作站文件（.rsstn）、模型权重（best.pt）、完整数据集、标定矩阵均**不包含**在本仓库中；
- 本仓库为成果展示与技术参考，不包含可直接复现的完整运行环境配置。
