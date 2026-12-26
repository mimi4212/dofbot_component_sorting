# DOFBOT 电子元件智能分拣系统

> 基于 **Atlas 200I DK A2** + **ROS2 Humble** + **昇腾 NPU（YOLOv5s）** + **DoFBOT 六自由度机械臂** 的端侧电子元件智能分拣系统。
> 在自动识别、抓取、放置的基础上，配套了 **3D 数字孪生与手动点动网页控制台**、**透视单应手眼标定**、**舵机角度闭环补偿** 与 **失败自动重试** 机制，六类元件已全部实测通过。

---

## 目录

- [功能特性](#功能特性)
- [系统架构](#系统架构)
- [硬件与软件环境](#硬件与软件环境)
- [目录结构](#目录结构)
- [快速开始](#快速开始)
- [标定流程](#标定流程)
- [自动分拣流程](#自动分拣流程)
- [关键参数与环境变量](#关键参数与环境变量)
- [模型与训练资产](#模型与训练资产)
- [常见问题与排错](#常见问题与排错)
- [工程规范与协作约定](#工程规范与协作约定)
- [实测结果与里程碑](#实测结果与里程碑)
- [相关文档](#相关文档)

---

## 功能特性

### 1. 自动分拣主程序（`main.py`）

- **端侧 NPU 推理**：YOLOv5s（`yolov5s_component.om`）经昇腾 ACL 推理，识别 6 类电子元件：
  `battery`、`capacitor`、`cement_resistor`、`relay`、`switch1`、`switch2`；支持跨类重叠框去重与工作区过滤。
- **像素 → 世界坐标标定**：使用 **11 点透视单应模型（homography）**（RMSE 3.95 mm / 最大误差 5.89 mm），把检测框中心映射到台面世界坐标 `(x, y)`。
- **官方 IK 解算**：通过 ROS2 服务 `/dofbot/kinemarics` 调用 `dofbot_moveit` 逆运动学，输出 5 个关节角。
- **分元件夹爪策略**：按类别配置预张角、抓取高度补偿、闭合角（详见[关键参数](#关键参数与环境变量)），解决“下降后闭合夹爪前伸把元件扫跑”的问题。
- **舵机角度闭环**：下降位/放置位读回 1–5 号舵机实际角度，用本地 FK 计算指尖误差，在关节空间迭代补差（最多 3 次），真实指尖误差通常收敛到 1–4 mm。
- **抓取校验与自动重试**：
  - 读取 6 号夹爪舵机角度判断是否被元件挡住；
  - 全类别检测“抬起后明显变松”（滑脱/掉落）；开关/电容类另做空夹判定；
  - 失败时不空放，跳过放置并**向机械臂方向内移 4 mm** 重新解算抓取（每轮最多 2 次尝试），配合多轮重检兜底。
- **多轮分拣循环**：每轮拍照重新检测，直到画面无元件或达到 `MAX_ROUNDS=3`；摄像头按轮次开关释放。
- **内置视频流**：后台 Flask 提供 `http://<板子IP>:5001/video_feed` 实时查看工作画面。

### 2. 3D 数字孪生网页控制台（`my_web_app/`，端口 5000）

- **3D 数字孪生**：离线加载 URDF + STL 网格（three.js r160 本地 vendor，无需联网），实时同步机械臂姿态与指尖 TCP 标记。
- **手动控制**：J1–J5 关节滑条点动、夹爪开合滑条、笛卡尔 ±20/±5 mm 步进平移（可设悬停高度）、IK 预览与执行、回初始位、急停/解除急停。
- **实时画面**：MJPEG 视频流 + 画面点选像素坐标。
- **可视化标定**：在画面上点击夹爪尖端像素 →「记录标定点」（用舵机实际角度计算 TCP）→「拟合标定」→ 自动写入 `config/calibration.json`；支持清空、查看当前标定状态与 RMSE。
- **一键自动抓取（按当前摆放识别）**：点「刷新识别」复用主程序 `ComponentIdentify`（YOLOv5s OM + 现有 `calibration.json` 单应标定）检测画面中当前摆放的元件，按从左到右编号 1–6，画面上叠加带编号的检测框、面板给出目标按钮（类别 + 世界坐标）；选中某个元件后点击「开始抓取」，按该元件实际世界坐标经 IK 解算并沿用主程序各类抓取参数（向里微调 8mm、按类别预张/闭合/高度补偿、下降与放置闭环补差），自动执行「复位 → 移动到目标上方 → 下降 → 闭合夹爪 → 上升 → 返回对应放料位 → 张开夹爪」；实时显示当前步骤/进度，全过程写入日志面板（含时间、目标编号与结果）；可随时点击「停止」中断动作；未选择目标时点击抓取会给出提示且不执行动作；每次成功后自动重新识别剩余元件。
- **通信方式**：Flask + SSE 状态推送 + 单线程串口队列，机械臂动作串行执行。

### 3. 运动学服务（`dofbot_moveit` / `dofbot_server`）

- 独立 ROS2 节点，提供 `/dofbot/kinemarics`（`dofbot_info/srv/Kinemarics`），`kin_name='ik'` 反解、`'fk'` 正解。
- 与 URDF（`dofbot.urdf`）一致；本地 `utils/arm_kin.py` 的正运动学 `fk_tip()` / `lift_tip()` 已用服务 IK 样本校验，误差 < 1.5 mm。

---

## 系统架构

```mermaid
flowchart LR
    CAM[USB 摄像头] -->|每轮拍照 / 实时画面| MAIN[main.py 分拣主程序]
    MAIN -->|图像| YOLO[YOLOv5s OM<br/>昇腾 NPU 推理]
    YOLO -->|检测框 px| CAL[像素→世界坐标<br/>11 点透视单应]
    CAL -->|目标 x,y| IK[ROS2 服务<br/>/dofbot/kinemarics]
    IK -->|5 关节角| MAIN
    MAIN -->|Arm_Lib 串口<br/>/dev/ttyAMA0| ARM[DoFBOT 机械臂<br/>J1–J5 + J6 夹爪]
    MAIN -->|MJPEG :5001| VIEW[浏览器实时画面]
    WEB[my_web_app 网页控制台 :5000<br/>3D 数字孪生 / 手动点动 / 标定] -->|同一 Arm_Lib 串口| ARM
    WEB -->|IK / FK| IK
    WEB -->|标定文件| CFG[config/<br/>calibration.json<br/>teach_points.json]
```

> 运行约束：机械臂串口 `/dev/ttyAMA0` 与摄像头 `/dev/video*` 为独占资源，**`main.py` 与网页控制台 `app.py` 不能同时运行**；`dofbot_server` 可一直常驻。

---

## 硬件与软件环境

| 项目 | 说明 |
|---|---|
| 主控 | Atlas 200I DK A2（`davinci-mini`，Ubuntu 22.04 / aarch64） |
| 机械臂 | 亚博智能 DoFBOT 六自由度机械臂（J1–J5 臂 + J6 夹爪），40pin 排线走 `/dev/ttyAMA0` |
| 摄像头 | USB 摄像头（`/dev/video0` 等，程序自动探测 0–4），640×480 |
| 视觉模型 | YOLOv5s，6 类电子元件，昇腾 `.om` 离线模型，`ais_bench` InferSession 推理 |
| 通信 | RTX/PC 通过 Type-C RNDIS 直连，板端默认 `192.168.0.2`，PC `192.168.0.101` |
| 软件栈 | ROS2 Humble、Python 3.10、OpenCV、NumPy、Flask、three.js r160（离线） |
| 网络要求 | 板端**离线运行**，不依赖任何外网资源（网页控制台的 three.js/STL/URDF 均本地提供） |
| 运行环境 | 板端 Python 需 `/usr/bin/python3`（先 `conda deactivate`），并先 `source` 的 Ascend 环境与 `setenv.sh` |

默认登录密码（说明书默认值）：root / HwHiAiUser 均为 `Mind@123`（输入不显示字符）。

---

## 目录结构

```text
dofbot_component_sorting/                 # 仓库根目录
├── README.md                             # 项目总览（本文件）
├── docs/
│   └── 常用命令.md                        # 连接、同步、启动、标定、排错、恢复速查
├── dofbot_component_sorting/             # 板端主工程（部署到 .../ros2_robot_arm/dofbot_component_sorting/）
│   ├── CMakeLists.txt / package.xml      # ROS2 包元文件（工程占位，主程序以脚本方式运行）
│   ├── launch/component_sorting.launch.py
│   ├── config/                           # 运行配置与标定
│   │   ├── calibration.json              # 像素→世界坐标 H 矩阵 + RMSE（当前 11 点透视单应）
│   │   ├── teach_points.json             # 标定点原始记录（像素 u,v ↔ TCP x,y,z + 关节）
│   │   ├── XYT_config.txt                # 初始关节角度与阈值
│   │   ├── dp.bin / offset.txt / test_XYT.txt
│   ├── model/                            # 视觉模型与标签
│   │   ├── yolov5s_component.om          # 板端昇腾离线模型（运行必需）
│   │   ├── best.onnx                     # ONNX 中间产物
│   │   ├── component_names.txt           # 6 类标签
│   │   └── fusion_result.json / kernel_meta
│   ├── scripts/                          # 辅助脚本（数据采集、自测）
│   ├── data/                             # 标注/原始数据样例
│   ├── output/                           # 运行输出（已忽略，不同步 Git）
│   └── dofbot_component_sorting/         # Python 主代码目录
│       ├── main.py                       # 自动分拣主程序（入口）
│       ├── utils/
│       │   ├── component_identify.py     # 检测结果解析 + 像素→世界坐标 + 工作区过滤/跨类去重
│       │   ├── arm_kin.py                # URDF 一致的正运动学 fk_tip / lift_tip
│       │   ├── npu_utils.py / det_utils.py  # 昇腾推理封装、YOLO 后处理/NMS
│       │   ├── dofbot_config.py          # 旧版透视/像素-关节映射与 XYT 读写
│       ├── 相机校准.ipynb                 # 原厂相机标定 notebook（参考）
│       ├── test_*.py / main-test.py / tam.py   # 原厂测试与历史脚本（保留）
├── my_web_app/                           # 3D 数字孪生网页控制台（部署到 /home/HwHiAiUser/my_web_app）
│   ├── app.py                            # Flask 路由：状态/SSE/视频/URDF/网格/关节/IK/步进/标定/一键抓取
│   ├── robot.py                          # 机械臂串口队列（含停止中断）、IK 客户端、FK、标定读写与拟合
│   ├── vision.py                         # 元件识别封装（复用 ComponentIdentify + 单应标定，输出编号 1–6 目标）
│   ├── grasp_flow.py                     # 一键抓取任务流（识别目标 → IK/闭环 → ArmService → 六类放料位）
│   ├── templates/index.html              # 控制台页面
│   ├── static/css/style.css
│   ├── static/js/app.js                  # three.js 孪生渲染、交互、SSE
│   └── static/vendor/                    # 本地离线 three.js r160 + OrbitControls + STLLoader
├── training/                             # 训练相关资产（体积大，本地保留、已从 Git 忽略）
│   ├── dataset/                          # YOLOv5 数据集（images/labels/raw_images）
│   ├── dataset.zip
│   └── exp7/                             # YOLOv5 训练输出（weights/best.pt、曲线、混淆矩阵等）
├── 开发板/                                # 板端整机备份（本地保留、已忽略）
├── dofbot_ref/                           # 原厂 URDF/STL/srv/修正版 dofbot_server.cpp 参考（已忽略）
├── .gitignore / .gitattributes / .editorconfig
└── 根目录下的 round_*_analyze.jpg / test_camera_0.jpg  # 从板子拉取的临时图片（已忽略）
```

> **部署路径约定（重要）**：板端正式路径固定为
> `/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/`（外层为工程根，内层 `dofbot_component_sorting/main.py` 为入口）；网页端固定在 `/home/HwHiAiUser/my_web_app/`。代码中多处使用该绝对路径（模型、标签、标定、模型网格），迁移目录时需同步修改。

---

## 快速开始

### 0. 前置

- 板端已连接机械臂（40pin 排线、串口 `/dev/ttyAMA0`）、USB 摄像头与**已编译的 `ros2_ws`**（`dofbot_info`、`dofbot_moveit`）；
- 如 `ros2_ws/install` 丢失，编译方法见[常见问题与排错](#常见问题与排错)中的“重建运动学服务”。

### 1. 同步代码到板子

板子（root）先清缓存目录：

```bash
rm -rf /tmp/sorting_new /tmp/webapp_new
```

Windows Git Bash 上传：

```bash
scp -r "e:/dofbot_component_sorting/dofbot_component_sorting" root@192.168.0.2:/tmp/sorting_new
scp -r "e:/dofbot_component_sorting/my_web_app"            root@192.168.0.2:/tmp/webapp_new
```

板子（root）覆盖：

```bash
cp -a /tmp/sorting_new/.  /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/
cp -a /tmp/webapp_new/.   /home/HwHiAiUser/my_web_app/
```

### 2. 启动顺序（各自一个 root 终端）

**终端 A：ROS2 运动学服务（常驻）**

```bash
conda deactivate
cd /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm
source /usr/local/Ascend/ascend-toolkit/set_env.sh
source setenv.sh
ros2 run dofbot_moveit dofbot_server
# 成功标志：✅ 运动学解算服务注册成功！ 服务名称：/dofbot/kinemarics
```

**终端 B：网页控制台（需要手动点动 / 标定时）**

```bash
conda deactivate
cd /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm
source /usr/local/Ascend/ascend-toolkit/set_env.sh
source setenv.sh
cd /home/HwHiAiUser/my_web_app
python3 app.py
# Windows 浏览器访问 http://192.168.0.2:5000
```

**终端 C：自动分拣主程序（与网页控制台互斥）**

```bash
conda deactivate
cd /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm
source /usr/local/Ascend/ascend-toolkit/set_env.sh
source setenv.sh
cd dofbot_component_sorting/dofbot_component_sorting
python3 main.py
# 实时画面：http://192.168.0.2:5001/video_feed
```

启动日志应包含：

```text
✅ 已加载相机标定：.../config/calibration.json（11 点，RMSE 3.95 mm）
🎯 步骤3：开始分拣...
```

---

## 标定流程

网页控制台（`http://192.168.0.2:5000`）完成 **像素 (u,v) → 台面 (x,y)** 标定：

1. 确认顶部状态：`机械臂就绪 / 运动学在线 / 摄像头在线`；
2. 把夹爪尖端移到标记点上方（可从正上方观察投影对齐），在实时画面上**点击夹爪尖端像素**，等待机械臂静止后点击「记录标定点」；
3. **每个新位置都要重新点击一次像素再记录**（否则会沿用上次像素产生坏点，RMSE 会飙到几十 mm）；
4. 标定点尽量覆盖整个可工作区域：中心 + 四角 + 四边中点。**离机械臂最远的两个角可能超出关节范围到不了**，可用近侧两角 + 左右边界中点代替（当前 11 点：8 个原始分散点 + 3 个边缘新点）；
5. 点击「拟合标定(≥4点)」：
   - 点数 **≥ 10** → 自动拟合 **8 参数透视单应**（`model: "homography"`，`x=(H00·u+H01·v+H02)/w, y=(H10·u+H11·v+H12)/w, w=H20·u+H21·v+H22`）；
   - 点数 **< 10** → 退回 6 参数仿射（末行 `0,0,1`），避免区域外推不稳定；
6. 结果自动写入 `dofbot_component_sorting/config/calibration.json`，`main.py` 下次启动即加载。

当前标定：**11 点透视单应，RMSE 3.95 mm，最大残差 5.89 mm，留一验证 RMS 7.0 mm / 最大 10.9 mm**。采点前可备份 `config/teach_points.json` 到 `/tmp/calib_backup/`。

---

## 自动分拣流程

```text
每轮：
  打开摄像头 → 拍照 → YOLOv5s(NPU) 检测 → 像素→世界坐标 → 逐件处理
    每件：
      计算夹爪角度（按类别取参数）
      选择放料槽位（同类多件时主/备槽轮换）
      抓取点沿径向向机械臂方向微调 8 mm（DOFBOT_GRASP_TRIM_MM）
      调用 /dofbot/kinemarics 求逆解
      尝试 1–2 次（失败则内移 4 mm 重解）：
        1/7 过渡位（预张角 pregrasp_open）
        2/7 缓慢下降到抓取位（舵机闭环修正）
        3/7 闭合夹爪到 close_angle → 读回判断是否被挡住
        4/7 抬起回初始位 → 读回判断滑脱/空夹
        5/7 正常则移到放置位（舵机闭环修正）；否则跳过放置
        6/7 张开夹爪放置
        7/7 回初始位
  本轮结束 → 回初始位 → 下一轮重拍，直到无元件或达 MAX_ROUNDS
```

**六类实测验证参数（`GRIPPER_CONFIG`）**

| 类别 | 形态备注 | 预张角 | 抓高补偿 | 闭合角 | 空夹判重 |
|---|---|---|---|---|---|
| `battery` | 大而高 | 30°（全开） | +2 mm | 130° | 仅滑脱检测 |
| `switch1` | 矮小按钮开关 | 110° | -15 mm | 155° | ✔ |
| `switch2` | 扁平薄型开关 | 110° | -6 mm | 155° | ✔ |
| `capacitor` | 立式圆柱 Ø≈21mm（易滚） | 98° | -12 mm | 155° | ✔ |
| `cement_resistor` | 长条卧放 | 30°（全开） | +2 mm | 143° | 仅滑脱检测 |
| `relay` | 黑色小方块 | 30°（全开） | +2 mm | 152° | 仅滑脱检测 |

> 高度补偿正 = 下压，负 = 抬高（单位 mm）。预张角越小开口越大；闭合角越大夹力越大。

---

## 关键参数与环境变量

```bash
# 不修改代码，现场快速试参（运行前加环境变量即可）
DOFBOT_GRASP_DROP_MM=0 python3 main.py          # 全局强制覆盖抓取高度补偿（mm）
DOFBOT_GRASP_TRIM_MM=10 python3 main.py         # 抓取点径向向里微调（mm，默认 8；负=向外）
DOFBOT_RETRY_INWARD_MM=6 python3 main.py        # 空夹/滑脱重试时再向里的距离（mm，默认 4）
DOFBOT_SWITCH_PREOPEN=105 python3 main.py       # 仅开关类：预张角（默认 110°；越小开口越大）
DOFBOT_SWITCH_DROP_MM=-9 python3 main.py        # 仅开关类：抓高补偿（同时作用于 switch1/switch2）
DOFBOT_TUNE=capacitor DOFBOT_TUNE_PREOPEN=105 DOFBOT_TUNE_DROP=-12 DOFBOT_TUNE_CLOSE=155 python3 main.py
                                               # 只对指定类别覆盖预张/高度/闭合角
```

`main.py` 内主要常量：`MOVE_SPEED=2500`、`DESCEND_SPEED=1200`、`LIFT_SPEED=1500`、`GRIPPER_SPEED=1200`、`APPROACH_BLEND=0.8`、`CLOSED_LOOP_TOL_MM=2.5`、`CLOSED_LOOP_MAX_ITER=3`、`MAX_ROUNDS=3`。

---

## 模型与训练资产

- 运行模型：`dofbot_component_sorting/model/yolov5s_component.om`（昇腾离线模型，经 `best.onnx` 转换），标签文件 `model/component_names.txt`。
- 训练资产保存在本地 `training/` 目录（**体积约 200 MB，已从 Git 忽略，不随仓库分发**）：
  - `training/dataset/`：YOLOv5 格式数据集（`images/{train,val}`、`labels/{train,val}`、`raw_images/`）；
  - `training/dataset.zip`：数据集压缩包；
  - `training/exp7/`：Ultralytics YOLOv5 训练产物（`weights/best.pt`、`last.pt`、PR/F1 曲线、混淆矩阵等；`opt.yaml` 显示 100 epochs、batch 16、imgsz 640）。
- 重新训练流程：`training/exp7` 的 YOLOv5 环境训练出 `best.pt` → 导出 `best.onnx` → ATC 转换为 `yolov5s_component.om`（`fusion_result.json` 为转换融合记录）。

---

## 常见问题与排错

| 现象 | 原因 / 解决 |
|---|---|
| `No module named 'Arm_Lib'` 或 `'ais_bench'` | 处在 conda `(base)` 环境：先 `conda deactivate` |
| `No module named 'dofbot_info'` | 启动前没 `source setenv.sh`：先进入 `ros2_robot_arm` 目录并 `source /usr/local/Ascend/ascend-toolkit/set_env.sh && source setenv.sh` |
| `./ros2_ws/install/setup.bash: No such file` | `ros2_ws/install` 丢失或工程目录被误删，见下方“重建运动学服务/恢复工程” |
| 网页顶部一直“运动学离线” | 确认终端 A 服务在线（`ros2 service list \| grep "/dofbot/kinemarics"`），再重启 `app.py`（客户端启动时只连接一次） |
| 网页日志 `✔ 标定拟合完成` 但底部 RMSE 不更新 | 板端 `my_web_app/robot.py` 为旧版本，同步仓库最新 `my_web_app` 并重启 `app.py` |
| 标定 RMSE 几十毫米 | 采点记录时未重新点击画面像素，造成“同像素不同 TCP”的坏点；删除坏点或重采（详见[标定流程](#标定流程)） |
| 抓到一半没抓起来 / 推走元件 | 1) 检查日志世界坐标与 `尖端自检`；2) 现场用 `DOFBOT_TUNE=<类别>` 调预张角/高度/闭合角；3) 圆柱类被推滚后靠轮次重检兜底 |
| `IK 关节超出范围 ...，跳过` | 目标点在机械臂可达范围外；程序已自动内移 4 mm 重试，仍超限则该件本轮跳过 |
| 摄像头/串口被占用 | `main.py` 与 `app.py` 互斥；脚本已内置 `fuser -k` 释放，但仍建议只运行一个 |
| 启动时偶发 `Arm_serial_servo_write6 I2C error` | 总线瞬时错误，随后回初始位正常即可忽略；频繁出现需检查排线与供电 |
| `Killed` / 权限不足 | 串口/摄像头需 root 运行（或用户加入 `tty,dialout` 组并重登录） |

**重建运动学服务（`ros2_ws/install` 丢失时）**：

```bash
# 1) 从原厂备份恢复工程骨架（只有源码）
cp -a /home/HwHiAiUser/ascend-devkit-master/src/E2E-Sample/ros2_robot_arm \
      /home/HwHiAiUser/E2ESamples/src/E2E-Sample/
# 2) 恢复分拣工程（从 /tmp/sorting_new 或重新 scp）
cp -a /tmp/sorting_new /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting
# 3) 关键：备份里的 dofbot_server.cpp 是旧版（未注册 /dofbot/kinemarics），
#    必须先用仓库 dofbot_ref/dofbot_moveit/src/dofbot_server.cpp（含 create_service 修正）覆盖
cp /tmp/dofbot_server_fixed.cpp \
   ros2_ws/src/dofbot_moveit/src/dofbot_server.cpp
# 4) 离线编译（约 1 分钟）
cd /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select dofbot_info dofbot_moveit
# 5) 验证
cd .. && source setenv.sh
python3 -c "import rclpy, dofbot_info; print('OK')"
ros2 pkg executables dofbot_moveit        # dofbot_moveit dofbot_server
```

> 切勿在 `/home/HwHiAiUser/E2ESamples` 执行 `git clean` / `git reset --hard` 等清理命令：其 `src/E2E-Sample/ros2_robot_arm` 未纳入 git 跟踪，会被误删（本项目曾因此丢过一次工程目录）。重要标定文件及时备份到 `/tmp/calib_backup/`，且 `/tmp` 重启会清空。

---

## 工程规范与协作约定

- **换行与编码**：全仓库统一 UTF-8、LF 换行、文件末尾单换行（`.gitattributes` + `.editorconfig` 约束）；Python/JS/CSS/HTML 缩进 4/2 空格。
- **产物不入库**：`__pycache__`、`.idea`、`*.swp`、运行输出 `output/`、根目录拉取的临时图片、`training/` 与 `开发板/` 全部在 `.gitignore` 中忽略。
- **代码结构**：
  - 运行入口只有一个：`dofbot_component_sorting/dofbot_component_sorting/main.py`；工具函数按职责放在 `utils/`（识别、运动学、推理、旧标定辅助）；
  - 网页控制台前后端分离：`app.py`（接口） / `robot.py`（机械臂与标定逻辑） / `static/js/app.js`（three.js 渲染与交互）；
  - 标定数据与参数配置集中在 `config/`，模型集中在 `model/`。
- **提交规范**：提交信息使用 `feat/fix/docs/tune/refactor` 前缀 + 中文摘要（如 `fix(grasp): ...`），改动尽量单一职责；`main` 分支与 GitHub 同步。
- **现场调参流程**：优先用环境变量验证，参数稳定后再写回 `GRIPPER_CONFIG` 默认值并提交，避免反复传代码。
- **文档同步**：启动/部署/排错命令变更时同步更新 [docs/常用命令.md](docs/常用命令.md) 与本 README。

---

## 实测结果与里程碑

- **六类元件实测**：`battery / capacitor / cement_resistor / relay / switch1 / switch2` 全部完成分拣；单轮曾出现 6 件中 5/6 首轮成功、余下 2 件第 2 轮补齐后无残留，验证了空夹/滑脱重检、内移重试与多轮兜底。
- **抓取稳定性**：通过按类预张角 + 抓高补偿 + 抓取点向里 8 mm 修正，开关与电容读回明显小于闭合指令（如 switch2 121°/155°、capacitor 149°/155°），电池 124°–126°/130°，均稳定夹住。
- **标定精度**：8 点仿射（RMSE 3.77 mm）→ 11 点透视单应（RMSE 3.95 mm，边缘新点残差由旧模型的 6–12 mm 降到 3–5 mm）。
- **里程碑**：
  - **M1**：3D 数字孪生网页控制台 + 手动点动/IK 预览/急停（已完成并验证）
  - **M2**：手眼标定（单应/仿射）+ 舵机实际角读回 + 下降/放置闭环补偿（已完成）
  - **M3**：分类抓取策略、闭环、空夹/滑脱判重与内移重试、多放料槽位（已完成）
  - **A3**：11 点透视单应标定升级 + 网页拟合修复 + 目录/文档规范化（已完成）
- **可选后续方向**：长条元件按朝向旋转 J5 夹取、抓取后视觉复检、更多类别扩展与现场数据回流训练。

---

## 相关文档

- [docs/常用命令.md](docs/常用命令.md)：连接板子、文件互传、启动命令、单项测试、环境变量速查、状态检查、故障恢复。

---

*本项目基于亚博智能 DoFBOT / 昇腾 E2E-Sample 示例工程二次开发：保留原有硬件驱动与测试脚本，重构了主分拣流程、标定与可视化控制台。原厂示例与第三方组件版权归各自作者所有。*
