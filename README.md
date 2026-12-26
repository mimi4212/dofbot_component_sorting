# DoFBOT 电子元件智能分拣系统

Atlas 200I DK A2 + ROS2 Humble + 昇腾 NPU 的 DoFBOT 六自由度机械臂分拣系统。
YOLOv5s 识别 6 类元件，经 11 点透视单应映射到台面坐标，ROS2 IK 解算后按类别参数抓取；配套离线 3D 数字孪生网页控制台（手动点动、标定、按当前摆放一键抓取）。

## 系统组成

| 模块 | 位置 | 说明 |
|---|---|---|
| 自动分拣主程序 | `dofbot_component_sorting/dofbot_component_sorting/main.py` | NPU 识别、坐标映射、IK 抓取、闭环补偿、重试与多轮分拣 |
| 运动学服务 | `dofbot_moveit` / `dofbot_server` | ROS2 服务 `/dofbot/kinemarics`，`ik` 反解、`fk` 正解，可常驻 |
| 网页控制台 | `web_console/`，端口 5000 | Flask + SSE；3D 孪生、点动、标定、按识别目标一键抓取 |
| 配置与模型 | `dofbot_component_sorting/config/`、`model/` | 标定 JSON、初始姿态、OM 模型与标签 |

运行约束：机械臂串口 `/dev/ttyAMA0` 与摄像头 `/dev/video*` 为独占资源。`main.py` 与网页控制台 `app.py` 不能同时运行；`dofbot_server` 可一直运行。

## 硬件与软件环境

| 项目 | 配置 |
|---|---|
| 主控 | Atlas 200I DK A2（`davinci-mini`，Ubuntu 22.04 / aarch64），板端 IP `192.168.0.2` |
| 机械臂 | DoFBOT J1–J5 臂 + J6 夹爪，40pin 排线串口 `/dev/ttyAMA0` |
| 摄像头 | USB 摄像头（自动探测 0–4），640×480 |
| 模型 | YOLOv5s 6 类元件，昇腾离线模型 `yolov5s_component.om` |
| 软件 | ROS2 Humble、Python 3.10、OpenCV、NumPy、Flask、three.js r160（本地离线） |
| 账号 | root / HwHiAiUser，默认密码均为 `Mind@123`（输入不显示字符） |

板端离线运行。运行前先 `conda deactivate`，并加载 Ascend 环境与 `setenv.sh`。

## 目录结构

```text
dofbot_component_sorting/                     # 仓库根目录
├── README.md
├── docs/operations.md                        # 常用命令与排错速查
├── dofbot_component_sorting/                 # ROS2 包 / 板端主工程
│   ├── CMakeLists.txt / package.xml          # ROS2 元文件占位
│   ├── launch/component_sorting.launch.py
│   ├── config/
│   │   ├── calibration.json                  # 像素→世界坐标矩阵与 RMSE
│   │   ├── teach_points.json                 # 标定点记录
│   │   ├── xyt_config.txt                    # 初始关节角度与阈值
│   │   ├── xyt_test.txt / camera_dp.bin / pixel_offset.txt  # 测试与旧版标定参数
│   ├── model/
│   │   ├── yolov5s_component.om              # 板端运行模型（必需）
│   │   ├── yolov5s_component.onnx            # ONNX 中间产物
│   │   ├── component_names.txt               # 6 类标签
│   │   └── fusion_result.json / kernel_meta/
│   ├── dofbot_component_sorting/             # Python 包
│   │   ├── main.py                           # 自动分拣入口
│   │   └── utils/                            # 识别、推理、运动学、旧标定辅助
│   ├── tests/                                # 诊断与自测脚本
│   │   ├── test_arm.py / test_arm_move.py
│   │   ├── test_camera_fix.py / test_inference.py
│   │   ├── test_coordinate.py / utils_selftest.py
│   ├── legacy/                               # 历史脚本与参考
│   │   ├── main_test.py / pose_demo.py
│   │   └── camera_calibration.ipynb
│   └── output/                               # 运行输出（已忽略）
├── web_console/                              # 网页控制台
│   ├── app.py                                # Flask 路由、SSE、API
│   ├── robot.py                              # 串口队列、IK 客户端、FK、标定
│   ├── vision.py                             # 元件识别封装（编号 1–6）
│   ├── grasp_flow.py                         # 一键抓取任务流
│   ├── templates/index.html
│   └── static/                               # css/style.css、js/app.js、vendor/
├── board_backup/                             # 本地：板端备份（已忽略）
├── reference/                                # 本地：原厂 URDF/STL/srv、修正版 dofbot_server.cpp（已忽略）
├── training/                                 # 本地：dataset/、runs/yolov5s_exp7/（已忽略）
└── artifacts/                                # 本地：临时图片与产物（已忽略）
```

部署路径固定，代码多处使用绝对路径，不要随意改名：

- 板端工程：`/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/`
- 网页控制台：`/home/HwHiAiUser/web_console/`

## 快速开始

板端（root）清理临时目录：

```bash
rm -rf /tmp/sorting_new /tmp/web_console_new
```

Windows Git Bash 上传：

```bash
scp -r "e:/dofbot_component_sorting/dofbot_component_sorting" root@192.168.0.2:/tmp/sorting_new
scp -r "e:/dofbot_component_sorting/web_console"            root@192.168.0.2:/tmp/web_console_new
```

板端 SSH（root）中覆盖（`cp` 必须在板端执行，不要在 Windows Git Bash 中执行）：

```bash
mkdir -p /home/HwHiAiUser/web_console
cp -a /tmp/sorting_new/.      /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/
cp -a /tmp/web_console_new/.  /home/HwHiAiUser/web_console/
```

旧目录迁移：若板端仍为 `/home/HwHiAiUser/my_web_app`，首次执行 `mv /home/HwHiAiUser/my_web_app /home/HwHiAiUser/web_console`。

注意：同步会覆盖板端 `config/` 下的标定文件；若板端重新标定过，先备份 `calibration.json`、`teach_points.json`，同步后再恢复。

### 启动（各自一个 root 终端）

终端 A：运动学服务（常驻）

```bash
conda deactivate
cd /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm
source /usr/local/Ascend/ascend-toolkit/set_env.sh && source setenv.sh
ros2 run dofbot_moveit dofbot_server
# 成功标志：运动学解算服务注册成功，服务 /dofbot/kinemarics
```

终端 B：网页控制台（需要点动 / 标定 / 一键抓取时）

```bash
conda deactivate
cd /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm
source /usr/local/Ascend/ascend-toolkit/set_env.sh && source setenv.sh
cd /home/HwHiAiUser/web_console
python3 app.py
# 浏览器打开 http://192.168.0.2:5000
```

终端 C：自动分拣主程序（与网页控制台互斥）

```bash
conda deactivate
cd /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm
source /usr/local/Ascend/ascend-toolkit/set_env.sh && source setenv.sh
cd dofbot_component_sorting/dofbot_component_sorting
python3 main.py
# 实时画面：http://192.168.0.2:5001/video_feed
```

## 功能说明

### 自动分拣

每轮拍照重检，直到无元件或达到 `MAX_ROUNDS=3`。单件流程：

```text
按类别取夹爪参数 → 选取放料位 → 抓取点向机械臂方向微调 8 mm
→ /dofbot/kinemarics 求逆解 → 尝试 1–2 次（失败时再内移 4 mm 重解）
→ 过渡位 → 闭环下降到抓取位 → 闭合夹爪读回判断
→ 抬起读回判断滑脱/空夹 → 正常则闭环移到放置位 → 张开 → 回初始位
```

六类抓取参数（`GRIPPER_CONFIG`，高度补偿正=下压、负=抬高）：

| 类别 | 预张角 | 抓高补偿 | 闭合角 | 空夹检测 |
|---|---|---|---|---|
| `battery` | 30° | +2 mm | 130° | 仅滑脱 |
| `switch1` | 110° | -15 mm | 155° | 有 |
| `switch2` | 110° | -6 mm | 155° | 有 |
| `capacitor` | 98° | -12 mm | 155° | 有 |
| `cement_resistor` | 30° | +2 mm | 143° | 仅滑脱 |
| `relay` | 30° | +2 mm | 152° | 仅滑脱 |

现场试参优先用环境变量，不改代码：

```bash
DOFBOT_GRASP_DROP_MM=0 python3 main.py        # 全局覆盖抓高补偿
DOFBOT_GRASP_TRIM_MM=10 python3 main.py       # 抓取点径向微调，默认 8
DOFBOT_RETRY_INWARD_MM=6 python3 main.py      # 重试内移距离，默认 4
DOFBOT_SWITCH_PREOPEN=105 python3 main.py     # 开关类预张角
DOFBOT_SWITCH_DROP_MM=-9 python3 main.py      # 开关类抓高补偿
DOFBOT_TUNE=capacitor DOFBOT_TUNE_PREOPEN=105 DOFBOT_TUNE_DROP=-12 DOFBOT_TUNE_CLOSE=155 python3 main.py
```

主要常量：`MOVE_SPEED=2500`、`DESCEND_SPEED=1200`、`LIFT_SPEED=1500`、`GRIPPER_SPEED=1200`、`APPROACH_BLEND=0.8`、`CLOSED_LOOP_TOL_MM=2.5`、`CLOSED_LOOP_MAX_ITER=3`、`MAX_ROUNDS=3`。

### 网页控制台

- 3D 数字孪生：本地 three.js + URDF/STL，实时同步关节与 TCP，可拖动、折叠。
- 手动控制：J1–J5 滑条、夹爪开合、笛卡尔步进、IK 预览/执行、回初始位、急停。
- 标定：画面上点夹爪尖端像素并记录标定点，拟合后写入 `config/calibration.json`。
- 一键抓取：先识别当前摆放并按从左到右编号 1–6，选择目标后执行「复位 → 目标上方 → 下降 → 闭合 → 上升 → 放料位 → 张开」；过程显示步骤、写日志，可随时停止；未选目标点击会提示且不动作；成功后自动重识别剩余元件。
- 权限与互斥：抓取过程中真正禁用重复操作；网页与 `main.py` 不能同时占用串口/摄像头。

## 标定

在网页控制台（`:5000`）完成像素 `(u,v)` → 台面 `(x,y)` 标定：

1. 确认状态：机械臂就绪 / 运动学在线 / 摄像头在线。
2. 移动夹爪尖端到标记点上方；在画面点击夹爪尖端像素，等机械臂静止后点「记录标定点」。
3. 每个新位置必须重新点击像素再记录，否则会产生坏点导致 RMSE 异常。
4. 采 8–12 个分散点覆盖工作区；远侧两角若关节超限，用近侧两角 + 左右边界中点代替。
5. 点「拟合标定」：点数 ≥10 使用 8 参数透视单应，<10 退回 6 参数仿射。
6. 结果写入 `config/calibration.json`，`main.py` 下次启动自动加载。

当前标定：11 点透视单应，RMSE 3.95 mm，最大残差 5.89 mm。采点前可备份 `config/teach_points.json`。

## 模型与训练资产

- 运行模型：`dofbot_component_sorting/model/yolov5s_component.om`，标签 `model/component_names.txt`。
- 本地训练资产（已忽略，不随仓库分发）：`training/dataset/`、`training/dataset.zip`、`training/runs/yolov5s_exp7/`（YOLOv5 100 epochs、batch 16、imgsz 640）。
- 重新训练：`best.pt` → 导出 `yolov5s_component.onnx` → ATC 转换为 `yolov5s_component.om`。

## 常见问题

| 现象 | 处理 |
|---|---|
| `No module named 'Arm_Lib'` 或 `'ais_bench'` | 先 `conda deactivate` |
| `No module named 'dofbot_info'` | 先进入 `ros2_robot_arm` 执行 `source setenv.sh` |
| 网页一直“运动学离线” | 确认 `/dofbot/kinemarics` 在线后重启 `app.py` |
| 标定 RMSE 几十毫米 | 采点未重新点击像素；删除坏点或重采 |
| 抓空 / 推走元件 | 检查世界坐标与夹爪读回；用 `DOFBOT_TUNE=<类别>` 试参 |
| `IK 关节超出范围` | 目标超可达范围，程序会内移重试，仍超限则跳过 |
| 摄像头 / 串口占用 | `main.py` 与 `app.py` 互斥；确认只运行一个 |
| `I2C error` 偶发 | 总线瞬时错误，回初始位正常可忽略；频繁出现查排线与供电 |
| `Killed` / 权限不足 | 使用 root 或加入 `tty,dialout` 组后重登录 |

`ros2_ws/install` 丢失时按 [docs/operations.md](docs/operations.md) 第 7 节恢复：从原厂备份还原源码，使用 `reference/dofbot_moveit/src/dofbot_server.cpp`（含 `/dofbot/kinemarics` 注册）覆盖后 `colcon build`。不要在 `/home/HwHiAiUser/E2ESamples` 执行 `git clean` 或 `git reset --hard`。

## 工程约定

- 编码 UTF-8、LF 换行；Python/HTML 4 空格，JS/CSS/JSON 2 空格。
- 文件名使用英文小写 + 下划线/连字符，无中文、空格和特殊字符；新增文件按功能放入对应目录。
- 运行产物、训练资产、板端备份不入库；`web_console/static/vendor/` 为本地离线依赖。
- 兼容性：ROS2 包名 `dofbot_component_sorting` 与板端绝对路径不可随意变更。
- 文档同步：启动、部署、排错命令变更时同时更新本文件和 [docs/operations.md](docs/operations.md)。

相关文档：[docs/operations.md](docs/operations.md)（连接、同步、启动、测试、标定、排错、恢复命令速查）。

本项目基于亚博智能 DoFBOT 与昇腾 E2E-Sample 示例工程二次开发，原厂示例及第三方组件版权归各自作者所有。
