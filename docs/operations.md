# 常用命令与排错

板端：Atlas 200I DK A2（`davinci-mini`），IP `192.168.0.2`；PC 通过 Type-C 直连（`192.168.0.101`）。
默认密码：root / HwHiAiUser 均为 `Mind@123`（输入不显示）。

## 1. 连接与环境

| 操作 | 命令 |
|---|---|
| SSH 登录 | `ssh root@192.168.0.2`（或 `HwHiAiUser`） |
| 切用户 | `su - HwHiAiUser` / 回到 root 用 `exit` |
| 退出 conda | `conda deactivate`（HwHiAiUser 新终端默认进入 `(base)`） |

硬件互斥：`main.py`、网页控制台、`legacy/camera_calibration.ipynb` 不能同时占用串口/摄像头；`dofbot_server` 可常驻。

## 2. 文件同步（Windows Git Bash）

板端先清临时目录（root）：

```bash
rm -rf /tmp/sorting_new /tmp/web_console_new
```

上传（Windows）：

```bash
scp -r "e:/dofbot_component_sorting/dofbot_component_sorting" root@192.168.0.2:/tmp/sorting_new
scp -r "e:/dofbot_component_sorting/web_console"            root@192.168.0.2:/tmp/web_console_new
```

覆盖到正式位置（板端 SSH 中执行，不要在 Windows Git Bash 执行）：

```bash
mkdir -p /home/HwHiAiUser/web_console
cp -a /tmp/sorting_new/.     /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/
cp -a /tmp/web_console_new/. /home/HwHiAiUser/web_console/
```

首次从旧路径迁移：`mv /home/HwHiAiUser/my_web_app /home/HwHiAiUser/web_console`。

注意：`dofbot_component_sorting/config/` 会随同步覆盖板端文件。若在板端重新标定过，先备份 `calibration.json`、`teach_points.json`，同步后按需恢复。

下载（Windows，落在仓库根目录）：

```bash
cd /e/dofbot_component_sorting
scp root@192.168.0.2:/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/dofbot_component_sorting/output/round_01_analyze.jpg ./
scp "root@192.168.0.2:/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/dofbot_component_sorting/output/round_0*_analyze.jpg" ./
scp root@192.168.0.2:/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/config/calibration.json ./
scp root@192.168.0.2:/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/config/teach_points.json ./
```

## 3. 启动（板端 root，各自一个终端）

终端 A：运动学服务（常驻）

```bash
conda deactivate
cd /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm
source /usr/local/Ascend/ascend-toolkit/set_env.sh && source setenv.sh
ros2 run dofbot_moveit dofbot_server
# 成功：/dofbot/kinemarics 已注册
```

终端 B：网页控制台（`:5000`）

```bash
conda deactivate
cd /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm
source /usr/local/Ascend/ascend-toolkit/set_env.sh && source setenv.sh
cd /home/HwHiAiUser/web_console
python3 app.py
# 浏览器：http://192.168.0.2:5000
```

终端 C：自动分拣（`:5001/video_feed`，与 B 互斥）

```bash
conda deactivate
cd /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm
source /usr/local/Ascend/ascend-toolkit/set_env.sh && source setenv.sh
cd dofbot_component_sorting/dofbot_component_sorting
python3 main.py
```

临场调参（不改文件）：

```bash
DOFBOT_GRASP_DROP_MM=0 python3 main.py       # 全局抓高补偿（mm）
DOFBOT_GRASP_TRIM_MM=10 python3 main.py      # 抓取点内移，默认 8
DOFBOT_RETRY_INWARD_MM=8 python3 main.py     # 重试再内移，默认 4
DOFBOT_SWITCH_PREOPEN=105 python3 main.py    # 开关预张角，默认 110
DOFBOT_SWITCH_DROP_MM=-9 python3 main.py     # 开关抓高补偿
DOFBOT_TUNE=relay DOFBOT_TUNE_PREOPEN=105 DOFBOT_TUNE_DROP=-4 DOFBOT_TUNE_CLOSE=152 python3 main.py
```

停止：`Ctrl+C`；卡死时 `pkill -f main.py` 或 `pkill -f app.py`。

## 4. 诊断与自测

在 `.../dofbot_component_sorting/dofbot_component_sorting` 目录执行：

```bash
python3 ../tests/utils_selftest.py   # 工具类自测
python3 ../tests/test_camera_fix.py  # 摄像头测试
python3 ../tests/test_arm.py         # 机械臂回初始位
python3 ../tests/test_inference.py   # NPU 识别测试，输出到 output/
python3 ../tests/test_coordinate.py  # 坐标测试
```

## 5. 标定

1. 启动网页控制台，确认顶部：机械臂就绪 / 运动学在线 / 摄像头在线。
2. 回初始位；移动夹爪尖端到标记点上方；在画面点击尖端像素，等状态空闲后点「记录标定点」。
3. 每换一个位置必须重点像素再记录；采 8–12 个分散点覆盖工作区。
4. 点「拟合标定」：≥10 点用透视单应，<10 点退回仿射；结果写入 `config/calibration.json`。
5. 悬停高度：>0 悬停（默认 10 mm），0 触碰台面，<0 下压。
6. 采点前备份 `teach_points.json` 到 `/tmp/calib_backup/`（`/tmp` 重启会清空）。

六类默认参数（`GRIPPER_CONFIG`）：

| 类别 | 预张角 | 抓高补偿 | 闭合角 |
|---|---|---|---|
| `battery` | 30° | +2 mm | 130° |
| `switch1` | 110° | -15 mm | 155° |
| `switch2` | 110° | -6 mm | 155° |
| `capacitor` | 98° | -12 mm | 155° |
| `cement_resistor` | 30° | +2 mm | 143° |
| `relay` | 30° | +2 mm | 152° |

## 6. 状态检查与排错

```bash
ROS_DIR=/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm
ros2 service list | grep kinemarics
ls /dev/ttyAMA0 /dev/video0
lsusb
ip -4 addr | grep inet
ps aux | grep -E "main.py|app.py|dofbot_server" | grep -v grep
ss -lntp | grep -E "5000|5001|8888|22"
cat $ROS_DIR/dofbot_component_sorting/config/xyt_config.txt
cat $ROS_DIR/dofbot_component_sorting/config/calibration.json
```

| 现象 | 处理 |
|---|---|
| `No module named 'Arm_Lib'` / `'ais_bench'` | 先 `conda deactivate` |
| `No module named 'dofbot_info'` | 进入 `ros2_robot_arm` 后 `source setenv.sh` |
| `PermissionError [Errno 13]` 串口 | 用 root，或 `usermod -aG tty,dialout HwHiAiUser` 后重登录 |
| 浏览器打不开 `:5000` / `:5001` | 对应程序未启动，或误用 `192.168.137.2` |
| 一直“等待运动学服务” | 终端 A 的 `dofbot_server` 未启动 |
| 标定拟合后 RMSE 不更新 | 板端代码为旧版，重新同步 `web_console` 并重启 `app.py` |
| 检测坐标异常 / 抓空 | 检查画面与坐标（y 约 0.25–0.31）；用 `DOFBOT_TUNE` 调参 |
| `Kinematics` 关节超限 | 超出可达范围，程序会内移重试，仍超限则跳过 |
| `./ros2_ws/install/setup.bash: No such file` | `install` 丢失，按第 7 节恢复重编 |

## 7. 恢复工程 / 重建运动学服务

不要在 `/home/HwHiAiUser/E2ESamples` 执行 `git clean` / `git reset --hard`；备份中 `src/E2E-Sample/ros2_robot_arm` 未纳入 Git 时会被清掉。

```bash
# 1. 恢复源码骨架（原厂备份不含 install）
cp -a /home/HwHiAiUser/ascend-devkit-master/src/E2E-Sample/ros2_robot_arm \
      /home/HwHiAiUser/E2ESamples/src/E2E-Sample/
# 2. 放入分拣工程（/tmp/sorting_new 或重新 scp）
mkdir -p /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting
cp -a /tmp/sorting_new/. /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/
# 3. 用修正版覆盖旧版 dofbot_server.cpp（必须：注册 /dofbot/kinemarics）
#    Windows 先上传：scp "e:/dofbot_component_sorting/reference/dofbot_moveit/src/dofbot_server.cpp" root@192.168.0.2:/tmp/dofbot_server_fixed.cpp
cp /tmp/dofbot_server_fixed.cpp \
   /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/ros2_ws/src/dofbot_moveit/src/dofbot_server.cpp
# 4. 离线编译
cd /home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select dofbot_info dofbot_moveit
# 5. 验证
cd .. && source setenv.sh
python3 -c "import rclpy, dofbot_info; print('OK')"
ros2 pkg executables dofbot_moveit
ros2 service list | grep kinemarics
```

## 8. 提交与推送（Windows Git Bash，仓库根目录）

```bash
git status
git add -A
git commit -m "docs: ..."
git push
```
