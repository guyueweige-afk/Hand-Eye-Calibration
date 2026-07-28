# Hand-Eye-Calibration

面向 **ROS 2 Jazzy + JAKA 机械臂 + Orbbec Gemini 335Le** 的眼在手上（eye-in-hand）手眼标定工作空间。

本仓库的目的不是把所有上游项目重新维护一份，而是把完成一次标定所需的自研功能包、配置与官方依赖统一组织在同一个 ROS 2 工作空间中，方便其他使用者克隆、构建、复现实验和继续开发。

> 重要：手眼标定结果与相机安装位置、机械臂工具坐标系、标定板尺寸和打印精度直接相关。仓库中的示例参数不能替代使用者自己的标定结果。

## 1. 功能组成

本工作空间包含：

- `charuco_pose_test`：识别 OpenCV 原生 ChArUco 标定板，发布标定板位姿与 TF；
- `jaka_tf_bridge`：读取 JAKA 控制器实际末端位姿，发布 `jaka_base -> jaka_flange`；
- `generate_official_charuco.py`：生成与检测模型一致的 ChArUco 标定板；
- `easy_handeye2`：官方 ROS 2 手眼标定工具，以 Git Submodule 管理；
- `easy_handeye2_demo`：官方示例，可选；
- `OrbbecSDK_ROS2`：Orbbec 官方 ROS 2 驱动，以 Git Submodule 管理。

`easy_handeye2` 会从 TF 中采集机器人位姿与视觉目标位姿，并计算眼在手上或眼在基座上的标定结果。

## 2. 目标 TF 关系

标定时需要两条实时 TF：

```text
jaka_base
└── jaka_flange                 由 jaka_tf_bridge 发布

arm_camera_color_optical_frame
└── handeye_marker              由 charuco_pose_test 发布
```

眼在手上标定完成后得到：

```text
jaka_flange
└── arm_camera_color_optical_frame
```

对应变换为：

```text
^jaka_flange T_arm_camera_color_optical_frame
```

## 3. 已测试环境

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3.12
- OpenCV Contrib 4.13.0.92
- JAKA 控制器 TCP 接口，默认测试地址 `192.168.1.100:10001`
- Orbbec Gemini 335Le，默认测试地址 `192.168.1.10:8090`
- eye-in-hand：相机固定在法兰/末端上，标定板固定在环境中

IP、话题名和 frame 名都应按实际设备修改。

## 4. 克隆仓库

```bash
git clone --recurse-submodules \
  https://github.com/guyueweige-afk/Hand-Eye-Calibration.git

cd Hand-Eye-Calibration
```

已经普通克隆但子模块目录为空时：

```bash
git submodule update --init --recursive
```

检查子模块：

```bash
git submodule status
```

父仓库只记录官方依赖的 URL 和固定 commit，不会把上游仓库历史复制进本仓库。

## 5. 安装 ROS 依赖

先完成 ROS 2 Jazzy 与 Orbbec 官方驱动要求的系统依赖、udev 规则和网络配置。

```bash
source /opt/ros/jazzy/setup.bash

sudo rosdep init 2>/dev/null || true
rosdep update

rosdep install \
  --from-paths src \
  --ignore-src \
  -r -y \
  --rosdistro jazzy
```

常用调试工具：

```bash
sudo apt install \
  python3-venv \
  python3-colcon-common-extensions \
  ros-jazzy-rqt-image-view \
  ros-jazzy-tf2-tools
```

## 6. 建立 ChArUco OpenCV 环境

Ubuntu/ROS 自带的 Python OpenCV 版本可能不包含本项目使用的完整新版 ChArUco API。建议使用独立虚拟环境，不覆盖系统 OpenCV。

```bash
python3 -m venv --system-site-packages ~/.venvs/handeye_charuco

source /opt/ros/jazzy/setup.bash
source ~/.venvs/handeye_charuco/bin/activate

python -m pip install --upgrade pip
python -m pip install \
  opencv-contrib-python==4.13.0.92 \
  pillow
```

需要本地 OpenCV 可视化窗口时，安装 `opencv-contrib-python`，不要安装 headless 版本。无桌面服务器可使用 `opencv-contrib-python-headless`，并把 `show_window` 设置为 `false`。

验证：

```bash
python - <<'PY'
import cv2

print("OpenCV:", cv2.__version__)
print("CharucoDetector:", hasattr(cv2.aruco, "CharucoDetector"))
print("setLegacyPattern:", hasattr(cv2.aruco.CharucoBoard, "setLegacyPattern"))
print("matchImagePoints:", hasattr(cv2.aruco.CharucoBoard, "matchImagePoints"))
PY
```

预期均为 `True`，OpenCV 版本应为 `4.13.x`。

## 7. 构建统一工作空间

在创建的 OpenCV 虚拟环境中构建，使 `charuco_pose_test` 的入口脚本使用该 Python 环境：

```bash
cd ~/Hand-Eye-Calibration

source /opt/ros/jazzy/setup.bash
source ~/.venvs/handeye_charuco/bin/activate

colcon build --symlink-install
source install/setup.bash
```

仓库可以放到任意路径。上面的 `~/Hand-Eye-Calibration` 只是示例，不应写进源码或配置文件。

检查关键可执行程序：

```bash
ros2 pkg executables charuco_pose_test
ros2 pkg executables jaka_tf_bridge
ros2 pkg executables easy_handeye2
```

## 8. 生成并打印 ChArUco 标定板

本项目检测模型固定为：

| 参数 | 数值 |
|---|---:|
| 棋盘格数量 | 11 × 8 |
| 方格边长 | 15 mm |
| Marker 边长 | 11 mm |
| 字典 | `DICT_4X4_50` |
| Legacy pattern | `false` |
| 有效棋盘区域 | 165 × 120 mm |

生成：

```bash
source ~/.venvs/handeye_charuco/bin/activate
python src/generate_official_charuco.py
```

打印要求：

- 选择“实际大小 / Actual Size”；
- 缩放比例 100%；
- 关闭“适应页面 / Fit to page”；
- 打印后实测 11 格总宽应为 165 mm，8 格总高应为 120 mm；
- 固定在平整、刚性的板材上。

生成端与检测端必须使用相同参数。不要直接替换为版式不同的旧 Calib.io 标定纸。

## 9. 使用前配置

### 9.1 ChArUco 节点

配置文件：

```text
src/charuco_pose_test/config/charuco_pose.yaml
```

默认输入：

```yaml
image_topic: /arm_camera/color/image_raw
camera_info_topic: /arm_camera/color/camera_info
marker_frame: handeye_marker
```

板参数必须与实际打印板一致：

```yaml
squares_x: 11
squares_y: 8
square_length_m: 0.015
marker_length_m: 0.011
legacy_pattern: false
```

用于正式采样时，建议观察：

```text
/charuco/corner_count
/charuco/reprojection_error_px
/charuco/max_point_error_px
```

尽量在角点数量充足、RMS 较小且画面无明显运动模糊时采样。

### 9.2 JAKA TF Bridge

确认：

- 电脑能够访问机器人控制器 IP；
- 当前用户坐标系 ID 为 `0`；
- 当前工具 ID 为 `0`，或者代码与 frame 名已按自定义 TCP 正确修改；
- 控制器返回位移单位为毫米、角度单位为度；
- 姿态按固定轴 X、Y、Z 顺序解释，矩阵为 `R = Rz @ Ry @ Rx`。

默认输出：

```text
TF: jaka_base -> jaka_flange
PoseStamped: /jaka/flange_pose
延时: /jaka/query_latency_ms
```

### 9.3 ROS 通信域

所有终端必须设置相同的 ROS 通信参数。例如同一台电脑：

```bash
export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
unset ROS_LOCALHOST_ONLY
```

跨电脑局域网通信时，将发现范围改为：

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```

## 10. 正式标定流程

以下终端都先加载：

```bash
source /opt/ros/jazzy/setup.bash
source ~/Hand-Eye-Calibration/install/setup.bash
export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
unset ROS_LOCALHOST_ONLY
```

### 终端 1：启动 Orbbec 相机

```bash
ros2 launch orbbec_camera gemini_330_series.launch.py \
  camera_name:=arm_camera \
  enumerate_net_device:=true \
  net_device_ip:=192.168.1.10 \
  net_device_port:=8090 \
  enable_color:=true \
  enable_depth:=false \
  enable_left_ir:=false \
  enable_right_ir:=false \
  enable_color_undistortion:=false
```

USB 相机或其他网络地址应按 Orbbec 官方驱动参数调整。

验证：

```bash
ros2 topic echo /arm_camera/color/camera_info --once --field header
ros2 topic hz /arm_camera/color/image_raw
```

相机图像与 CameraInfo 的 frame 应与标定命令中的 `tracking_base_frame` 一致，默认期望：

```text
arm_camera_color_optical_frame
```

### 终端 2：启动 ChArUco 检测

该终端需要激活 OpenCV 环境：

```bash
source ~/.venvs/handeye_charuco/bin/activate
source ~/Hand-Eye-Calibration/install/setup.bash

ros2 launch charuco_pose_test charuco_pose_test.launch.py
```

验证：

```bash
ros2 topic echo /charuco/corner_count
ros2 topic echo /charuco/reprojection_error_px
ros2 run tf2_ros tf2_echo \
  arm_camera_color_optical_frame \
  handeye_marker
```

也可查看标注图：

```bash
ros2 run rqt_image_view rqt_image_view
```

选择：

```text
/charuco/annotated
```

### 终端 3：启动 JAKA TF Bridge

```bash
ros2 launch jaka_tf_bridge jaka_tf.launch.py
```

验证：

```bash
ros2 run tf2_ros tf2_echo jaka_base jaka_flange
ros2 topic echo /jaka/flange_pose --once
```

### 终端 4：启动 easy_handeye2

```bash
ros2 launch easy_handeye2 calibrate.launch.py \
  calibration_type:=eye_in_hand \
  name:=gemini335le_eye_in_hand \
  robot_base_frame:=jaka_base \
  robot_effector_frame:=jaka_flange \
  tracking_base_frame:=arm_camera_color_optical_frame \
  tracking_marker_frame:=handeye_marker \
  freehand_robot_movement:=true
```

## 11. 采样建议

- 标定板保持固定；
- 机械臂每次移动后完全停止，再采集样本；
- 覆盖不同位置和明显不同的旋转姿态；
- 不要只做平移，也不要所有姿态近似共面；
- 避免标定板处于画面边缘、强反光、过曝或运动模糊状态；
- 优先采集角点数较多且重投影 RMS 较低的帧；
- 建议至少采集 15～25 组具有充分旋转差异的有效样本。

标定结果只能用于该次安装关系。相机、支架或法兰连接发生移动后必须重新标定。

## 12. 标定前 TF 自检

```bash
ros2 run tf2_tools view_frames
```

必须存在两条独立、连续的链：

```text
jaka_base -> jaka_flange
arm_camera_color_optical_frame -> handeye_marker
```

检查：

```bash
ros2 run tf2_ros tf2_echo jaka_base jaka_flange
ros2 run tf2_ros tf2_echo \
  arm_camera_color_optical_frame \
  handeye_marker
```

如果 `handeye_marker` 的父 frame 不是 `arm_camera_color_optical_frame`，应先检查图像消息的 `header.frame_id`、相机命名空间和配置话题。

## 13. 常见问题

### 子模块目录为空

```bash
git submodule update --init --recursive
```

### 找不到 `CharucoDetector`

确认使用的是虚拟环境中的 OpenCV：

```bash
source ~/.venvs/handeye_charuco/bin/activate
python -c 'import cv2; print(cv2.__version__, cv2.__file__)'
```

### 有检测但没有发布 TF

查看：

```bash
ros2 topic echo /charuco/reprojection_error_px
ros2 topic echo /charuco/corner_count
```

当前代码仅在 RMS 不超过 `max_publish_rms_px` 时发布位姿与 TF。

### 可视化窗口无法打开

- 桌面环境：安装非 headless 的 `opencv-contrib-python`；
- SSH/服务器环境：把 `show_window` 改为 `false`，使用 `/charuco/annotated`；
- 不要同时安装多个提供 `cv2` 的 PyPI OpenCV 包。

### JAKA TF 不发布

检查控制器连接、用户坐标系 ID、工具 ID，以及 Bridge 日志。Bridge 会在坐标系设置不符合预期时停止发布，避免混用不同参考系。

## 14. 仓库维护说明

官方依赖通过 Submodule 管理：

```bash
git submodule status
```

更新某个子模块时，应在子模块中切换到经过验证的 commit，再由父仓库提交新的 gitlink。不要把 `build/`、`install/`、`log/`、`__pycache__/` 和 `*.pyc` 提交到仓库。

建议根目录 `.gitignore` 至少包含：

```gitignore
/build/
/install/
/log/
__pycache__/
*.py[cod]
.vscode/
.idea/
```

## 15. 上游项目

- easy_handeye2: https://github.com/marcoesposito1988/easy_handeye2
- easy_handeye2_demo: https://github.com/marcoesposito1988/easy_handeye2_demo
- OrbbecSDK_ROS2: https://github.com/orbbec/OrbbecSDK_ROS2

上游项目保留各自许可证。本仓库中的自研代码以对应包内许可证为准。