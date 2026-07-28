# charuco_pose_test

`charuco_pose_test` 是一个 ROS 2 ChArUco 标定板位姿检测包，用于从彩色相机图像中检测 OpenCV ChArUco 标定板，并发布标定板相对于相机光学坐标系的位姿与 TF。

本包主要用于 `easy_handeye2` 的眼在手上（eye-in-hand）手眼标定流程，为标定程序提供：

```text
arm_camera_color_optical_frame -> handeye_marker
```

本包不负责启动相机，也不负责读取机械臂位姿。相机驱动、机械臂 TF 和手眼标定程序由项目中的其他功能包分别提供。

---

## 1. 功能

节点启动后会：

1. 订阅彩色图像与对应的 `CameraInfo`；
2. 使用 OpenCV `CharucoDetector` 检测 ChArUco 角点；
3. 通过 `CharucoBoard.matchImagePoints()` 建立二维—三维对应；
4. 使用 `solvePnP()` 计算标定板相对于相机的位姿；
5. 计算重投影误差；
6. 发布标定板位姿、检测结果图像和动态 TF；
7. 在启用可视化时显示 OpenCV 检测窗口。

位姿计算流程为：

```text
CharucoDetector.detectBoard()
        -> CharucoBoard.matchImagePoints()
        -> solvePnP()
        -> solvePnPRefineLM()
```

---

## 2. 标定板参数

本包默认使用以下 OpenCV 原生 ChArUco 标定板：

| 参数 | 数值 |
|---|---:|
| 棋盘格数量 | 11 × 8 |
| 方格边长 | 15 mm |
| Marker 边长 | 11 mm |
| ArUco 字典 | `DICT_4X4_50` |
| Legacy Pattern | `false` |
| 有效棋盘区域 | 165 × 120 mm |

标定板必须使用与检测端一致的新版 OpenCV 模型生成。不要直接使用排列规则不同的旧版 Calib.io Legacy 标定板。

项目根目录提供标定板生成脚本：

```bash
python generate_official_charuco.py
```

打印时必须使用：

```text
Actual Size / 实际大小
Scale / 缩放比例：100%
关闭 Fit to page / 适应页面
```

打印后应实际测量：

```text
11 格总宽：165 mm
8 格总高：120 mm
单格边长：15 mm
Marker 边长：11 mm
```

---

## 3. 环境要求

推荐环境：

```text
Ubuntu 24.04
ROS 2 Jazzy
Python 3.12
OpenCV Contrib 4.13.0.92
```

系统 OpenCV 可以保留，不需要卸载。建议为 ChArUco 节点单独创建 Python 虚拟环境：

```bash
python3 -m venv --system-site-packages ~/.venvs/handeye_charuco

source /opt/ros/jazzy/setup.bash
source ~/.venvs/handeye_charuco/bin/activate

python -m pip install --upgrade pip
python -m pip install opencv-contrib-python==4.13.0.92
```

不要在同一个虚拟环境中同时安装：

```text
opencv-python
opencv-contrib-python
opencv-python-headless
opencv-contrib-python-headless
```

需要 OpenCV 本地窗口时，必须使用非 headless 版本：

```text
opencv-contrib-python==4.13.0.92
```

无桌面环境可以安装 headless 版本，但必须将配置改为：

```yaml
show_window: false
```

验证 OpenCV：

```bash
python - <<'PY'
import cv2

print("OpenCV:", cv2.__version__)
print("cv2 path:", cv2.__file__)
print("Has aruco:", hasattr(cv2, "aruco"))
print("Has CharucoDetector:", hasattr(cv2.aruco, "CharucoDetector"))
print("Has CharucoBoard:", hasattr(cv2.aruco, "CharucoBoard"))
PY
```

---

## 4. 在完整项目中构建

本包位于 `Hand-Eye-Calibration` 统一 ROS 2 工作空间中，不依赖固定的工作空间名称或绝对路径。

克隆完整项目时需要同时初始化子模块：

```bash
git clone --recurse-submodules \
  https://github.com/guyueweige-afk/Hand-Eye-Calibration.git

cd Hand-Eye-Calibration
```

已经普通克隆的仓库可以执行：

```bash
git submodule update --init --recursive
```

安装 ROS 依赖：

```bash
source /opt/ros/jazzy/setup.bash

rosdep install \
  --from-paths src \
  --ignore-src \
  -r \
  -y \
  --rosdistro jazzy
```

激活 ChArUco 虚拟环境并构建：

```bash
source /opt/ros/jazzy/setup.bash
source ~/.venvs/handeye_charuco/bin/activate

colcon build --symlink-install
source install/setup.bash
```

也可以只构建本包：

```bash
colcon build \
  --packages-select charuco_pose_test \
  --symlink-install

source install/setup.bash
```

---

## 5. 启动前提

启动本节点前，应确保彩色相机已经发布：

```text
/arm_camera/color/image_raw
/arm_camera/color/camera_info
```

检查：

```bash
ros2 topic hz /arm_camera/color/image_raw
ros2 topic echo /arm_camera/color/camera_info --once --field header
```

默认情况下，`CameraInfo.header.frame_id` 应为：

```text
arm_camera_color_optical_frame
```

节点会沿用输入图像的 `header.frame_id` 作为标定板 Pose 和 TF 的父坐标系。

---

## 6. 启动节点

每个终端都需要加载相同的 ROS 环境：

```bash
source /opt/ros/jazzy/setup.bash
source ~/.venvs/handeye_charuco/bin/activate
source <workspace>/install/setup.bash

export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
unset ROS_LOCALHOST_ONLY
```

其中 `<workspace>` 是使用者实际克隆并构建项目的目录。

启动：

```bash
ros2 launch charuco_pose_test charuco_pose_test.launch.py
```

正常日志应包含：

```text
Official CharucoDetector node started
OpenCV=4.13...
legacy=False
```

---

## 7. 配置文件

默认配置文件：

```text
config/charuco_pose.yaml
```

主要参数：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `image_topic` | `/arm_camera/color/image_raw` | 彩色图像话题 |
| `camera_info_topic` | `/arm_camera/color/camera_info` | 彩色相机内参话题 |
| `marker_frame` | `handeye_marker` | 标定板 TF 子坐标系 |
| `publish_tf` | `true` | 是否发布相机到标定板的 TF |
| `show_window` | `true` | 是否显示 OpenCV 可视化窗口 |
| `squares_x` | `11` | 水平方向棋盘格数量 |
| `squares_y` | `8` | 垂直方向棋盘格数量 |
| `square_length_m` | `0.015` | 方格边长，单位米 |
| `marker_length_m` | `0.011` | Marker 边长，单位米 |
| `legacy_pattern` | `false` | 是否使用旧版 ChArUco 排列规则 |
| `min_charuco_corners` | `8` | 求位姿所需最少 ChArUco 角点数 |
| `refine_pose_lm` | `true` | 是否使用 LM 进一步优化位姿 |
| `axis_length_m` | `0.05` | 可视化坐标轴长度 |
| `max_publish_rms_px` | `2.0` | 允许发布 Pose/TF 的最大 RMS 重投影误差 |

不同相机或命名空间下，只需修改：

```yaml
image_topic: /your_camera/color/image_raw
camera_info_topic: /your_camera/color/camera_info
```

不要在代码中硬编码其他工作空间路径。

---

## 8. 发布内容

### 输入话题

```text
/arm_camera/color/image_raw
/arm_camera/color/camera_info
```

### 输出话题

```text
/charuco/annotated
/charuco/pose
/charuco/reprojection_error_px
/charuco/max_point_error_px
/charuco/corner_count
/charuco/marker_count
```

### TF

```text
<Image.header.frame_id> -> handeye_marker
```

在默认 Orbbec 配置下通常为：

```text
arm_camera_color_optical_frame -> handeye_marker
```

`solvePnP()` 计算的是标定板坐标系中的三维点到相机坐标系的变换，因此发布方向是：

```text
父坐标系：相机光学坐标系
子坐标系：handeye_marker
```

Pose 和 TF 使用输入图像时间戳，不使用节点处理完成时刻。

---

## 9. 验证

检查节点：

```bash
ros2 node list | grep charuco
```

检查角点数量：

```bash
ros2 topic echo /charuco/corner_count
```

检查重投影误差：

```bash
ros2 topic echo /charuco/reprojection_error_px
```

检查标定板位姿：

```bash
ros2 topic echo /charuco/pose --once
```

检查 TF：

```bash
ros2 run tf2_ros tf2_echo \
  arm_camera_color_optical_frame \
  handeye_marker
```

查看标注图像：

```bash
ros2 run rqt_image_view rqt_image_view
```

然后选择：

```text
/charuco/annotated
```

---


