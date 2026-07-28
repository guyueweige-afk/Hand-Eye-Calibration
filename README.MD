git submodule add \
  https://github.com/marcoesposito1988/easy_handeye2.git \
  src/easy_handeye2

git submodule add \
  https://github.com/orbbecdeveloper/OrbbecSDK_ROS2.git \
  src/OrbbecSDK_ROS2


charuco_pose_test：标定板识别和坐标求解

easy_handeye2：可视化手眼标定

easy_handeye2_demo：基于 panda 机械臂的仿真示例

jaka_tf_bridge：通过 ip 获取末端位姿，发布 jaka_base->jaka_flange 到 TF

OrbbecSDK_ROS2：深度相机功能包


启动机械臂上相机：

```bash
source /opt/ros/jazzy/setup.bash
source ~/handeyeall_ws/install/setup.bash

export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
unset ROS_LOCALHOST_ONLY

ros2 launch orbbec_camera \
  gemini_330_series.launch.py \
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

启动 ChArUco 节点：

```bash
source /opt/ros/jazzy/setup.bash
source ~/opencv_charuco_env/bin/activate
source ~/handeyeall_ws/install/setup.bash

export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
unset ROS_LOCALHOST_ONLY

ros2 launch \
  charuco_pose_test \
  charuco_pose_test.launch.py
```

启动机械臂 TF 节点：

```bash
source /opt/ros/jazzy/setup.bash
source ~/handeyeall_ws/install/setup.bash

export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
unset ROS_LOCALHOST_ONLY

ros2 launch \
  jaka_tf_bridge \
  jaka_tf.launch.py
```

启动手眼标定：

```bash
source /opt/ros/jazzy/setup.bash
source ~/handeyeall_ws/install/setup.bash

export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
unset ROS_LOCALHOST_ONLY

ros2 launch easy_handeye2 calibrate.launch.py \
  calibration_type:=eye_in_hand \
  name:=gemini335le_eye_in_hand \
  robot_base_frame:=jaka_base \
  robot_effector_frame:=jaka_flange \
  tracking_base_frame:=arm_camera_color_optical_frame \
  tracking_marker_frame:=handeye_marker \
  freehand_robot_movement:=true
```

若需适配其他深度相机与机械臂，需保证最后启动 easy_handeye2 时，robot_base_frame、robot_effector_frame、tracking_base_frame 和 tracking_marker_frame 设置正确

