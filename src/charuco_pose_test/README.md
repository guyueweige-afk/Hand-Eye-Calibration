# charuco_pose_test

This package detects the exact Calib.io ChArUco board shown by the user and
publishes its pose relative to the Gemini color optical frame.

Board parameters:

- squares: 11 columns x 8 rows
- square length: 15 mm
- marker length: 11 mm
- dictionary: OpenCV DICT_4X4_50
- marker IDs: 0 through 43
- legacy pattern: true

Build:

```bash
cd ~/ros2/src
unzip ~/Downloads/charuco_pose_test.zip

cd ~/ros2
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select charuco_pose_test --symlink-install
source install/setup.bash
```

Run:

```bash
ros2 launch charuco_pose_test charuco_pose_test.launch.py
```

Outputs:

```text
/charuco/annotated
/charuco/pose
/charuco/reprojection_error_px
/charuco/corner_count
TF: <Image.header.frame_id> -> handeye_marker
```

Verify:

```bash
ros2 topic echo /charuco/pose
ros2 topic echo /charuco/reprojection_error_px
ros2 topic echo /charuco/corner_count
ros2 run tf2_ros tf2_echo <color_optical_frame> handeye_marker
```

Reference frame:

- Leave `reference_frame` empty for the first standalone test. TF is then
  `<color_optical_frame> -> handeye_marker`.
- Later set `reference_frame` to the Gemini camera root frame, such as
  `arm_camera_link`. The node will use the camera driver's internal TF and
  publish `arm_camera_link -> handeye_marker`.
