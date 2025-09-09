# aruco_basler (ROS 2 Humble)


This package detects ArUco markers in images from a Basler a‑series (ace) camera, estimates 6‑DoF pose using the camera intrinsics, and publishes TF frames, visualization markers, and an annotated image for RViz.


## Prereqs
- ROS 2 Humble on Ubuntu 22.04
- Basler camera driver publishing these topics:
- `/camera/image_raw` (`sensor_msgs/Image`)
- `/camera/camera_info` (`sensor_msgs/CameraInfo`)
- OpenCV with `aruco` module (contrib). If missing: `sudo apt install libopencv-contrib-dev`
- ROS interfaces: `sudo apt install ros-humble-vision-opencv`


## Build
```bash
cd ~/ros2_ws/src
git clone <this_repo_or_copy_folder> aruco_basler
cd .. && colcon build --packages-select aruco_basler
source install/setup.bash
```


## Run
```bash
# 1) Start your Basler camera driver (ensure /camera/image_raw and /camera/camera_info are active)
# 2) Launch detector
ros2 launch aruco_basler detect_aruco.launch.py \
camera_topic:=/camera/image_raw \
camera_info_topic:=/camera/camera_info \
marker_length_m:=0.080 # 80mm if you printed 8cm markers


# 3) RViz
rviz2 -d $(ros2 pkg prefix aruco_basler)/share/aruco_basler/rviz/aruco_viz.rviz
```


## Topics
- `~/poses` (`geometry_msgs/PoseArray`) – all detected marker poses in the camera frame
- `~/pose_first` (`geometry_msgs/PoseStamped`) – first detected marker pose (convenience)
- `~/markers` (`visualization_msgs/MarkerArray`) – green squares at each marker pose
- `~/debug_image` (`sensor_msgs/Image`) – BGR image with corners and axes drawn
- TF frames: `aruco_marker_<id>` parented to the camera optical frame


## Parameters
- `marker_length_m` (double): physical side length in meters (must match your printed marker)
- `dictionary_id` (int): OpenCV dictionary enum (e.g., `0` → `DICT_4X4_50`)
- `camera_topic`, `camera_info_topic` (string)
- `camera_frame` (string): defaults to `basler_optical_frame` if CameraInfo header is empty
- `publish_tf`, `publish_markers`, `publish_debug_image` (bool)


## Printing markers
Use any ArUco generator (OpenCV, online tools, or your own Fusion 360 plug‑in). Ensure printed size matches `marker_length_m`.


## Notes for Basler a‑series
- Set exposure/gain to avoid motion blur.
- Ensure the CameraInfo comes from proper calibration (`camera_calibration` or Basler SDK). Intrinsics must be correct for accurate pose.


## License
Apache‑2.0