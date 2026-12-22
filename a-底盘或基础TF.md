# 底盘

```bash
ros2 launch jdbot_base_bringup start_control_esp32_c6.launch.py publish_tf:=false odom_topic:=odom_base wheel_base:=0.169 wheel_diameter:=0.065 min_angular_speed:=0.05 min_linear_speed:=0.01 use_cpp:=false  motor1_factor:=1.015 motor2_factor:=1.0
```

## TF 坐标比对

```bash
ros2 run jdbot_base_bringup tf_pose_diff --ros-args -p second_frame:=base_footprint_rgbd
```
