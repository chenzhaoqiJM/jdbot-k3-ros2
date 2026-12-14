# 简易小车快速启动命令

系统版本：Bianbu 4.0.8
ROS2 版本：Humble

PC Linux 版本：Ubuntu22.04，ROS2 Humble

环境配置：K3参考 installation.md、PC 安装 ROS2 Humble 并编译 visualization 包

## 建图

**启动底盘**

```bash
ros2 launch jdbot_base_bringup start_control_esp32_c6.launch.py publish_tf:=false odom_topic:=odom_base wheel_base:=0.169 wheel_diameter:=0.065 min_angular_speed:=0.05 min_linear_speed:=0.01 use_cpp:=false  motor1_factor:=1.0 motor2_factor:=1.0
```

**启动雷达**

```bash
ros2 launch jdbot_base_bringup start_ydlidar.launch.py
```

**启动建图**

```bash
ros2 launch jdbot_slam cartographer.launch.py
```

**键盘控制**

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**PC 可视化**

同一局域网

```bash
ros2 launch visualization display_slam.launch.py
```

**保存**

```bash
ros2 run nav2_map_server map_saver_cli -f my_map
```

## 视觉建图

**启动里程计**

```bash
ros2 launch cartographer_lidar_odometry lidar_odometry.launch.py
```

**启动建图**

```bash
ros2 launch jdbot_slam rtabmap_rgbd.launch.py
```

其他和建图一致

## 导航

### 复制地图文件

```bash
cp my_map.* ~/jdbot_ws/jdbot-k3-ros2/jdbot_navigation/map/
cd ~/jdbot_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select jdbot_navigation
```

### 启动底盘

```bash
ros2 launch jdbot_base_bringup start_control_esp32_c6.launch.py publish_tf:=false odom_topic:=odom_base wheel_base:=0.169 wheel_diameter:=0.065 min_angular_speed:=0.05 min_linear_speed:=0.01 use_cpp:=false  motor1_factor:=1.0 motor2_factor:=1.0
```

motor1_factor 和 motor2_factor 调节下发轮速指令的缩放因子

### 启动雷达

```bash
ros2 launch jdbot_base_bringup start_ydlidar.launch.py
```

### 启动里程计

```bash
ros2 launch cartographer_lidar_odometry lidar_odometry.launch.py
```

### 启动导航

```bash
ros2 launch jdbot_navigation lidar_nav2.launch.py
```

### PC 可视化

同一局域网

```bash
ros2 launch visualization display_navigation.launch.py
```

## 跟随

### 启动底盘

```bash
ros2 launch jdbot_base_bringup start_control_diffcar_esp32_c6.launch.py publish_tf:=false odom_topic:=odom_base wheel_base:=0.169 wheel_diameter:=0.065 min_angular_speed:=0.05 min_linear_speed:=0.01 use_cpp:=true
```

### 启动相机

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:="/dev/video20"
```

### 启动跟随

```bash
ros2 launch jobot_mono_follow agv_person_follow.launch.py
```

```bash
ros2 service call /toggle_follow std_srvs/srv/SetBool "{data: true}"
```


## 可视化彩图和深度图

远程机器

```bash
python3 scripts/view_remote_rgbd.py --publish
```

本机

```bash
python3 scripts/view_remote_rgbd.py --host 10.0.91.110 --port 5562
```