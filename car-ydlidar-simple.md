# 简易小车快速启动命令

系统版本：Bianbu 4.0.8
ROS2 版本：Humble

PC Linux 版本：Ubuntu22.04，ROS2 Humble

环境配置：K3参考 installation.md、PC 安装 ROS2 Humble 并编译 visualization 包

## 建图

**启动底盘**

```bash
ros2 launch jdbot_base_bringup start_control_esp32_c6.launch.py publish_tf:=false odom_topic:=odom_base wheel_base:=0.169 wheel_diameter:=0.065 min_angular_speed:=0.05 min_linear_speed:=0.01 use_cpp:=false  motor1_factor:=1.015 motor2_factor:=1.0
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
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select jdbot_ofl jdbot_straight_planner jdbot_navigation
source install/setup.bash
```

### 启动底盘

```bash
ros2 launch jdbot_base_bringup start_control_esp32_c6.launch.py publish_tf:=false odom_topic:=odom_base wheel_base:=0.169 wheel_diameter:=0.065 min_angular_speed:=0.05 min_linear_speed:=0.01 use_cpp:=false  motor1_factor:=1.015 motor2_factor:=1.0
```

motor1_factor 和 motor2_factor 调节下发轮速指令的缩放因子

### 启动雷达

```bash
ros2 launch jdbot_base_bringup start_ydlidar.launch.py
```

### 启动里程计

默认使用 Cartographer 原生轮式预测和激光扫描匹配。底盘提供 `/odom_base`，此节点发布 `/odom` 和 `odom → base_footprint`。如需对比纯激光，在下方命令末尾加 `use_odometry:=false`。详见[里程计说明](cartographer_lidar_odometry/README.md)。

```bash
ros2 launch cartographer_lidar_odometry lidar_odometry.launch.py
```

### 启动导航

```bash
ros2 launch jdbot_navigation lidar_nav2.launch.py
```

独立启动默认使用 OFL 全图定位和持续跟踪（`localization:=ofl`）。如需使用 AMCL，先退出上一条导航命令，再保持小车静止并执行以下命令。三种定位方式每次只能运行一个，以免重复发布 `map → odom`。

```bash
ros2 launch jdbot_navigation lidar_nav2.launch.py localization:=amcl use_composition:=True
```

如需使用 OFL 完成全图初始化，再交由 PRISM-Loc 持续跟踪，请先退出已有导航。启动后保持静止，OFL 连续三帧确认后自动交接。重新定位由 `/ofl/global_localization` 触发。

```bash
ros2 launch jdbot_navigation lidar_nav2.launch.py localization:=ofl_prism use_composition:=True
```

OFL 和 AMCL 都支持 `use_composition:=True`（默认，加载到 `nav2_container`）和 `use_composition:=False`（独立进程）。参数文件由 `params:=/绝对路径/文件.yaml` 指定。OFL 从 `ofl.ros__parameters` 读取[匹配和里程计推算参数](web/README.md#自动定位的实现与限制)，默认使用 [MPPI + Theta* 配置](jdbot_navigation/config/jdbot_diff_mppi_theta.yaml)。定位由 Nav2 生命周期管理器自动激活。

使用默认的 OFL 模式时，可在同一 ROS 域内检查组件及 OFL 生命周期状态。

```bash
ros2 component list
ros2 lifecycle get /ofl
ros2 param get /ofl correction_gain
```

使用 [Web 导航控制台](web/README.md#导航控制台) 时，选择「定位方式」并设置「Nav2 组件模式」即可，无需重复启动底盘、雷达、里程计或导航。

默认使用 [fastdds-nav2.xml](jdbot_navigation/config/fastdds-nav2.xml)，保留局域网通信，申请 4 MiB 的接收缓冲区，将 Nav2 容器 `load_node` 的响应匹配等待上限设为 1 秒。若终端已设置 `FASTRTPS_DEFAULT_PROFILES_FILE`，优先使用指定文件。要恢复默认配置，可先执行 `unset FASTRTPS_DEFAULT_PROFILES_FILE`。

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
python3 scripts/view_remote_rgbd.py --host 10.0.91.84
```
