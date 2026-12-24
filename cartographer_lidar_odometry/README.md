# Cartographer 2D 激光里程计

该功能包仅运行 Cartographer 的 2D 局部轨迹构建器。默认通过原生
`AddOdometryData` 接口输入轮式位姿，利用位姿增量预测平移和旋转，
再由激光扫描匹配修正预测。它不会创建 `MapBuilder`、`PoseGraph`，也不包含回环检测、全局
优化、地图服务或占据栅格地图发布功能。

## 输入

- `/scan`（`sensor_msgs/msg/LaserScan`）
- `/odom_base`（`nav_msgs/msg/Odometry`，可选），需与激光使用同一时钟。
  默认父坐标系为 `odom`，子坐标系为 `base_footprint`。底盘需关闭 TF 发布。
- 从 `base_footprint` 到激光雷达坐标系的静态 TF；随附测试 bag 使用的激光
  坐标系为 `laser_link`

## 输出

- `/odom`（`nav_msgs/msg/Odometry`），发布频率与激光匹配频率一致
- 当 `publish_tf:=true` 时发布 `odom -> base_footprint` TF

## 编译和运行

```bash
cd ~/jdbot_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select cartographer_lidar_odometry
source install/setup.bash
ros2 launch cartographer_lidar_odometry lidar_odometry.launch.py
```

### 轮式预测

启动参数 `use_odometry` 默认值为 `true`，`wheel_odom_topic` 默认为 `/odom_base`。
对比纯激光时，先退出已有里程计，再启动以下命令。

```bash
ros2 launch cartographer_lidar_odometry lidar_odometry.launch.py use_odometry:=false
```

每帧仅使用截至扫描末时刻的轮式数据。没有轮式数据时仍可输出激光里程计。
轮式时间戳与扫描时间的间隔超过 `wheel_odom_timeout`（默认 0.2 秒）时，
节点在最近一次匹配位姿上重建运动预测器，保留局部子图。重新收到两条有效轮式数据后恢复预测。
此检测无法识别底盘持续用新时间戳发布旧串口反馈的情况。Web 的底盘和雷达异常停车保护独立生效。

在已加载工作区环境的仓库根目录运行 `python3 cartographer_lidar_odometry/test/wheel_prediction.py`，
可在独立 ROS 域中模拟平行墙走廊、激光中断、轮式超时和恢复，不启动底盘。

## 使用 bag 验证

测试 bag 中已经包含原 Cartographer 发布的里程计 TF，因此回放时应关闭新节点
的 TF 发布，并将里程计输出重映射到 `/scan_odom`，避免与原数据冲突：

```bash
ros2 launch cartographer_lidar_odometry lidar_odometry.launch.py \
  use_sim_time:=false use_odometry:=false publish_tf:=false odom_topic:=/scan_odom
ros2 bag play ~/carto_odom_test_data
ros2 topic hz /scan_odom
```

## 源码和兼容性说明

功能包中内置的局部 SLAM 源码来自 Cartographer 2.0.9004 的
`bianbu-26.04` 分支，与机器人上安装的 ROS Humble 软件包版本一致。

局部轨迹构建器、2D 子图与栅格、扫描匹配器以及 Ceres 代价函数会在本功能包
中一起编译，以避免在 Bianbu GCC 15 工具链上跨越 Cartographer 不稳定的内部
C++ ABI。位姿图、回环检测、全局优化和建图服务均未包含在本功能包中。

如果机器人上安装的 Cartographer ABI 版本发生变化，需要从相同版本的源码中
同步更新 `vendor/cartographer_2.0.9004` 下的内置文件，并保留轮式超时所用的
`LocalTrajectoryBuilder2D::ResetOdometryPrediction` 扩展。
