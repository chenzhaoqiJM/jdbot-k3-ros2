# K3 使用的 PRISM-Loc

上游 [kjungmo/prism_loc](https://github.com/kjungmo/prism_loc/tree/b68d45a49757fb72d31b9135637ef51c521eac50)，版本 b68d45a49757fb72d31b9135637ef51c521eac50。作者 Jungmo Kang，采用 [Apache-2.0](LICENSE) 许可。这里保留 prism_loc_core、prism_loc 两个包及上游参数说明和引用信息，K3 使用 laser2d。

K3 对 ROS 节点的适配如下，估计器核心保留上游实现。

- CMake 启用 C 语言，满足 K3 的 PCL、VTK 对 MPI C 目标的依赖。
- localization_node.hpp 和 localization_node.cpp 增加 ~/search_state 字符串话题，供 Web 在首个位姿发布前显示验证进度。
- localization_node.cpp 收到全图重定位请求时暂停旧滤波器的位姿和 TF 输出，手动初值会取消待处理的全图搜索。

- 混合模式通过 ofl_initialization 开关接收 /ofl/initialpose，关闭原生全图搜索和重定位服务。OFL 再次搜索时暂停输出。初始化采用消息协方差，位置方差下限 0.01 m²，偏航方差下限 0.005 rad²。单独启用 PRISM-Loc 时沿用原来的下限。

运行参数见 [prism_loc.yaml](../../jdbot_navigation/config/prism_loc.yaml)，启动方法见 [导航控制台](../../web/README.md#导航控制台)。使用 K3 的地图服务，不要再运行上游示例启动文件。
