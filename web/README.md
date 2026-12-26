# JDBot K3 网页遥控、建图与导航

`jdbot_web` 是 ROS 2 Humble 的 C++17 节点。它在小车上托管 HTTP 页面、管理 ROS 进程、发布速度并将栅格地图编码为 PNG。浏览器用原生 JavaScript 和 Canvas 处理按键、缩放和图层绘制，无需在电脑上安装 ROS 或前端依赖。

## 使用车端已有地图

首次部署请先按下文「更新与编译」构建。车端已有 `~/my_map.yaml` 和 `~/my_map.pgm`，YAML 中的图像名为 `my_map.pgm`。在 **车端** 执行以下命令导入副本，保留家目录原件。目标已有任一同名文件时先核对两个文件，避免混用。

```bash
mkdir -p ~/jdbot_ws/maps
if [[ ! -e ~/jdbot_ws/maps/my_map.yaml && ! -e ~/jdbot_ws/maps/my_map.pgm ]]; then
  cp ~/my_map.{pgm,yaml} ~/jdbot_ws/maps/
fi
```

进入「导航控制台」选择 **my_map.yaml**。带「· 导航包」后缀的是另一张同名内置地图。点击「启动导航」后保持车身静止，等待自动定位并核对地图上的位置和朝向。建图起点附近的坐标应接近 (0, 0)，YAML 中的 `origin` 表示地图栅格原点。

## 运行

先确保没有其他底盘、雷达或建图程序占用串口或话题。以下命令在电脑上执行。配置开机自启后，服务会随车端系统启动，无需登录。

```bash
ssh k3car@10.0.91.87 '~/jdbot_ws/jdbot-k3-ros2/web/service.sh start'
ssh k3car@10.0.91.87 '~/jdbot_ws/jdbot-k3-ros2/web/service.sh status'
ssh k3car@10.0.91.87 'tail -n 50 ~/jdbot_ws/jdbot_web.log'
```

打开 <http://10.0.91.87:8080/>，支持 mDNS 的网络也可访问 <http://k3car-spacemitk3com260.local:8080/>。服务启动时按仓库的 [快速启动说明](../car-ydlidar-simple.md) 中建图和导航共用的命令启动 ESP32-C6 Python 底盘（`use_cpp:=false`，电机系数分别为 `motor1_factor:=1.015` 和 `motor2_factor:=1.0`），等待 `/odom_base` 和 `/cmd_vel` 订阅者就绪。底盘默认使用 `/dev/ttyACM0`，雷达优先使用板载 CP2102 的 `/dev/serial/by-id/` 稳定路径，不存在时沿用驱动配置的 `/dev/ttyUSB0`。可设置 `JDBOT_LIDAR_PORT` 指定雷达串口，或设置 `JDBOT_LIDAR_PARAMS` 指向完整参数文件。启动脚本只在用户缓存目录生成参数副本。若扫描中 USB 断连，待设备重新接入后再次启动任务。

1. 确认小车周围安全，在视线范围内操作。按住 ↑、↓ 前进或后退，单按 ←、→ 原地左转或右转，按住前后键配合左右键可沿弧线行驶。也可按住页面按钮。
   - **Q 原地左转，E 原地右转**。专用旋转键优先于方向键，线速度固定为零。松开旋转键后停车，重新按下方向键才继续行驶。
   - 拖动「线速度」和「角速度」滑块可独立调节，按住方向键时的修改会随下一条控制指令生效。上方实测值来自底盘里程计。速度设置仅在当前页面生效，刷新后恢复默认。

   | 参数 | 默认值 | 调节范围 | 步长 |
   | --- | --- | --- | --- |
   | 线速度 | 0.25 m/s | 0.01–0.50 m/s | 0.01 m/s |
   | 角速度 | 0.50 rad/s | 0.05–1.50 rad/s | 0.05 rad/s |

2. 松键、空格、Esc、红色方块或页面失焦会立即请求停车。手动遥控时，服务端连续 380 ms 没有收到有效指令就发布零速度，底盘另有独立的 400 ms 超时。页面超过 500 ms 未更新状态会停止遥控。服务端拒绝超过 600 ms 的状态时间戳，并限制指令最迟在该时间戳后 650 ms 失效。网页没有避障和硬件急停能力。编辑地图名称时方向键用于移动光标，点击输入框以外的位置恢复遥控。
3. 在「激光建图」中选择建图模式，点击「开始建图」。服务启动 `start_ydlidar.launch.py`，收到 `/scan` 后按所选模式启动建图节点。
   - **纯激光（默认）** 使用 `cartographer.launch.py`。旧客户端调用 `POST /start` 时省略 `mapping_mode` 等同于传入 `"lidar"`。
   - **激光 + 轮式里程计融合** 对应 `{"mapping_mode":"fused"}`。新入口 `ros2 launch jdbot_slam cartographer_wheel_odom.launch.py` 复用原建图流程，启用 `use_odometry`，从 `/odom_base` 接收底盘里程计。单独启动时可用 `odom_topic:=/其他话题` 覆盖。底盘保持 `publish_tf:=false`，由 Cartographer 发布 `map → odom → base_footprint`。融合建图需要持续收到轮式里程计。
   - **激光 + 轮式里程计 + 回环检测** 对应 `{"mapping_mode":"fused_loop"}`，启动命令为 `ros2 launch jdbot_slam cartographer_wheel_odom.launch.py loop_closure:=true`。仅此模式使用 [wheel_odom_loop.lua](../jdbot_slam/config/wheel_odom_loop.lua) 搜索回环约束并周期性优化位姿图。建议绕行后再次经过起点附近特征清晰的区域，等地图更新并检查墙体对齐后再保存。相似走廊可能误匹配，回到原处也不保证每次都能检出回环。
   - **Cartographer 轮式融合 + SLAM Toolbox** 对应 `{"mapping_mode":"fused_toolbox"}`，启动命令为 `ros2 launch jdbot_slam cartographer_slam_toolbox.launch.py`。Cartographer 局部前端融合 `/scan` 和 `/odom_base`，发布 `/odom` 与 `odom → base_footprint`。异步 SLAM Toolbox 根据扫描时刻的 TF 和 `/scan` 建图、检测回环并优化位姿图，独立发布 `map → odom` 和 `/map`。建图参数来自 [mapper_params_online_async.yaml](../jdbot_slam/config/mapper_params_online_async.yaml)，启动文件将基座设为 `base_footprint`。底盘保持 `publish_tf:=false`。网页保存的是栅格地图，不能用它恢复位姿图。
   - 等待首帧 `/map`，地图会叠加 TF 位姿、实时扫描点和当前页面记录的轨迹。可滚轮缩放、拖拽或点击适应地图。刷新页面会重置轨迹和视角，建图进程继续运行。切换模式前先保存地图并停止建图。建图模式与导航的里程计模式独立。
4. **先保存，再停止建图**。地图名可用英文字母、数字、下划线和短横线，最长 48 字符，首字符不能是短横线。同名文件不会被覆盖。点击「保存地图」，等页面显示本次保存的 YAML 路径。Nav2 同时在远端 `~/jdbot_ws/maps/` 写入同名 PGM。保存后仍可继续建图。
5. 「停止建图」会停车并关闭建图节点和雷达，保留底盘和最后一帧预览。再次开始会建立一张新地图。关掉浏览器不会关闭服务。结束使用后在电脑执行以下命令关闭全部由服务启动的节点。

```bash
ssh k3car@10.0.91.87 '~/jdbot_ws/jdbot-k3-ros2/web/service.sh stop'
```

## 地图视角

- 实时地图和「地图管理」预览右下角的旋转按钮每次转动 15°，点击中间的角度可回正。「适应地图」保留旋转角度并重新居中缩放。
- 在实时地图上，按住鼠标右键左右拖动可自由旋转，Shift 加滚轮每次微调 1°。触屏浏览时可双指旋转、缩放和平移。选点时用单指拖动设置朝向。
- 旋转只改变当前页面的显示。小车、激光点、轨迹和规划路线跟随地图旋转，定位和目标点仍使用原地图坐标。刷新页面或切换地图会重置视角，保存和下载的地图不受影响。

## 展示热点与网络管理

- 启用开机网络选择后，先让 NetworkManager 连接已保存且允许自动连接的 Wi-Fi，拿到局域网 IPv4 即可，无需互联网。约 20 秒后若未连接，车端尝试启动 2.4 GHz WPA2 热点 **JDBot-K3**，由车端分配地址。手机或电脑连接后打开 <http://192.168.66.1:8080/>。手机若提示无互联网，请选择保持连接。
- 展示中没有周期性切网任务。附近出现已保存的网络时，热点会保持运行。开机已连上 Wi-Fi 时，出门前可在网页手动切到展示热点。若在 Wi-Fi 模式下直接离开覆盖范围，可能失联，重新开机才会再次执行自动选择。
- 在顶部「网络」查看当前连接、IP 和切换结果。先退出建图及导航，等待地图保存完毕，再输入网络管理码。选择「连接 Wi-Fi」时填写完整名称，新网络需填写 WPA2 个人密码，已保存的网络可留空。选「展示热点」可手动开启热点。切换会中断网页和 SSH，连接新网络后再打开网页。Wi-Fi 下也可用路由器分配的地址访问。
- 切换前 C++ 节点锁定遥控并反复发布零速度，验证底盘在 0.6 秒内持续静止（线速度绝对值小于 0.01 m/s，角速度绝对值小于 0.03 rad/s）。反馈过期或 4 秒内未确认停车即放弃。新网络先用临时配置试连，成功才保存。失败时尝试恢复原连接，恢复失败则尝试展示热点。
- 热点密码和网络管理码分别随机生成。凭据保存在车端仅 root 可读的 `/etc/jdbot-network.json`，可通过受信任的 SSH 会话执行 `sudo cat /etc/jdbot-network.json` 查看，`psk` 是热点密码，`admin` 是管理码。请勿将凭据放进仓库或公开分享。
- 默认允许所有能连接网页的设备遥控小车，管理码只保护网络切换。网页通过本地提供的 TweetNaCl.js 1.0.3 与车端 PyNaCl 加密网络设置，并用一次性随机值拒绝已完成的请求重放。页面本身使用 HTTP，无法验证页面和公钥的来源，请只在可信网络或私有热点中操作。

### 车端安装网络功能

先编译 Web 并安装下文的 systemd 单元。车端需有 NetworkManager、支持 AP 的 `wlP4p1s0`、`dnsmasq-base`、`python3-dbus` 和 `python3-nacl`。使用 Web 服务账号执行以下命令。

```bash
cd ~/jdbot_ws/jdbot-k3-ros2/web
./network/install.sh
./service.sh restart
systemctl is-enabled jdbot-network-boot@k3car jdbot-network@k3car
systemctl is-active jdbot-network@k3car
```

安装会创建禁用自动连接的热点配置、启动网络管理服务并启用开机网络选择，不会主动断开当前 Wi-Fi。若仅希望启动当前会话的网络管理服务，用 `./network/install.sh --no-enable`，保留已有自启设置。重复安装保留原密码。开机选择服务 `jdbot-network-boot@k3car` 在 Web 和底盘之前执行一次。管理服务经本机专用套接字接收请求，重启它或 Web 不会重新选择网络。若要停用自动选择，执行 `sudo systemctl disable jdbot-network-boot@k3car`，下次开机生效。

## 开机自启

在车端用 `k3car` 登录。若只想本次开机使用，将下方的 `enable --now` 换为 `start`，并略过 `is-enabled`。以下命令适用于已编译的 `/home/k3car/jdbot_ws`。先确认车已停稳、建图和导航已结束。首次安装时先关闭手动启动的实例，避免重复占用底盘。

```bash
cd ~/jdbot_ws/jdbot-k3-ros2/web
./service.sh stop
sudo install -m 0644 jdbot-web@.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now jdbot-web@k3car.service
systemctl is-enabled jdbot-web@k3car.service
./service.sh status
```

服务由 systemd 以 `k3car` 身份运行。启动时拉起底盘和已安装的网络管理服务，雷达、建图和导航按需开启。底盘串口应在上电前接好。服务最多等待 `/dev/ttyACM0` 15 秒，超时仍会启动网页。若串口较晚接入且底盘离线，可在接好后执行 `./service.sh restart`。Web 进程异常退出后，systemd 等待 5 秒再重试。日志仍在 `~/jdbot_ws/jdbot_web.log`。

安装单元后，`./service.sh start` 和 `./service.sh stop` 通过 sudo 调用 systemd。手动停止只对本次开机有效。要取消自启并立即停止，执行 `sudo systemctl disable --now jdbot-web@k3car.service`。更改服务环境变量时使用 `sudo systemctl edit jdbot-web@k3car.service` 并重启服务。

## 地图管理

地图预览由独立线程编码为 PNG，编码期间只保留最新一帧待处理地图。控制请求无需等待编码完成。停止任务时丢弃未完成的编码结果，避免旧图覆盖新任务。

点击页面顶部的「地图管理」打开地图列表。进入后方向键和 Q / E 不会驱动底盘，导航执行目标期间入口不可用。

- 按名称搜索，点击地图预览，查看尺寸、分辨率、原点和文件大小。预览支持 Nav2 保存的 8 位二进制 PGM，灰度 205 的未知区域显示为背景网格。预览和下载的图像上限为 16 MiB。
- 「选作导航地图」只切换到导航控制台并选中该地图。需再点击「启动导航」。正在建图时需先停止建图。
- 「下载 ZIP」导出 YAML 和图像，解压后将两个文件放在同一目录即可使用。
- 「重命名」同步更新 YAML 的图像引用。「移入回收站」确认后将文件对移动到地图目录的 `.trash/`，不再出现在导航列表中。可在「回收站」恢复并指定新名称，已有文件不会被覆盖。回收站不会自动清空。
- 导航包内置地图只读。只允许修改保存目录中独立的同名 YAML 和 PGM 文件对。导航服务运行期间请先停止导航再修改地图。

## 导航控制台

1. 如果正在建图，先保存地图并停止建图。点击「导航控制台」，选择地图。列表先显示 `~/jdbot_ws/maps/` 中的地图，再显示已安装的 `jdbot_navigation/map/` 地图。列表只识别文件名由英文字母、数字、下划线和短横线组成的 YAML，图像需存在于同一目录。外部复制地图后可点击「刷新」。
2. 选择导航参数文件和「定位方式」，确认「Nav2 组件模式」设置后点击「启动导航」。默认参数为 `jdbot_diff_mppi_theta.yaml`。三种定位方式都可搭配四套导航参数。若要对比效果，保留相同的地图、参数文件和起始位置，先点「停止导航服务」，等待按钮恢复后再切换。
   - **OFL · 全图定位与持续跟踪（默认）**。由 `jdbot_ofl` 搜索初始位置、持续匹配激光并发布 `map → odom`，不启动 AMCL。
   - **AMCL · OFL 初始定位**。Web 用 OFL 搜索初始位置，之后由 AMCL 持续定位并发布 `map → odom`。
   - **OFL 全图初始化 + PRISM-Loc 持续跟踪**。OFL 负责初始定位和重新定位，PRISM-Loc 接手后独自发布 `map → odom`。
   - **里程计模式**。默认使用轮式 + 激光融合。可切换到纯激光前端或 Cartographer ROS 的 TF 转里程计模式。三种模式都可以搭配任一定位方式，切换前请先停止导航服务。
   - **Nav2 组件模式（默认勾选）**。地图服务、选中的 OFL 或 AMCL 节点、生命周期管理器和导航节点加载到同一个 `nav2_container`。取消勾选则分进程启动。两个模式下底盘、雷达、激光里程计和 Web 仍独立运行。要更换模式，请先停止导航。
3. 保持小车静止，查看「小车定位」面板。看到「自动定位成功」、「OFL 跟踪中」或「PRISM-Loc 跟踪中」后，请核对蓝色箭头的位置、朝向和橙色激光点是否贴合地图墙线。定位不会下发导航目标。
   - 选取目标点时，定位按钮会暂时禁用。手动定位时，目标点按钮会暂时禁用。点击「取消选点」即可切换操作。
   - 搬动过小车、位置有误或提示「定位未通过」时，停稳后点击「重新定位」。已有目标须先取消。重新定位会使上一位置失效，直到再次获得确认。
   - 若场地有对称走廊或环境变化大，可点「手动定位」，在地图空闲处按下小车实际位置，向车头方向拖动，再点「确认初始位姿」。单击的默认方向为地图正 X 轴，选错可重新拖动。OFL 模式会在手动指定的位置和朝向附近验证匹配结果。
4. 点击「目标点」，同样拖动确定目标位置和到达朝向，点击「发送导航目标」才会调用 `/navigate_to_pose`。紫色线条表示 `/plan` 规划路径，绿色线条只显示当前目标的行驶轨迹。目标完成、取消或失败后清空轨迹，手动遥控不计入导航轨迹。页面显示剩余距离和完成、取消或失败状态。所选点落在地图外、未知区域或障碍物上时，请换一个位置。
5. 自主导航期间，发出目标的标签页每 500 ms 续一次心跳。网络中断、刷新、切到后台或关闭页面后，**小车可能继续行驶，最长 15 秒**。回到原标签页并恢复有效心跳后，继续同一个目标，无需重发。刷新恢复依赖浏览器允许使用会话存储。隐藏的页面暂停心跳，其他浏览页面不会自动续期。
6. 任一页面都可以按空格、Esc、停车按钮或「取消目标并停车」取消任务。要停车请主动操作并确认小车已停稳。网页停止指令无法代替硬件急停。心跳超过 15 秒、传感器异常或定位失效时会停车并取消目标。取消后的目标不会自动恢复。取消操作超时将关闭导航服务。
7. 「停止导航服务」退出 Nav2、激光里程计和雷达，保留底盘，之后可更换地图或重新建图。激光建图和导航不能同时运行。

手动遥控保持原有的松键、失焦和断线停车逻辑。遥控指令超过 380 ms 未更新就停车。延迟到达的遥控松键请求不会取消后续导航。

导航界面会显示上次任务的终止原因。`/state` 中的 `nav.stop_reason`、`nav.heartbeat_age_ms` 和 `nav.heartbeat_timeout_s` 分别表示终止原因、距上次有效心跳的毫秒数和超时秒数。车端可用以下命令查看任务日志，区分主动停车、网页心跳超时、雷达异常、定位丢失和 Nav2 执行失败。

```bash
grep '导航任务终止' ~/jdbot_ws/jdbot_web.log | tail -n 30
```

### 自动定位的实现与限制

Web 收到雷达扫描后只启动选中的里程计。底盘发布 `/odom_base`，不发布里程计 TF。收到有效的 `/odom` 后，`web_nav.launch.xml` 将地图、参数文件、定位方式和组件模式传给 `jdbot_navigation/lidar_nav2.launch.py`。OFL 和 AMCL 共用 [OFL 匹配库](../jdbot_ofl/third_party/ofl/README.md)。

| 里程计模式 | `odom_mode` | 启动方式 |
| --- | --- | --- |
| 轮式 + 激光融合（默认） | `fused` | `cartographer_lidar_odometry lidar_odometry.launch.py use_odometry:=true`，轮式预测与激光匹配 |
| 纯激光 · Cartographer 前端 | `lidar` | 同一前端，设置 `use_odometry:=false` |
| Cartographer ROS · 纯激光 TF 转里程计 | `cartographer` | [jdbot_slam cartographer_odom.launch.py](../jdbot_slam/launch/cartographer_odom.launch.py)，使用 `provider_odom.lua`，由 `tf_to_odom_node` 将 `odom → odom_inter → base_footprint` 转为 `/odom`，不融合轮速或 IMU |

`POST /nav/start` 的 `localization` 字段接受 `ofl`（省略时的默认值）、`amcl` 或 `ofl_prism`，`use_composition` 接受布尔值，默认 `true`。例如 `{"map":"saved/my_map","localization":"amcl","use_composition":false}`。`GET /state` 返回 `nav.method`、`nav.use_composition`、`nav.localization.phase` 和 `nav.localized`。导航运行期间不能切换定位方式。

`POST /nav/start` 通过 `odom_mode` 选择里程计，`GET /state` 返回 `nav.odom_mode`。旧客户端省略此字段时，使用 `use_wheel_odom` 选择融合（默认 `true`）或纯激光前端（`false`）。融合模式下，轮式消息超时 0.2 秒时，里程计会切回激光预测，恢复后自动重新使用轮式数据。Web 仍独立检查底盘连接，失联后会停止导航。查看[里程计说明](../cartographer_lidar_odometry/README.md)或在车端检查实际切换日志。

```bash
grep -aE 'Cartographer front end|Cartographer wheel prediction active|Wheel odometry timed out|Scan matching interrupted' ~/jdbot_ws/jdbot_web.log | tail -n 20
```

**OFL 参数和生命周期**

四套激光导航参数文件都提供独立的 `ofl.ros__parameters` 段，示例见 [jdbot_diff_mppi_theta.yaml](../jdbot_navigation/config/jdbot_diff_mppi_theta.yaml)。OFL 持续跟踪和混合模式的全图初始化均使用这组参数。AMCL 模式仍使用 Web 内置匹配器进行初始定位。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `global_frame_id`、`odom_frame_id`、`base_frame_id` | map、odom、base_footprint | 地图、里程计和车身坐标系 |
| `scan_topic`、`map_topic` | scan、map | 激光与地图输入。Web 和导航栈须使用相同话题和坐标系 |
| `match_resolution`、`max_range`、`min_valid_points` | 0.05、10.0、40 | 匹配分辨率和最大量程（米）、每帧参与匹配的有效点数下限 |
| `max_wall_miss_fraction`、`min_score_ratio` | 0.45、1.05 | 墙面失配比例上限、全图搜索的第一和第二候选得分比下限 |
| `track_search_m`、`track_angle_window_deg` | 0.55、24 | 跟踪时的局部搜索范围（米、度） |
| `correction_gain` | 0.20 | 每次跟踪修正采用的匹配结果权重，取值大于 0 且不超过 1 |
| `enable_odom_fallback`、`recovery_confirm_frames` | true、2 | 是否允许仅靠里程计推算，以及切回匹配需要的连续一致帧数 |
| `transform_tolerance` | 0.4 | 发布地图到里程计 TF 时前推的秒数 |

Web 读取 `~/jdbot_ws/install/jdbot_navigation/share/jdbot_navigation/config/` 中选中的 YAML。参数在节点创建时读取，修改后重启导航即可。建议长期修改写入源码的 `jdbot_navigation/config/`，在工作区执行 `colcon build --packages-select jdbot_navigation` 更新安装目录，无需重新编译 C++。

两种运行模式均由 `lifecycle_manager_localization` 依次配置、激活 `map_server` 与所选的 OFL 或 AMCL 节点。混合模式下管理地图服务和 OFL，PRISM-Loc 以独立进程运行。OFL 停用时释放地图、传感器订阅和 TF 资源，重新激活后从当前地图重新定位。Web 停止组件模式时先停车，再请求导航和定位管理器依次关闭节点，超时则继续清理进程。

**OFL 持续跟踪**

- OFL 节点读取 `/map`、`/scan` 和里程计 TF。静止时取得三帧一致的匹配后，用里程计预测当前位置，再用激光与地图的匹配结果修正。可通过 `/ofl/pose` 和 `/ofl/status` 查看位姿与状态。
- **里程计推算中**（`predicting`）。本次导航已完成初始定位后，若激光与地图失配，或本帧只有 1～39 个有效点且扫描和里程计 TF 有效、连续，OFL 保持上次可信的 `map → odom` 不变，结合实时的 `odom → base_footprint` 更新车身位置和朝向。推算时仍检查里程计突跳、数据时效和地图空闲区域，推算本身不设时间、里程或转角上限。Web 保留当前目标，到达后也可继续发送新目标。默认连续两帧地图匹配给出一致修正后，自动切回 `tracking`，无需重新发送目标。
- 里程计长时间独立推算会积累误差。请核对实际位置和地图上的车身箭头，偏差明显时先停车再重新定位。停止导航、更换地图、点击「重新定位」都会清除旧参考，必须重新获得可信初始位姿。
- **OFL 局部恢复中**（`recovering`）。若关闭推算且匹配失败，或雷达、里程计 TF 等输入异常导致 0.8 秒没有有效定位输出，或预测位置离开已知空闲区，OFL 停止更新 TF，Web 取消目标并停车。先在预测位置附近匹配，静止三帧一致后恢复。局部恢复计时独立于扫描回调，6 秒仍未恢复则转全图搜索。每帧不足 40 点不能进行全图或局部匹配。无有效测距的扫描不用于推算，也不会延长定位有效期。里程计发生突跳时直接放弃旧变换并全图搜索。已取消的目标不会自动恢复。
- 在 `~/jdbot_ws/jdbot_web.log` 中搜索 `[ofl]` 可查看切换原因、候选得分、墙面失配比例、位姿修正量及停止推算时的时长、里程与转角。
- 「重新定位」调用 `/ofl/global_localization` 进行全图搜索。「手动定位」通过 `/initialpose` 提供局部搜索起点。两种操作都要等定位结果与地图坐标变换一致才能发目标。

**OFL 全图初始化 + PRISM-Loc 持续跟踪**

- 选择 `ofl_prism` 后，OFL 使用所选导航 YAML 的 `ofl` 参数。启动文件为它开启 `seed_only`。车身停稳且三帧匹配一致后，OFL 通过 `/ofl/initialpose` 发送初值，随后停止逐帧匹配，不发布定位 TF。
- PRISM-Loc 以独立进程读取 [prism_loc.yaml](../jdbot_navigation/config/prism_loc.yaml)。混合模式开启 `ofl_initialization`，关闭原生全图搜索、固定初值和原生重定位服务。收到初值后丢弃时间戳较早的扫描，在初值附近初始化粒子滤波。Web 要求新位姿与初值相差小于 15 cm 和约 8°，并等待地图 TF 与跟踪结果一致。
- 「重新定位」调用 `/ofl/global_localization`，搜索时暂停原有 PRISM 输出并禁止发送目标。「手动定位」将 `/initialpose` 中的有效选点经 OFL 转交给 PRISM-Loc，跳过自动搜索。
- Web 要求最新的 `/prism_loc/pose` 与地图 TF 一致，位姿停止更新超过 0.8 秒时取消目标。

**AMCL 模式的初始定位**

Web 在独立线程预载所选地图，匹配三帧新扫描，向 AMCL 提交一次中位位姿。重新定位复用当前会话的地图缓存。退出导航会丢弃未完成的结果。

- 轮速反馈须连续静止至少 0.6 秒。每帧至少 80 个有效点，使用 10 m 内的回波，按雷达 TF 转换到 `base_footprint`。候选分数比至少 1.05，墙面失配比例不超过 45%，候选及中位结果必须落在当前地图的已知空闲区。
- 三帧相对中位位姿的偏差须在 10 cm 和 4° 内，角度跨越 ±180° 时按圆周计算。最多尝试六次匹配。导航就绪后整体超时 15 秒，AMCL 确认窗口最多 8 秒。自动结果还需新时间戳的 AMCL 位姿在 30 cm 和约 15° 范围内。地图到车身的坐标变换也须更新，并且与候选的偏差不能超过 15 cm 和 8°。未确认时禁止发送目标。

三种定位方式下，高分都不能排除相似环境的误匹配。请先选对地图，再核对扫描与墙线。地图太大、遮挡严重、雷达数据过期或缺少坐标变换时请按提示检查，必要时手动定位。

**默认导航方案**　[MPPI + Theta*](../jdbot_navigation/config/jdbot_diff_mppi_theta.yaml) 为网页、未传 `params` 的 Web 请求和激光导航启动文件的默认配置。[MPPI + Smac 2D](../jdbot_navigation/config/jdbot_diff_mppi_smac.yaml) 仍可手动选择。两份文件互相独立，实际路径跟踪控制器均为 `nav2_mppi_controller::MPPIController`。默认方案使用 `nav2_theta_star_planner/ThetaStarPlanner`，全局地图为未知区边界增加膨胀代价。部分空旷直段更直，绕障转角可能更尖。两套 MPPI 参数均使用 K3 的车身轮廓，前端延伸至 0.12 m。

**RPP 调参**　后续优化统一修改 [jdbot_diff_rpp.yaml](../jdbot_navigation/config/jdbot_diff_rpp.yaml)。固定前视距离为 0.46 m，期望线速度为 0.42 m/s。速度平滑器过滤绝对值小于 0.03 rad/s 的转向指令。

仅 RPP 使用 [直线优先规划插件](../jdbot_straight_planner/src/planner.cpp)。每次规划先检查能否沿用同一目标的剩余路径，再尝试直连。直连受阻时，用 Smac 2D 搜索，再按原路径偏离连线最大的位置递归分段，拉直可通行段，给折角插入相切圆弧。插件复查整条路径的每一段和端点。若平滑后单次最大转角或累计转向增加，则退回通过净空检查的原路径。两者都不满足最低净空时，本次规划失败，交回 Nav2 处理。

| GridBased 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `straight_clearance` | 0.38 m | 直连、分段拉直、圆弧和路径复用的中心净空 |
| `minimum_clearance` | 0.20 m | 原 Smac 路段的最低中心净空，至少为车体外接半径 |
| `corner_radius` | 0.65 m | 目标转弯半径，空间不足时缩小，低于 0.25 m 时不插弧 |
| `reuse_max_offset` | 0.06 m | 车身中心到旧路线的偏差上限，设为 0 可禁用复用 |
| `reuse_shortcut_gain` | 0.20 m | 直连可行且能节省超过此距离时，放弃旧绕行路线 |

净空按车身中心到障碍物、未知区域和边界计算，并额外计入半个栅格对角线。RPP 禁止规划穿越未知区域。路径复用限于相隔不足 2.5 秒、目标位置和朝向相同的规划请求，只在路径前 1.2 m 查找投影，裁去走过的部分，并对接入段和剩余整条路径重新检查净空。检查依赖当前全局代价地图，不能代替现场看护。

**未知区域**　对 Nav2 保存的三值 PGM，若原阈值会把灰色未知像素（205）解读成空闲区域，服务会在 `~/.cache/jdbot_web/navigation.yaml` 写入临时配置，将 `free_thresh` 设为 0.19 并指向原图。原 YAML 和 PGM 保持不变。选点会拒绝未知区域，路径规划仍使用导航包现有的 `allow_unknown` 配置。

**速度控制**　网页滑块只调节手动遥控速度。导航速度由 `jdbot_navigation/config/` 中选定的参数文件控制。自动执行目标期间禁止手动驱动。导航启动文件将速度平滑器和恢复行为的输出重映射至 `/jdbot_web/nav_cmd_vel`。C++ 节点只在本网页发出的目标被接受且仍有效时向 `/cmd_vel` 转发，取消后丢弃残留的减速输出。

## 独立运行导航

YAML 中的图像路径为相对路径，请将 YAML 和 PGM 放在一起。关闭网页服务释放底盘，按 [快速启动说明](../car-ydlidar-simple.md) 的导航步骤启动底盘、雷达和里程计，再通过 `map` 参数直接加载已保存地图，例如地图名为 `room_01` 时在小车上执行以下命令。无需复制进源码或重新编译导航包。

```bash
ros2 launch jdbot_navigation lidar_nav2.launch.py map:="$HOME/jdbot_ws/maps/room_01.yaml"
```

## 配置与访问范围

- 默认监听全部 IPv4 接口的 8080 端口。默认不限制客户端 IP 或子网。保留 Host 校验和写请求的同源检查。
- 换热点后让控制设备和小车接入同一网络，重新打开 <http://k3car-spacemitk3com260.local:8080/>。无需因 IP 变化重启服务。若热点或设备不支持 mDNS，可在热点的已连接设备列表查看小车 IPv4 地址，使用 `http://小车当前IP:8080/`。若热点启用了客户端隔离，需允许设备间通信。
- 网页没有登录验证。所有能访问服务的设备都能遥控小车、启动导航和管理地图。仅在可信网络使用，不要向公网映射端口，同一时间由一人操作。
- 可选用 `JDBOT_BIND=127.0.0.1 ./run.sh` 只允许本机访问，`JDBOT_CLIENT=lan ./run.sh` 只允许本机和直连子网访问，或 `JDBOT_CLIENT=10.0.91.50 ./run.sh` 指定唯一的远端客户端。默认值为 `JDBOT_BIND=0.0.0.0`、`JDBOT_CLIENT=all` 和 `JDBOT_PORT=8080`。可通过 `JDBOT_WS` 和 `JDBOT_MAPS` 指定工作区及地图目录。
- 手动运行会沿用已有的 `ROS_DOMAIN_ID`（车端交互式终端为 77），未设置时默认 73，默认 `ROS_LOCALHOST_ONLY=1`。车端 systemd 单元默认使用域 73，设置 `JDBOT_LOOPBACK_UDP=1`，用 [Fast DDS 配置](fastdds-loopback.xml) 仅允许 127.0.0.1 的 UDP 通信。此模式用接口白名单限制本机，显式关闭 Humble 的 `ROS_LOCALHOST_ONLY` 开关，避免它额外启用共享内存，解决 SSH 注销后共享内存被清理引起的底盘离线。无需改系统级登录设置。HTTP 访问独立于 ROS 发现。请勿同时运行多个遥控程序。

- Web 服务的回环 UDP 传输申请 4 MiB 接收缓冲区，与[独立导航配置](../jdbot_navigation/config/fastdds-nav2.xml)一致。两份配置都将 Nav2 容器 `load_node` 的响应匹配等待上限设为 1 秒，仅在组件模式下生效。导航启动文件保留 Web 服务指定的回环配置。旧版 `rclcpp_components` 如出现容器退出超时，可取消勾选「Nav2 组件模式」。

## 更新与编译

电脑端在 K3 仓库根目录执行，先确认车端对应源码无未保存的修改。同步 Web、建图、里程计、OFL、PRISM-Loc、直线规划插件和导航参数，保留车端已有的地图。

```bash
rsync -aR web jdbot_slam cartographer_lidar_odometry third_party/prism_loc jdbot_ofl jdbot_straight_planner jdbot_navigation/package.xml \
  jdbot_navigation/config/{fastdds-nav2.xml,prism_loc.yaml} jdbot_navigation/launch/{lidar_nav2.launch,localization_launch}.py \
  jdbot_navigation/config/jdbot_diff_{dev,rpp,mppi_theta,mppi_smac}.yaml \
  k3car@10.0.91.87:jdbot_ws/jdbot-k3-ros2/
```

远端准备好仓库 [安装说明](../installation.md) 中的驱动、Cartographer、SLAM Toolbox（`slam_toolbox`）和 Nav2，以及 `libopencv-dev libevent-dev libminizip-dev libpng-dev nlohmann-json3-dev pkg-config libyaml-cpp-dev`、`nav2_theta_star_planner`、`nav2_msgs`、`rclcpp_action` 和 `launch_xml`。在已编译过其余机器人包的工作区执行以下命令。使用支持 OpenMP 的 GCC 构建。仓库内的 `jdbot_ofl` 提供匹配库与定位节点，无需另装上游 OFL 节点。静态文件也会在构建时安装。

```bash
cd ~/jdbot_ws
./jdbot-k3-ros2/web/service.sh stop
source /opt/ros/humble/setup.bash
colcon build --packages-select jdbot_slam cartographer_lidar_odometry prism_loc_core prism_loc jdbot_ofl jdbot_straight_planner jdbot_navigation jdbot_web --cmake-args -DCMAKE_BUILD_TYPE=Release
./jdbot-k3-ros2/web/service.sh start
```

## 隔离测试

在已编译工作区根目录执行。测试使用独立的 ROS 域、回环接口、重映射的测试速度话题和临时的 ros2 替身，不启动真实驱动。覆盖 K3 文档中的底盘启动命令、默认速度、调速、原地转向、速度越界、超时停车、过期指令、跨站请求、地图预览与 ZIP 导出、重命名、回收站恢复、同名保护、建图与导航互斥、四种导航参数及非法文件名校验、激光里程计及 Nav2 启动顺序。`ofl_navigation.py` 还会启动真实的 Nav2 进程，用模拟的激光和里程计验证三种定位方式的切换、混合模式初值交接和重定位期间的目标拦截、手动定位、容器组件清单、生命周期暂停和恢复、速度话题重映射、移动跟踪、漂移修正、持续推算、推算期间接收新目标、自动切回匹配、传感器异常停车、里程计突跳、局部与全图恢复。

```bash
source install/setup.bash
ctest --test-dir build/jdbot_straight_planner --output-on-failure
/usr/bin/python3 jdbot-k3-ros2/web/test/smoke.py
/usr/bin/python3 -B jdbot-k3-ros2/web/test/network_test.py
/usr/bin/python3 -B jdbot-k3-ros2/web/test/auto_pose.py
# 模拟目标、心跳中断与恢复、跨页面停车、雷达与定位异常、Nav2 执行失败
/usr/bin/python3 -B jdbot-k3-ros2/web/test/auto_pose.py --connection
/usr/bin/python3 -B jdbot-k3-ros2/web/test/ofl_navigation.py
/usr/bin/python3 -B jdbot-k3-ros2/web/test/ofl_navigation.py --standalone
# 仅测试混合模式
/usr/bin/python3 -B jdbot-k3-ros2/web/test/ofl_navigation.py --hybrid-only
```
