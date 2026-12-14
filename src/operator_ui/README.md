# 二维上位机

[MarineRoboLab](../../README.md) / [源码](../) / `operator_ui`

使用 `marine_operator_ui` 查看多船位置、设置航点和跟踪任务进度。启动 WSL 中的 ROS 2 节点后，在本机打开 [浏览器控制台](http://127.0.0.1:8765/)。基础地图可离线使用，无需账号。

命令示例假设仓库位于 `~/marine_ros2_ws`。若克隆到其他位置，请换成实际路径。

## 当前功能

- 自动发现正在发布标准状态 Topic 的船舶，不在网页或参数中预设船舶数量；
- 订阅每艘船的 `nav_msgs/Odometry` 和可选 `sensor_msgs/NavSatFix`；
- 显示实时位置、航向、速度、状态新鲜度和有界历史航迹；
- 可读取旧上位机的本地百度地图瓦片，显示真实地理底图；
- 船舶详情可悬停查看，点击船舶后在地图右侧持续显示实时状态；
- 左侧地图工具栏提供选择、单目标点、连续航线和手工障碍区绘制；
- 点击目标点时在地图旁弹出 WGS84 坐标修正和删除窗口；
- 为选中的船发布标准 `nav_msgs/Path`；
- 可选加载本地 GeoJSON，绘制海岸线、岛屿、等深线、航道和航标。

网页、CSS、JavaScript 和地图瓦片都由本机 ROS 2 节点提供，不加载 CDN 或访问在线地图服务。

## 轻量前端结构

界面采用原生 HTML、CSS 和 JavaScript，不依赖 Java、Node.js 运行时、Vue、React 或在线组件库。
ROS 包直接安装并提供 `web/` 下的静态文件：

```text
web/index.html          页面结构
web/css/operator.css    舰桥式态势界面
web/js/operator.js      地图、船队状态和航点交互
```

HTTP 服务实现位于 `marine_operator_ui/http_server.py`，ROS 订阅、状态存储和航点发布仍由
`marine_operator_ui/node.py` 负责。两者通过只读状态快照和线程安全命令队列通信。

兼容接口继续保留，同时提供版本化接口：

```text
GET  /api/v1/config
GET  /api/v1/state
GET  /api/v1/background
POST /api/v1/vessels/{vessel_id}/waypoints
GET  /api/v1/health
```

## 离线地图如何平衡

第一层是永远可用的导航坐标图。第二层是可选的真实地理数据：

```text
船舶状态 / 航点
        ↓
离线 ENU 坐标图                    永远可用
        +
本地 PNG 地图瓦片                  可选，真实地理底图
        +
本地 GeoJSON 海岸线/等深线/航标    可选，不影响控制
        +
离线 MBTiles 或 ENC                后续需要时再增加
```

GeoJSON 必须使用 WGS84 经纬度。当前渲染规则很简单：多边形作为陆地，线作为海岸线、等深线或
航道，点作为航标并显示 `properties.name`。真实海图数据应从有明确许可的来源获取；本包不是认证
电子海图系统，不能用于替代正式航海导航设备。

包内的 `demo_harbor.geojson` 是**合成演示数据**，只验证本地地理层，不代表任何真实水域。

### 导入 OpenStreetMap 离线数据

小范围 `.osm` 文件可先转换为轻量 GeoJSON。地图数据保存在 ROS 工作区外，避免把大文件塞进功能包：

```bash
python3 ~/marine_ros2_ws/src/operator_ui/scripts/osm_to_geojson.py \
  <local-map.osm> \
  ~/marine_map_data/wuhan.geojson
```

当前武汉样例的中心约为 `30.526125, 114.425355`。为了让现有两艘本地 ENU 仿真船位于地图附近，可这样启动：

```bash
ros2 run marine_operator_ui operator_ui --ros-args \
  -p prefer_gps_position:=false \
  -p background_geojson_path:=<local-geojson-path> \
  -p origin_latitude_deg:=30.533828396675545 \
  -p origin_longitude_deg:=114.42097907218347
```

武汉模式不要再传珠海的 `tile_root_path`，否则两套不同地区的底图会叠在一起。这里显示的是 OpenStreetMap 离线矢量数据，不是卫星图，也不是认证电子海图。

## 快速运行

### 旧协议 MQTT 0411 状态接入

网页不直接连接 MQTT。桥节点订阅状态主题 `0411`，转换成标准 ROS 2 的 `NavSatFix`、
`Odometry` 和 `Imu`，网页随后按现有规则自动发现船舶：

```text
另一台电脑 → MQTT 0411 → mqtt_legacy_bridge → ROS 2 → operator_ui
```

0411 Payload 使用协议中原有字段名：

```json
{
  "longitude": 113.58950,
  "latitude": 22.36020,
  "height": 0.0,
  "speed": 1.2,
  "course": 90.0,
  "heading": 90.0,
  "headingAcc": 0.0,
  "eastSpeed": 1.2,
  "northSpeed": 0.0,
  "verticalSpeed": 0.0,
  "pitch": 0.0,
  "rolling": 0.0,
  "angularX": 0.0,
  "angularY": 0.0,
  "angularZ": 0.0,
  "accX": 0.0,
  "accY": 0.0,
  "accZ": 0.0,
  "deviceState": 1
}
```

安装依赖和本地调试 broker：

```bash
sudo apt update
sudo apt install python3-paho-mqtt mosquitto mosquitto-clients
```

构建并启动（不会启动 S175 或虚拟演示船，也不会向 0361 发布控制）：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/marine_ros2_ws
colcon build --symlink-install \
  --packages-select simulation marine_operator_ui
source install/setup.bash

ros2 launch marine_operator_ui mqtt_legacy_demo.launch.py \
  broker_host:=127.0.0.1 \
  vessel_id:=vessel_1 \
  state_topic:=0411
```

该 MQTT Demo 默认不要求地图瓦片，旧瓦片被移动或删除时仍可使用离线坐标网格调试。若本机
存在地图目录，可额外传入 `tile_root_path:=/path/to/roadmap`。

本机发送一次 0411：

```bash
mosquitto_pub -h 127.0.0.1 -t 0411 -m \
'{"longitude":113.58950,"latitude":22.36020,"height":0,"speed":1.2,"course":90,"heading":90,"headingAcc":0,"eastSpeed":1.2,"northSpeed":0,"verticalSpeed":0,"pitch":0,"rolling":0,"angularX":0,"angularY":0,"angularZ":0,"accX":0,"accY":0,"accZ":0,"deviceState":1}'
```

浏览器打开 `http://127.0.0.1:8765`。连续改变经纬度发送时，船标与航迹就会移动。Topic、
broker 地址、船号和速度单位比例均为 launch 参数；若实际航速不是 m/s，可通过
`speed_scale_to_m_s` 换算。

0361 下行字段也已在协议层严格校验，但 launch 默认设置
`enable_control_publish:=false`，不会把网页操作直接发给真实执行器。需要接入控制器时，ROS
向 `/vessels/{vessel_id}/control_0361_json` 发布 `std_msgs/String`，并显式启用控制发送；启用前
必须确认油门、舵角和翻斗的单位、范围与失联保护。

## S175 动力学局域网 Demo

一条命令启动 S175 三自由度航点闭环和局域网页面：

```bash
source /opt/ros/jazzy/setup.bash
source ~/marine_ros2_ws/install/setup.bash
ros2 launch marine_operator_ui s175_lan_demo.launch.py
```

本机访问 `http://127.0.0.1:8765`。启动文件让 HTTP 服务监听
`0.0.0.0:8765`；WSL 2 NAT 环境还需要在 Windows 将该端口转发到当前 WSL IP，
并仅在专用/家庭网络防火墙配置中放行 TCP 8765。随后同一局域网设备访问：

```text
http://<Windows 局域网 IP>:8765
```

网页添加航点并点击“发布航点”后，数据流为：

```text
nav_msgs/Path → LOS → 航向 PID → PWM/舵角
→ S175 3DOF → nav_msgs/Odometry → 网页
```

该 Demo 不启动 MQTT 桥，也不发送真实执行器命令。
它会启动独立的船端遥测上报节点，将
`/vessels/vessel_1/odometry` 转换为旧协议 0411，并发布到本机
`127.0.0.1:1883`。本机验证命令：

```bash
mosquitto_sub -h 127.0.0.1 -p 1883 -t 0411 -v
```

该方向只做 `ROS → MQTT`，不会再订阅同一个 0411 Topic，因此不会和地面端
`mqtt_legacy_bridge` 形成遥测回环。

同一个 Demo 也会启动船端 0361 接收器：

```text
MQTT 0361
→ /vessels/vessel_1/control_0361_json
→ S175 固定工作点执行器输入
→ Odometry → MQTT 0411
```

0361 按协议使用百分比：油门 `0～100`，舵角和翻斗 `-100～100`。S175 辨识方程
缺少全油门标定，因此仿真适配器只用平均油门判断启停；非零油门使用经过验证的
`PWM=1400 us` 工作点。平均舵角百分比线性映射为 `±25 deg`，左右差速和翻斗暂不
进入 S175 单桨单舵模型。零油门或连续 `0.75 s` 没有收到新命令时，仿真船立即停下。

本机发送一个右转命令：

```bash
mosquitto_pub -h 127.0.0.1 -p 1883 -t 0361 -q 1 -m \
'{"accL":20,"accR":20,"rudderL":40,"rudderR":40,"tipBuckL":0,"tipBuckR":0}'
```

最省事的珠海双船演示是一条命令同时启动 S175 航点船、`vessel_2` 演示船和 8765 上位机：

```bash
source /opt/ros/jazzy/setup.bash
source ~/marine_ros2_ws/install/setup.bash
ros2 launch marine_operator_ui zhuhai_demo.launch.py
```

浏览器打开 `http://127.0.0.1:8765`。按 `Ctrl+C` 会一起结束这三个节点，不需要再逐个寻找进程。若旧瓦片移动了位置，可覆盖默认参数：

```bash
ros2 launch marine_operator_ui zhuhai_demo.launch.py \
  tile_root_path:=/path/to/roadmap
```

构建：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/marine_ros2_ws

colcon build --symlink-install --packages-select marine_operator_ui
source install/setup.bash
```

终端一启动上位机，并读取旧工程中的本地真实地理瓦片：

```bash
ros2 run marine_operator_ui operator_ui --ros-args \
  -p prefer_gps_position:=false \
  -p tile_root_path:="<local-tile-root>" \
  -p origin_latitude_deg:=22.3601885 \
  -p origin_longitude_deg:=113.5894056
```

这个原点把局部 ENU 仿真放到现有瓦片覆盖的珠海唐家湾附近；它只改变界面上的地理映射，航点发布
时会用同一原点转换回原来的 ENU 坐标，所以不改变单船控制闭环。若实船提供 GPS，应改用真实任务区域
的坐标与地图数据。

终端二启动三船演示：

```bash
source /opt/ros/jazzy/setup.bash
source ~/marine_ros2_ws/install/setup.bash
ros2 run marine_operator_ui operator_ui_demo
```

然后用 Windows 浏览器打开：

```text
http://127.0.0.1:8765
```

不需要演示数据时，直接让仿真、VRX 或真实船发布对应状态 Topic。

## 船舶自动发现与默认 Topic

上位机每秒检查 ROS 图。只要某个发布者按以下规则上报 `Odometry` 或 `NavSatFix`，对应船舶就会
自动出现在网页中：

```text
/vessels/{vessel_id}/odometry       nav_msgs/Odometry
/vessels/{vessel_id}/fix            sensor_msgs/NavSatFix
/vessels/{vessel_id}/waypoint_path  nav_msgs/Path
```

停止上报超过默认 10 秒后，该船从网页在线列表中消失。模板和超时时间都可配置，例如：

```bash
ros2 run marine_operator_ui operator_ui --ros-args \
  -p odometry_topic_template:="/{vessel_id}/odometry" \
  -p gps_topic_template:="/{vessel_id}/fix" \
  -p waypoint_topic_template:="/{vessel_id}/waypoint_path" \
  -p vessel_timeout_s:=10.0
```

网页端只消费后端返回的在线船舶集合，不维护固定数量或默认 `vessel_1`。

## 坐标约定

- `Odometry.pose.position.x`：ROS ENU 东向位置；
- `Odometry.pose.position.y`：ROS ENU 北向位置；
- `Odometry` 四元数：ROS ENU yaw，界面转换为北为零、顺时针为正的航向；
- 地图航点：WGS84 经纬度；
- 发布的 `nav_msgs/Path`：以配置原点转换回 ROS ENU `map` 坐标。

仿真使用局部位置时，必须为界面和任务执行器配置同一个原点：

```bash
-p origin_latitude_deg:=30.0
-p origin_longitude_deg:=114.0
```

当 GPS 和 Odometry 同时存在时，默认使用 GPS 位置以及 Odometry 的航向、速度。仅有 Odometry 时，
使用上述原点转换为经纬度。

## 保持轻量的边界

本包不负责动力学、编队算法、LOS、PID、雷达识别或硬件驱动。它只负责观察和下发标准航点。
HTTP 服务默认只绑定 `127.0.0.1`；若改为 `0.0.0.0` 供局域网访问，应由部署环境负责网络安全。

Google Maps 可以以后作为独立在线前端加入，但不会成为本包的运行依赖。
手工障碍区当前只保存在浏览器内用于任务规划预览，不会发布给控制节点。雷达、视觉和声纳融合后的
障碍物仍暂不在本包中定义；后续只需订阅标准融合结果并叠加显示。
