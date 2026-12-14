# 传感器融合与目标跟踪

[MarineRoboLab](../../README.md) / [源码](../) / `perception`

`marine_perception` 将相机、雷达和声呐观测整理为局部障碍物信息。相机投影、点云关联、跟踪与外参标定可离线使用。ROS 2 节点通过 `ament_python` 构建，设备驱动见 [hardware](../hardware/)。

命令示例假设仓库位于 `~/marine_ros2_ws`。若克隆到其他位置，请换成实际路径。

## 依赖边界

```text
真实传感器驱动：marine_hardware
仿真传感器：    simulation/sensors
跨包消息：      marine_interfaces
识别与融合：    marine_perception
避障规划：      autonomy
多船安全约束：  formation
系统启动：      bringup
```

核心算法保持独立于 `rclpy`。ROS 2 发布订阅、TF、时间同步和参数读取只出现在
`marine_perception/nodes/` 的薄包装节点中。

## 计划的数据流

```text
camera image → vision detection ┐
                                 ├→ camera/radar association → surface tracks ┐
radar detections ────────────────┘                                            │
                                                                              ├→ local obstacle map
sonar observations → sonar extraction → underwater tracks ────────────────────┘
```

视觉与雷达首先形成水面目标链；声呐保持独立的水下/水中目标链，最终只在统一环境模型层
汇合。融合结果通过 `marine_interfaces/TrackedObstacleArray` 发布，同时保留来源掩码、
介质、坐标系和不确定度。

## ROS 2 坐标与话题约定

- ROS 对外使用 REP-103 ENU/FLU；不得把 NED 数值直接标成 `map`。
- 推荐传感器坐标系：`camera_link`、`radar_link`、`sonar_link`。
- 障碍物局部输出可使用 `base_link`，规划输出前通过 TF2 转换到 `map`。
- 多船使用命名空间，例如 `/vessel_01/perception/obstacles`。
- 相机原始数据优先使用 `sensor_msgs/Image` 和 `CameraInfo`。
- 点云优先使用 `sensor_msgs/PointCloud2`，视觉结果优先评估 `vision_msgs`。

## 当前代码

```text
marine_perception/observation.py
    统一相机、海事雷达、声呐和 LiDAR 的观测语义。
marine_perception/projection.py
    针孔和 Gazebo 广角相机投影，不依赖 ROS。
marine_perception/fusion.py
    图像框与投影点关联、最近三维连通簇选择和尺寸估计。
marine_perception/tracking.py
    同类别最近邻跟踪，输出稳定 ID、位置和速度。
marine_perception/calibration.py
    体素降采样、SE(3) 工具和稳健 trimmed ICP；不依赖仿真真值。
marine_perception/ros_messages.py
    将纯 Python 观测转换为 marine_interfaces/TrackedObstacleArray。
marine_perception/nodes/yolo_detector_node.py
    可选 Ultralytics 后端，输出标准 vision_msgs/Detection2DArray。
marine_perception/nodes/lidar_camera_fusion_node.py
    单相机、单 LiDAR 最小融合节点。
```

第一版没有迁入旧项目的四类 `PoseArray`、第二路 LiDAR、调试图、水面视觉兜底、
仿真真值评测、数据集或缓存。声呐仍只具有统一观测契约；确认真实设备消息格式后再
增加输入节点，不提前创建不可验证的空实现。

## VRX 最小启动

VRX 专用 Topic 和广角相机参数只放在 launch 中，算法节点使用可配置的通用话题：

```bash
source /opt/ros/jazzy/setup.bash
source ~/marine_ros2_ws/install/setup.bash

ros2 launch marine_perception vrx_front_perception.launch.py
```

默认不启动 YOLO，因为模型权重、Torch 和 Ultralytics 是机器相关的可选资源。准备好
权重后显式启用：

```bash
ros2 launch marine_perception vrx_front_perception.launch.py \
  enable_yolo:=true \
  model_path:=/absolute/path/to/model.pt
```

最小输出为 `/perception/tracked_obstacles`。VRX 模型必须提供从点云 frame 到相机
optical frame 和 `base_link` 的有效 TF；frame 名不一致时通过 launch 参数覆盖，不在
算法代码中硬编码静态变换。
