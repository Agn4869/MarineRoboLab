# marine_interfaces：跨包 ROS 2 接口

> 当前状态：正式 `ament_cmake` 接口包，参加 `colcon build`。

该包只保存多个 ROS 2 包共同使用的 `msg`、`srv` 和 `action`，不保存算法、设备驱动
或 ROS 节点。接口优先使用 SI 单位和明确坐标系；PWM、串口帧和旧匿名数组只允许
出现在边界适配器中。

## 当前接口

```text
TrackedObstacle
    一条经过关联或跟踪的障碍物记录，包含类别、置信度、位姿、速度、尺寸、
    距离、方位、来源掩码和水面/水下介质标记。

TrackedObstacleArray
    带 Header 的障碍物数组。Header.frame_id 定义所有障碍物位姿所在坐标系。
```

传感器来源使用位掩码，可以组合：

```text
camera = 1
radar  = 2
sonar  = 4
lidar  = 8
```

例如相机与 LiDAR 融合目标的 `source_mask` 为 `9`，相机与海事雷达融合目标为 `3`。
LiDAR 不冒充海事雷达；声呐观测也不会因为进入统一数组而丢失自身来源和水下介质语义。

## 后续候选接口

只有出现明确跨包消费者时再添加：

```text
VesselState             船舶位姿、速度、时间戳和坐标系
MotionCommand           期望航向、航速或航迹角
RudderPropulsionCommand 舵角和推进控制意图
RelativeObservation     船间距离、方位和相对速度
ResetWorld              重置仿真世界和随机种子
StepWorld               同步推进仿真
```

相机原始数据优先使用 `sensor_msgs/Image` 和 `CameraInfo`，点云优先使用
`sensor_msgs/PointCloud2`，视觉检测优先评估 `vision_msgs`，不重复定义已有标准消息。
