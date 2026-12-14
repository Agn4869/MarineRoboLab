# 多船编队

[MarineRoboLab](../../README.md) / [源码](../) / `formation`

`marine_formation` 根据领航船的实时状态，为横队或纵队中的各船计算目标位置、航向和速度。算法可以离线测试。ROS 2 包使用 `ament_python` 构建，未提供独立节点或消息。

命令示例假设仓库位于 `~/marine_ros2_ws`。若克隆到其他位置，请换成实际路径。

## 航点任务与编队任务如何联动

两者在“领导船航向/速度参考”处解耦：

```text
航点 / LOS / 键盘 / VRX 任务
          │
          └── leader_motion ──→ marine_formation ──→ 领导船控制器
                                      ↑   │
                           所有船实时状态   └──→ 从船槽位和运动参考
                                                        │
                                                        ↓
                                                   从船控制器
```

- 航点任务只规划领导船，不需要知道有几艘从船或采用什么队形；
- 编队算法不读取航点列表，只读取所有船的实时状态和可选的 `LeaderMotionReference`；
- `leader_motion` 可以来自 LOS、键盘、VRX 任务或其他规划器，编队包不依赖其实现；
- 返回结果中，领导船命令原样通过限速边界，从船命令由槽位误差生成；
- 槽位方向跟随领导船的**实时航向**，不跟随尚未实现的期望航向瞬间旋转。

从船采用一条二维比例律：领导船任务的期望速度加上槽位位置误差修正向量，再转换为期望航向和
期望速度。这样横一编队中的横向落后也能得到追赶速度；当传入 `leader_motion` 时，从船也会
立即继承领导船的目标航速，不需要引入路径规划器或复杂一致性控制。

因此，更换单船任务不会修改编队算法，更换横一/纵一队形也不会修改航点规划。任务完成条件应由以后
的薄调度层组合，例如“领导船到达最终航点，并且所有从船槽位误差小于容差”，不塞进本包的几何算法。


## 任务校核与动态编队

编队包现在多了一层纯 Python 的任务校核/调度辅助，不依赖 ROS 消息：

```text
mission_checks.py
    smooth_path_chaikin      路径角点平滑，保留首尾点
    find_self_intersections  开放路径自交检测
    audit_path               统一输出路径问题列表
    Geofence                 电子围栏与禁区校核
    PlatformCapability       最小转弯半径、测线幅宽和重叠率约束

transitions.py
    formation_change_guides  队形变化中间引导点
    entry_guides             编队进队：先到槽位后方等待/捕获
    exit_guides              编队出队：按退出航向横向扇出
```

`LeaderFollowerFormation` 仍然只负责根据领导船状态生成槽位参考；当前支持 `LINE_ABREAST`、`COLUMN` 和
`WEDGE`。路径平滑、覆盖率、交叉、电子围栏和平台能力属于任务层校核，队形变化、进队和出队属于调度层
引导点生成；二者都可以先离线测试，再接 ROS 节点或上位机。

这还不是完整的避碰/重规划器：校核层只报告问题和给出简单引导点，不保证动态避障，也不直接控制推进器。
后续接入时推荐流程是：航线草案 -> 平滑 -> 自交/围栏/平台能力/覆盖率校核 -> 领导船任务 -> 编队槽位 ->
队形变化/进出队引导点 -> 单船控制器。
## 当前队形

内部统一使用局部 NED 坐标：北为 `north_m`，东为 `east_m`；航向以北为零、顺时针为正。

横一 `LINE_ABREAST`：

```text
左舷              领导船              右舷
  F2  ← spacing →   L   ← spacing →   F1
```

从船按 `vessel_id` 排序，依次分配到右一、左一、右二、左二等槽位。

纵一 `COLUMN`：

```text
前进方向 ↑
         L
         │ spacing
         F1
         │ spacing
         F2
```

从船按 `vessel_id` 排序后依次位于领导船后方。

## 领导船规则

- 配置 `leader_id` 时，该船必须出现在当前状态列表中；
- 未配置时，选择字典序最小的 `vessel_id`；
- 当前没有分布式选举、通信一致性或领导船故障切换。

## 使用示例

```python
from marine_formation import FormationConfig
from marine_formation import FormationPattern
from marine_formation import LeaderFollowerFormation
from marine_formation import LeaderMotionReference
from marine_formation import VesselFormationState

formation = LeaderFollowerFormation(FormationConfig(
    pattern=FormationPattern.COLUMN,
    spacing_m=8.0,
    leader_id='vessel_1',
))

states = [
    VesselFormationState('vessel_1', 20.0, 5.0, 0.0, 1.2),
    VesselFormationState('vessel_2', 8.0, 5.0, 0.0, 1.0),
]

# 这两个值可直接取自 LOSCommand，也可来自键盘或 VRX 任务。
leader_motion = LeaderMotionReference(
    desired_heading_rad=0.15,
    desired_speed_m_s=1.5,
)
references = formation.references(states, leader_motion=leader_motion)

leader_command = references['vessel_1']
follower_command = references['vessel_2']
```

不传 `leader_motion` 时，领导船参考默认保持其当前航向和速度，适合单独测试编队几何。

## 模块边界

第一版不负责：

- 多船动力学积分和 Gazebo/VRX 世界；
- 航点规划、LOS、避障和任务生命周期；
- PID、推力分配、推进器和硬件协议；
- 船间通信、丢包模型、分布式一致性；
- 动态重构、碰撞保证和领导船自动故障切换。

这些边界让编队算法可以同时用于纯 Python 仿真、ROS 2、VRX 和真实船。

## 构建与测试

```bash
source /opt/ros/jazzy/setup.bash
cd ~/marine_ros2_ws

colcon build --symlink-install --packages-select marine_formation
source install/setup.bash
colcon test --packages-select marine_formation
colcon test-result --test-result-base build/marine_formation --verbose
```
