# 船载硬件接口

[MarineRoboLab](../../README.md) / [源码](../) / `hardware`

`marine_hardware` 在树莓派上连接传感器和执行器，并处理安全接口。它是可用 `colcon build` 构建的 ROS 2 Python 包。路径规划和控制算法由上层模块提供。

命令示例假设仓库位于 `~/marine_ros2_ws`。若克隆到其他位置，请换成实际路径。

## 当前结构

```text
hardware/
├── marine_hardware/
│   ├── actuators/
│   │   └── armsauv_pwm.py  ArmsAUV 舵角、混控和 PWM 标定
│   ├── teleop/
│   │   └── keyboard_thrust.py  WASD 到左右推力的纯 Python 映射
│   └── nodes/
│       └── keyboard_control_node.py  终端人工操纵 ROS 2 节点
└── test/
    ├── test_armsauv_pwm.py
    └── test_keyboard_thrust.py
```

目前只迁移已经有明确输入、输出和历史标定值的执行器映射。GPS、IMU、深度计、
PCA9685、串口和 CAN 驱动在真实设备接入时逐个添加，不提前创建空节点。

## 数据边界

```text
真实传感器 → 驱动节点 → ROS 标准消息
物理控制量 → 硬件标定 → PCA9685/电调命令
```

硬件包不得导入 `simulation`。两者以后只通过 `interfaces` 中稳定的 ROS 2 消息连接。
仿真传感器属于 `simulation/sensors`，真实设备驱动属于本包。

## 键盘人工操纵

键盘节点默认直接向 VRX WAM-V 的左右推进器发布 `std_msgs/Float64` 推力：

```bash
source /opt/ros/jazzy/setup.bash
source ~/marine_ros2_ws/install/setup.bash
ros2 run marine_hardware keyboard_control
```

必须从交互式终端运行。按键含义：

```text
w       前进
s       后退
a       左转
d       右转
space   停止
q       停止并退出
```

默认前进推力为 `3000 N`，转向推力为 `1500 N`，以 `10 Hz` 持续发布最后选择的
命令。节点退出、收到 `Ctrl+C` 或发生异常时都会发布零推力。实际 Topic 和限幅均可
通过参数覆盖：

```bash
ros2 run marine_hardware keyboard_control --ros-args \
  -p left_thrust_topic:=/wamv/thrusters/left/thrust \
  -p right_thrust_topic:=/wamv/thrusters/right/thrust \
  -p forward_thrust:=2000.0 \
  -p turn_thrust:=1000.0 \
  -p maximum_thrust:=2500.0
```

该节点是调试用人工操纵源，不负责控制仲裁。使用前必须停止其他会向同一推进器 Topic
发布命令的自动控制节点；接入实船时也不能直接沿用 VRX 的牛顿推力数值。

## ArmsAUV PWM 边界

`ArmsAUVPwmMapper` 接收 SI 单位下的方向舵角、艉舵角和可选横滚补偿角，输出旧树莓派
工程使用的四路舵机 PWM 和一路推进器 PWM。默认值来自旧工程：

```text
舵机中值：1460, 880, 1400, 1220
推进器中值：1385
角度比例：11.11 PWM/deg
机械限位：33 deg
```

该映射只负责确定性标定，不访问 I²C，也不负责控制算法。

真实设备接入必须先经过只读传感器、影子控制、台架限幅和低速下水四个阶段，不能直接
把仿真 PWM 当作真实硬件 PWM。
