# 船舶动力学与仿真

[MarineRoboLab](../../README.md) / [源码](../) / `simulation`

`simulation` 根据执行器指令计算船体加速度，再积分得到速度和位姿。环境模型和传感器据此生成观测。可用 Python 离线运行，也可以接入 ROS 2。

[最小闭环](#最小完整闭环) · [航点演示](#浏览器点选航点的单船实时演示) · [海况模型](../../docs/sea-states.md) · [状态估计](#armsauv-状态估计)

命令示例假设仓库位于 `~/marine_ros2_ws`。若克隆到其他位置，请换成实际路径。

## 与 PathFollowing.slx 的对应关系

参考模型：请在本地配置授权的模型文件路径。

| Simulink 模块 | 含义 | 当前/未来模块 |
| --- | --- | --- |
| `Prop/N`、`Rudder` | 推进和舵角输入 | `simulation/dynamics` 的命令接口 |
| `Kinetics` | `AuvMathModel.m` 计算三加速度 | `simulation/dynamics` |
| `Kinematics` | 积分速度、位置和航向 | `simulation/core/simulator_3dof.py` |
| `Subsystem1` | 带噪罗盘观测 | `simulation/sensors/compass.py` |
| `Waypoint Switch` | 当前航段和航点切换 | `simulation/planning/waypoint_path.py` |
| `Track Error Cal` | 沿轨误差和横向误差 | `simulation/planning`、`simulation/guidance` |
| `LOS+PID` | LOS/ALOS 与航向 PID | `simulation/guidance`、`simulation/control` |
| `ASV VR Sink` | 三维动画 | 未来 ROS 2/RViz 可视化 |
| `plotTrack.m` | 结果绘图 | `simulation/examples` |

## 最小完整闭环

我们复现该模型时，严格按数据流逐层完成：

```text
1. 初始化 S175 状态、参数和航点
2. 选择当前航段
3. 计算航段角、沿轨误差 xe 和横向误差 ye
4. LOS 根据 ye 产生期望航向
5. 航向 PID 根据罗盘航向产生舵角
6. 动力学根据速度、推进和舵角计算加速度
7. 积分得到下一时刻的位置、航向和速度
8. 生成罗盘观测并反馈到第 2～5 步
9. 进入航点切换范围后选择下一航段
10. 到达最后一个航点后结束并绘制轨迹
```

## 浏览器点选航点的单船实时演示

`s175_waypoint_demo` 把现有数学闭环包成一个最小 ROS 2 节点：

```text
Marine Operator 点击航点
→ /vessels/vessel_1/waypoint_path
→ WaypointTracker + LOS + heading PID
→ S175 3DOF 动力学
→ /vessels/vessel_1/odometry
→ Marine Operator 实时船位和航迹
```

先启动单船闭环：

```bash
ros2 run simulation s175_waypoint_demo
```

再启动上位机；它会从 ROS 图中自动发现正在上报的 `vessel_1`：

```bash
ros2 run marine_operator_ui operator_ui --ros-args \
  -p prefer_gps_position:=false \
  -p tile_root_path:="<local-tile-root>" \
  -p origin_latitude_deg:=22.3601885 \
  -p origin_longitude_deg:=113.5894056
```

浏览器打开 `http://127.0.0.1:8765`，在图上添加一个或多个航点后点击
“发布航点”。该演示只验证航路/航点闭环，不代表实船 PWM 标定，也不要同时运行
`operator_ui_demo`，否则两个节点会同时发布同一艘船的里程计。

## 已迁移的可替换模块

### 模型专用名称约定

凡是绑定某一船模的参数、符号约定、执行器或动力学，公开类名统一以模型名结尾，
文件名统一以小写模型名结尾。例如：

```text
ADRCConfigArmsAUV
DepthADRCControllerArmsAUV
DepthPIDControllerArmsAUV
adrc_armsauv.py
depth_pid_armsauv.py
depth_controller_metrics_armsauv.csv
```

`DepthReference`、`PIDController` 等不包含船模参数的接口和数学工具保持通用名。
新模型不得直接复用 `...ArmsAUV` 的默认参数，应建立自己的模型后缀配置并重新标定。

```text
simulation/dynamics/mini_asv_3dof.py
    ASV-mini rpm、舵角和翻斗输入的辨识模型

simulation/dynamics/armsauv_longitudinal.py
    从历史 ArmsAUV 方程提取的纵向 surge-heave-pitch 深度控制模型

simulation/control/depth_pid_armsauv.py
    将正向下深度参考转换为 ArmsAUV 艉舵命令的有界 PID 基线

simulation/control/adrc_armsauv.py
    接收仿真深度/纵倾观测的 20 Hz ESO、5 Hz 深度 ADRC

simulation/guidance/alos.py
    带侧滑估计状态的 ALOS 制导

simulation/environment/current.py
    内部 NED/FRD 坐标下的常值水平海流

simulation/sensors/compass.py
    可复现的罗盘噪声、偏置和一阶滤波

simulation/sensors/armsauv.py
    ArmsAUV 深度、纵倾角和纵倾角速度的可复现观测模型

simulation/control/pid.py
    通用 PID，并支持可选导数滤波系数 derivative_filter_n

simulation/control/pole_placement.py
    根据标量船模质量、阻尼和期望闭环极点生成 PID 增益

simulation/control/integral_smc.py
    基于 Nomoto 模型的积分滑模航向控制

simulation/control/dynamic_positioning.py
    面向全驱动船舶的 [north, east, heading] 动态定位控制
```

## 像 Simulink 一样抓取中间信号

`simulation/core/simulator_3dof.py` 的 `step_observed()` 不仅返回下一时刻
状态，还显式返回：

```text
模型加速度、扰动加速度、总加速度
当前水流、对地速度、course、beta
当前时刻位姿变化率和下一时刻状态
```

`simulation/core/trace.py` 的 `SignalTrace` 按名字保存这些信号。闭环示例已经
记录水流、course、beta、罗盘、ALOS 的 `hatAlpha`、舵角和三个加速度：

```python
result['course_rad']
result['sideslip_rad']
result['estimated_sideslip_rad']
result['compass_noise_deg']
result['total_acceleration_frd']

result['trace'].names
result['trace'].series('course_rad')
```

运行带 ALOS、水流和罗盘反馈的闭环：

```bash
python3 examples/s175_path_following.py --guidance alos \
  --lookahead-distance-m 3 --adaptive-gain 0.04 \
  --current-speed-m-s 0.2 --current-direction-deg 45
```

当前 S175 完整辨识模型的默认路径跟踪参数已经通过回转、航向阶跃和闭环扫描：

```text
PWM = 1400 us
舵角限幅 = ±25 deg
航向 PID = Kp 1.0, Ki 0.0, Kd 1.5
ALOS 前视距离 = 3 m
ALOS 自适应增益 = 0.04
自适应门限 = 1 m
航段切换距离 = 4 m
```

在默认 30 m 航点、0.2 m/s 水流和罗盘扰动下，该参数组约 152 s 完成路径，
横向误差 max/rms 约为 `5.0/1.82 m`。固定 `PWM=1400 us`、`25 deg`
舵角的稳态回转试验得到约 `1.53 m/s` 航速和 `7.83 m` 回转半径。

这些数值是当前辨识方程的仿真工作点，不是树莓派或实船 PWM 标定结果。接入真实
执行器前，必须在 `hardware` 边界重新标定 PWM、实际舵角和安全限幅。原始未整定
对照可显式使用 `--pwm-us 1500 --rudder-limit-deg 20` 复现。

### S175 完整模型与简化模型

两套方程都应按固定 PWM 的局部辨识模型理解，而不是全航速推进器模型。当前分析
发现它们最可信的共同比较点是 `PWM=1300 us`、初始纵向速度约 `2.05 m/s`、
舵角限幅 `20 deg`：

| 特性 | 完整模型 | 简化模型 |
| --- | --- | --- |
| 辨识系数数量 | 22 | 17 |
| PWM 1300 直航平衡速度 | 2.085 m/s | 2.048 m/s |
| 20 deg 稳态艏摇速度 | 18.26 deg/s | 13.99 deg/s |
| 20 deg 稳态回转半径 | 6.17 m | 8.22 m |
| 当前路径完成时间 | 112.65 s | 113.70 s |
| 当前路径 RMS 横向误差 | 1.43 m | 1.58 m |
| 主要风险 | PWM 1300 下大舵角可能发散 | 只有有限速度吸引域 |

简化模型在 PWM 1300 下的稳定直航速度吸引域约为
`1.51 < u < 2.80 m/s`，因此不能沿用示例原来的 `u0=0.4 m/s` 启动。
在该工作点下，舵角从 20 deg 增加到 25/30 deg 并不会继续缩小回转半径。

完整版当前默认路径示例仍使用经过软件扫描的 `PWM=1400 us、舵角限幅25 deg`
稳定配置；若要公平比较完整版和简化版，应改用上面的共同固定工况。两种工况都只是
软件数值验证结果，最终应由原始试验数据确认。

积分仍采用显式 Forward Euler：本步位置使用本步开始时的速度和环境信号，之后
再得到下一时刻速度。这与参考 Simulink 的主要信号顺序一致，也使中间量具有明确的
时间戳含义。

辨识模型没有质量矩阵，因此通用扰动接口明确使用
`AccelerationDisturbance3DOF`，单位为 `[m/s², m/s², rad/s²]`。物理模型中的
外力/力矩 `[X, Y, N]` 应先通过各船质量矩阵转换，不能把 N·m 直接当成角加速度。

## 已迁移的其他 PVS 水面船型

以下模型从本地 PythonVehicleSimulator 参考源码提取动力学核心，并移除其内部
积分和控制器，使其遵守当前统一的加速度接口：

```text
simulation/dynamics/frigate_norrbin_3dof.py
    100 m 护卫舰，Norrbin 非线性艏摇模型，输入实际舵角

simulation/dynamics/tanker_3dof.py
    304.8 m 油轮，输入舵角和螺旋桨 RPM，包含浅水效应

simulation/dynamics/supply_vessel_3dof.py
    76.2 m 海工供给船，输入 6 个推进器 RPM，可产生 [X, Y, N]

simulation/control/supply_allocation.py
    DynamicPositioningController 的 [X, Y, N] → 供给船 6 推进器 RPM
```

船型输入不强制统一：护卫舰和油轮使用舵角，供给船使用六推进器转速；只统一
`acceleration(velocity_frd, command) -> [u_dot, v_dot, r_dot]`。

这些模块保持彼此独立。普通 LOS、S175 和无噪声仿真仍然可以单独运行；需要研究
海流、侧滑、罗盘或其他船型时，再在示例或 ROS 节点的编排层显式组合。

ArmsAUV 纵向模型只服务于当前定深接口和确定性对照。它锁定了横向、横滚和艏摇
自由度，因此不能称为完整通用 6DOF 仿真器。完整 6DOF 迁移必须另行验证质量矩阵、
坐标、执行器方向和历史 MATLAB/Gazebo 轨迹。

ArmsAUV 的仿真传感器只生成控制器当前需要的 `depth`、`pitch` 和 `pitch_rate`。
它支持固定偏置、白噪声和随机种子，不模拟 I²C 寄存器或串口帧。真实 MS5837、
MPU9250 等驱动属于独立的 `marine_hardware` 包。

当前 ADRC 对外使用 SI 单位；其 TD、ESO 和 NLSEF 内部暂时保留历史树莓派控制器的
度制参数，以便进行行为对照。每个仿真步接收一次 `ArmsAUVSensorSample`，ESO 默认
20 Hz 更新，艉舵默认 5 Hz 更新并在两次控制更新之间保持。

运行带可复现传感器噪声的定深示例：

```bash
python3 examples/depth_adrc_armsauv.py --target-depth-m 3
```

动态定位控制器输出 `[X, Y, N]`，要求船舶具有对应的全驱动执行器。当前 S175 是
欠驱动舵桨船，不能把 DP 输出直接当作舵角；这一算法先作为供给船、半潜平台等未来
船型的清晰参考实现。

ASV-mini 方程来自本地参考工程中已经通过测试的
实现。原注释指向的参数源目录当前未在本机找到，因此 `propeller_speed_rpm` 的物理标定
范围仍需结合原始试验数据确认，现阶段只保证方程和软件接口迁移一致。

## 三层控制方式

控制方式按“谁提供命令”分成三层，而不是强迫所有船使用相同执行器：

```text
1. 航点任务模式
   WaypointPath
   → LOS/ALOS
   → SpeedHeadingReference

2. 航速航向模式
   外部直接提供 SpeedHeadingReference
   → 船型专用航速/航向控制器

3. 直接执行器模式
   绕过制导和运动控制
   → S175PwmRudderCommand / MiniASVCommand / TwinThrusterCommand
```

`simulation/control/command_levels.py` 定义控制层次和通用的
`SpeedHeadingReference`。只有期望航速和期望航向在船型之间统一；PWM、rpm、舵角、
翻斗和左右推进器等底层命令继续由各船型独立定义。

## 传统路线与智能路线

`simulation/control` 只保存传统、轻量、确定性的控制与分配算法。PINN、黑箱预测器
和 MPC 位于独立 ROS 2 包 `learning`：

```text
传统：Waypoints → LOS/ALOS → PID/SMC → S175 command
智能：Local path reference + state → MPC → S175 command
                                      ↓
                              acceleration predictor
```

物理 S175、导出参数分支和未来完整 PINN 都通过同一个直观动力学方法接入当前积分器：

```python
acceleration([u, v, r], command) -> [u_dot, v_dot, r_dot]
```

详细边界见工作空间 `docs/control_and_learning_routes.md`。

## 任务、诊断与通信

```text
simulation/core/mission.py
    completed / timeout / unstable / cancelled 终止原因

simulation/diagnostics/path_following.py
    横向误差、速度、舵角饱和和未完成诊断

simulation/environment/relative_motion.py
    对地速度、course 和 sideslip

simulation/communication/telemetry.py
    与传输方式无关的统一遥测接口和多路发布

simulation/communication/udp.py
    面向树莓派、HIL 和外部上位机的 UDP JSON 遥测

simulation/communication/mqtt.py
    可选 MQTT 遥测；未安装 paho-mqtt 时仍可离线记录
```

ROS 2 Topic/Service/Action 仍是正式系统内部的主要接口。UDP 和 MQTT 位于系统边界，
用于连接非 ROS 设备或兼容旧上位机；不另外实现原生 DDS 发布器，避免和 ROS 2 重复。

`simulation/communication/json_rpc.py` 额外保留了一个默认仅监听
`127.0.0.1` 的 TCP JSON-RPC 适配器。它用于 PyQt、Windows 调试脚本和其他没有
ROS 2 环境的控制端调用 `pause/reset/set_current/set_waypoints` 等方法。JSON-RPC
属于外部控制边界，不替代 ROS 2 Service/Action，也不默认暴露到局域网。

## ArmsAUV 状态估计

`simulation/estimation/ekf_armsauv.py` 是只依赖 NumPy 的五状态 EKF。仿真传感器直接提供
`[depth, pitch, pitch_rate]`，滤波器结合已知执行器命令和 ArmsAUV 纵向模型，估计完整状态
`[depth, pitch, surge, heave, pitch_rate]`。它不读取寄存器、串口或 ROS 消息；真实传感器驱动仍属于
`hardware`。

闭环中必须保持下面的时间顺序：

```text
读取当前传感器观测
→ ekf.correct(observation)
→ 控制器使用当前 StateEstimateArmsAUV
→ 被控对象应用 actual_command
→ ekf.predict(actual_command, dt)
```

默认协方差是 ArmsAUV 仿真工作点的参数，新船型必须另建带自己后缀的配置并重新整定。
当航速很低、艉舵长时间不动或模型与实船偏差较大时，`surge` 和 `heave` 的可观性会明显变弱。
此时协方差只能反映滤波器自身的假设，不能当作实船精度保证；应增加 DVL/航速观测、有限激励或更准确的模型。

在源码工作空间中启动固定 `3 m` 的定深示例：

```bash
cd ~/marine_ros2_ws/src/simulation
PYTHONPATH=. python3 examples/state_estimation_ekf_armsauv.py \
  --scenario fixed --fixed-depth-m 3 --duration-s 45 --seed 7 \
  --output-plot ~/armsauv_demo_results/ekf_fixed.png
```

启动“下潜→上浮→再下潜”的 `3 m → 1 m → 4 m` 多段变深示例：

```bash
cd ~/marine_ros2_ws/src/simulation
PYTHONPATH=. python3 examples/state_estimation_ekf_armsauv.py \
  --scenario profile --duration-s 120 --seed 7 \
  --output-plot ~/armsauv_demo_results/ekf_profile.png
```

两个场景都使用仿真传感器、正式 EKF、ADRC 和 ArmsAUV 动力学构成完整闭环。示例故意将
未观测的 `surge/heave` 设为错误初值，运行时打印真值和估计值，结束时输出深度跟踪误差与
跳过前 8 秒收敛段后的 `surge/heave` RMSE。需要保存完整真值、估计值、目标深度和艉舵命令时，
显式增加 `--output-csv <仓库外的输出路径>`。
图中依次显示目标/真实/EKF 深度、`surge` 估计、`heave` 估计和艉舵命令；深度坐标按正向下约定倒置。
变深场景默认使用 120 秒，因为当前 ArmsAUV/ADRC 组合的垂向跟踪速度约为 `0.1 m/s`，每段 40 秒才能真正完成目标，
而不是只切换参考深度。
