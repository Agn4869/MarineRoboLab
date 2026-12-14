# MarineRoboLab

**面向无人水面艇（USV）和自主水下机器人（AUV）的仿真、控制与强化学习框架。**

*An open-source framework for marine robotics simulation, control, and reinforcement learning.*

- **开发传统控制器** · 从 [PID 阶跃实验](examples/pid_speed.py) 开始，按[控制器开发指南](docs/controllers.md)编写控制律、初始化观测器和评估跟踪误差。无需训练、PyTorch 或 ROS 2。
- **无人艇航迹跟踪** · 用 [S175 示例](src/simulation/examples/s175_path_following.py) 对比 LOS 和 ALOS，在 [二维回放](viewer/compare.py) 中查看航迹和横向误差。
- **水下机器人定深** · 从 [强化学习任务](src/rl/README.md) 了解观测、动作和奖励如何定义，比较直接控制与深度参考规划。

## v0.3 开发版 · 控制器评测

[调参、批量对照和示例目录说明](docs/tuning.md) · [MiniASV 任务源码](src/mini_asv_task) · [自动回归测试](tests)

[查看 MiniASV 航线、误差和舵角曲线](docs/mini-course/README.md) · [运行示例](examples/mini_benchmark.py)

安装 NumPy 和 Matplotlib 后，运行 `python examples/mini_benchmark.py` 比较 PID、ADRC 和 MPC。安装 PyTorch 后加 `--learn` 可加入 LSTM-MPC 与 TD3。

## 用独立任务包开发

[安装与任务开发指南](docs/tasks.md) · [第一个外部案例 auv-rl-control-lab](https://github.com/Agn4869/auv-rl-control-lab)

核心包提供任务发现、环境创建和单回合评估。AUV 案例在自己的仓库中注册动力学、TD3 训练和回放入口。只安装框架时无需 PyTorch 或 ROS 2，原有 ROS 2 包继续使用下面的构建流程。

运行 `marinerobolab inspect MarineRoboLab-AUV-Depth-v0` 查看案例的观测、动作、奖励和终止条件。可通过[配置示例](docs/tasks.md)在单环境实验中替换各项。

[v0.2 源码审计与回归方法](docs/audit-v0.2.md) · [MiniASV 线性预测与 LSTM 闭环对照](docs/mini-prediction.md)

## 四个项目如何配合

| 我要做什么 | 从哪里开始 | 由谁负责 |
| --- | --- | --- |
| 找船体几何、惯量和碰撞模型 | [Robotics-Digital-Assets](https://github.com/Agn4869/Robotics-Digital-Assets) | 资产库维护版本、坐标原点和授权来源 |
| 接入新船型、核对 FMU 变量、独立试跑模型 | [usv-fmu-simulator](https://github.com/Agn4869/usv-fmu-simulator) | 模型库维护 FMU 运行器与通信接口 |
| 换制导律、比较控制器、复现实验 | [闭环示例](src/simulation/examples/s175_path_following.py) · [二维回放](viewer/compare.py) | 本库维护算法、验证所需的参考模型、测试与指标 |
| 调试 ROS 2 多船状态和航点 | [operator_ui](src/operator_ui/README.md) | 本库保留独立的 ROS 2 上位机 |
| 编辑场景、查看三维船体与环境 | AgnSim（私有项目，需单独授权） | 仿真平台负责场景和显示，具体后端取决于版本 |

**[跨仓库协作指南](docs/integration.md)** · [代码入口与引用方向](docs/integration.md#references) · [数据和坐标约定](docs/integration.md#signals) · [联调检查](docs/integration.md#checks)

```mermaid
flowchart TD
  subgraph F["MarineRoboLab · 算法与验证"]
    P["航点与制导 LOS / ALOS"] --> C["航向 PID"]
    C -->|控制量| S["内置 S175 数值模型"]
    S -->|状态反馈| P
    S -->|仿真记录| V["viewer · 二维回放"]
    R["ROS 2 节点"] -->|状态| U["operator_ui · 多船监控"]
    U -->|航点| R
  end
  M["usv-fmu-simulator · 船舶模型"] -. 替换内置模型时需适配 .-> F
  F -. 状态转发待联调 .-> G["AgnSim · 三维仿真与展示"]
  A["Robotics-Digital-Assets · 物理资产"] -. 参数与版本 .-> M
  A -. 网格与坐标 .-> G
  classDef marine fill:#d9f5e5,stroke:#a4cfb6,color:#006b38
  class P,C,S,V,R,U,M,G,A marine
```

实线表示已有的库内数据流。虚线表示计划接入的外部项目。离线验证和 ROS 2 监控可分别运行。

## 无 ROS 2 快速验证

在仓库根目录运行，使用 Python 3.12 和 NumPy。

```bash
python -m pip install numpy
python viewer/compare.py
```

浏览器打开本地 `viewer/output/comparison.html`。网页内含完整数据，可离线查看。
用 `--no-browser` 只生成报告，用 `--current 0.1` 改变水流速度（m/s）。

两组使用同一个 S175 数值模型、航点、航向 PID 和 45° 水流，关闭罗盘噪声。
仿真步长 0.05 s，最长 240 s。先看是否完成，再比较各自全程横向误差 RMSE。
叠加航迹很接近时，取消勾选其中一组即可单独查看。单次工况不能代表算法整体优劣。

- 制导与控制算法位于 [guidance](src/simulation/simulation/guidance) 和 [control](src/simulation/simulation/control)。
- [闭环示例](src/simulation/examples/s175_path_following.py) 负责运行模型和算法。viewer 读取结果，无需启动 ROS、地图服务或 Gazebo。
- [多船上位机](src/operator_ui) 保留在线监控和航点下发功能。轻量回放不发送控制指令。
- [船舶模型项目](https://github.com/Agn4869/usv-fmu-simulator) 提供独立 FMU 接口，本示例不加载外部 FMU。

## Scope

```text
interfaces/      shared ROS 2 messages and services
simulation/      vehicle dynamics, sensors, guidance and control
perception/      camera, LiDAR/radar/sonar processing foundations
formation/       multi-vehicle formation and leader-follower logic
hardware/        actuator and hardware adapter boundaries
learning/        prediction models and MPC experiments
rl/              reinforcement-learning tasks and evaluation
operator_ui/     offline multi-vessel monitoring and waypoint tools
```

The project is organized as independent ROS 2 packages under `src/`. Build and runtime output is intentionally excluded from version control.

## ROS 2 requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3.12+

## ROS 2 build

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Build only the package you are working on when iterating:

```bash
colcon build --symlink-install --packages-select simulation
```

## Demo

The marine operator UI provides an offline multi-vessel demo. See the package README files and launch files under `src/operator_ui/` for the current entry points.

## Repository layout

```text
.
├── src/
├── docs/
├── viewer/        # offline trajectory comparison
├── README.md
└── .gitignore
```

Large maps, experiment outputs, generated workspaces and private model assets stay outside this repository.
