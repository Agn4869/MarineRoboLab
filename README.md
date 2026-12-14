# Marine Robotics Framework

ROS 2 Jazzy framework for marine robots, covering simulation, control, perception, navigation, multi-vehicle coordination, learning and operator tools.

## 算法验证与迁移

```mermaid
flowchart TD
  M["usv-fmu-simulator · 模型和 FMU 接口"] -. 待适配 .-> V
  A["marine-robotics-framework · 算法"] --> V["Python 数值验证 · S175"]
  V --> D["viewer · 二维回放"]
  A --> R["ROS 2 适配"]
  R --> U["operator_ui · 多船监控"]
  R -. 待联调 .-> G["AgnSim · 三维场景与仿真展示"]
```

### 无 ROS 2 快速验证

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

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3.12+

## Build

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
marine-robotics-framework/
├── src/
├── docs/
├── scripts/       # optional project utilities
├── docker/        # optional reproducible environments
├── README.md
└── .gitignore
```

Large maps, experiment outputs, generated workspaces and private model assets stay outside this repository.
