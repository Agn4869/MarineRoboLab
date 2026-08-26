# Marine Robotics Framework

ROS 2 Jazzy framework for marine robots, covering simulation, control, perception, navigation, multi-vehicle coordination, learning and operator tools.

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
