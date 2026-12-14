# 自主航行模块规划

[MarineRoboLab](../../README.md) / [源码](../) / `autonomy`

此目录仅记录设计，尚未创建 ROS 2 包。现有制导与控制实现位于 [simulation](../simulation/)。计划中的 `autonomy` 只接收船舶状态和任务目标，供仿真与实船共用。

## 未来职责

```text
autonomy/
└── autonomy/
    ├── core/          坐标、角度、经纬度和公共状态
    ├── estimation/    状态估计
    ├── planning/      航点和路径规划
    ├── guidance/      LOS、ALOS 和路径跟踪制导
    ├── control/       航向/航速 PID
    └── nodes/         薄 ROS 2 包装节点
```

## 输入输出边界

```text
输入：估计船舶状态、路径或任务目标
输出：期望航向、期望速度、期望舵角或其他控制意图
```

`autonomy` 不得导入 `simulation` 或 `hardware`。仿真与实船通过相同状态和控制语义
调用这里的算法。

## 当前候选代码

以下代码目前仍位于 `simulation` 中，等单船接口稳定后再移动，不复制两份：

```text
simulation/core/frames.py
simulation/core/geodesy.py
simulation/planning/
simulation/guidance/
simulation/control/pid.py
```
