# 系统启动方案

[MarineRoboLab](../../README.md) / [源码](../) / `bringup`

此目录没有可执行的启动文件。下方列出计划组合的节点、参数和场景。现有启动方法见[二维上位机](../operator_ui/)和[单船仿真](../simulation/)。

```text
launch/
├── single_s175_sim.launch.py
├── multi_vessel_sim.launch.py
├── raspberry_pi_boat.launch.py
└── formation_demo.launch.py

config/       节点参数和场景配置
rviz/         RViz 显示配置
```

同一时刻必须只有一个权威状态源：内部仿真或真实硬件，不能同时驱动同一艘船的状态。
