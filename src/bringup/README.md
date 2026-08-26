# bringup：系统组合与启动

> 当前状态：占位目录。节点和接口稳定后再创建 ROS 2 包。

`bringup` 只负责把已有模块组合成可运行场景，不编写动力学、控制或传感器算法。

未来包含：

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
