<h1 align="center">MarineRoboLab</h1>

<p align="center">在同一条航线上比较控制器，观察无人艇如何跟踪目标、修正误差。</p>

<p align="center"><a href="https://agn4869.github.io/MarineRoboLab/#lab">在线实验</a>　 · 　<a href="https://agn4869.github.io/MarineRoboLab/handbook.html">理论学习</a>　 · 　<a href="DEVELOPMENT.md">开发指南</a></p>

[![MiniASV 的东向跟踪误差和舵角，蓝线和绿线分别对应比例增益 38 和 25](cover.svg)](examples/asv/path_following/compare_pid_gains.py)

[ASV 路径跟踪](examples/asv/path_following/) · [AUV 定深](examples/auv/depth_control/) · [Esso Osaka 船模辨识](examples/ship_maneuvering/esso_osaka/) · [跨仓接口](docs/integration.md)

## 第一个实验

在仓库根目录运行以下两条命令，即可比较两组 PID 参数。这个示例无需 ROS 2 或 Gazebo。

```bash
python -m pip install numpy matplotlib
python examples/asv/path_following/compare_pid_gains.py
```

打开 `runs/course.png`。在这次仿真中，比例增益从 38 调到 25 后，东向均方根误差从 **0.226 m** 降到 **0.217 m**，舵角总变差从 **1.91 rad** 降到 **1.48 rad**。改动 [course.py](examples/asv/path_following/compare_pid_gains.py) 里的两个数值，就能检验其他设置。

<a id="map"></a>
<a id="flow"></a>

## 代码结构

| 目录 | 用途 |
| --- | --- |
| [examples](examples/) | 运行实验，修改参数，生成图表 |
| [src/marinerobolab](src/marinerobolab/) | 注册任务，执行闭环，汇总评测指标 |
| [src/marinerobolab/tasks/asv/path_following](src/marinerobolab/tasks/asv/path_following/) | 定义航线、扰动和[控制器](src/marinerobolab/tasks/asv/path_following/methods.py) |
| [src/simulation](src/simulation/) | 提供船舶动力学、传感器和制导算法 |
| [tests](tests/) | 检查参数、控制器和评测结果是否符合预期 |

<a id="run"></a>
<a id="demos"></a>

## 继续探索

- **控制器开发**　[调整 PID 和 ADRC](docs/tuning.md) · [接入自定义任务](docs/tasks.md) · [查看调用关系](DEVELOPMENT.md#flow)
- **跨仓库案例**　[AUV 定深与 TD3 训练](docs/tasks.md#auv) · [LSTM 两种选舵方法](docs/atlas/LSTM-MPC.md#sequence)
- **仿真案例**　[水下机器人定深](docs/armsauv-depth/) · [Nomoto 操纵模型](docs/nomoto/) · [海流与波浪](docs/sea-states.md)
- **理论基础**　[船舶运动与控制交互课](https://agn4869.github.io/MarineRoboLab/handbook.html) · [知识图谱](https://agn4869.github.io/MarineRoboLab/research.html#map)
- **算法学习**　[18 项实验报告](docs/atlas/) · [运控演进](https://agn4869.github.io/MarineRoboLab/research.html#timeline) · [强化学习](src/rl/)

<a id="tests"></a>
<a id="ecosystem"></a>

[运行测试](DEVELOPMENT.md#tests) · [ROS 2 集成](DEVELOPMENT.md#ecosystem) · [网站维护](docs/learning-site.md)

---

船舶模型见 [MarineRoboSim](https://github.com/Agn4869/MarineRoboSim)，三维显示见 [MarineRoboStudio](https://agn4869.github.io/MarineRoboLab/simulation.html#display)，机器人模型见 [MarineRoboAssets](https://agn4869.github.io/MarineRoboAssets/)。[四个项目如何协作](docs/integration.md)
