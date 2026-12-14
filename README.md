# ![MarineRoboLab](cover.svg)

**MarineRoboLab** · [MarineRoboSim](https://agn4869.github.io/MarineRoboLab/simulation.html) · [MarineRoboStudio](https://agn4869.github.io/MarineRoboLab/simulation.html#display) · [MarineRoboAssets](https://agn4869.github.io/MarineRoboLab/simulation.html#assets)

[**知识图谱**](https://agn4869.github.io/MarineRoboLab/research.html#map)　·　[运控演进](https://agn4869.github.io/MarineRoboLab/research.html#timeline)　·　[海况与扰动](https://agn4869.github.io/MarineRoboLab/research.html#sea)　·　[算法实验室](https://agn4869.github.io/MarineRoboLab/#lab)

从一次偏航开始，沿着图谱认识 32 个概念。也可以直接回放航迹，对照 PID 的误差和舵角。网页无需安装。[看案例方法](docs/sea-states.md) · [网页维护说明](docs/learning-site.md)

[仿真与通信](https://agn4869.github.io/MarineRoboLab/simulation.html) · [查看一帧 MQTT 状态](https://agn4869.github.io/MarineRoboLab/simulation.html?law=alos&frame=75&tab=packet) · [二维与三维显示](https://agn4869.github.io/MarineRoboLab/simulation.html#display) · [机器人资产](https://agn4869.github.io/MarineRoboLab/simulation.html#assets)

面向无人艇（USV）和水下机器人（AUV）的控制与仿真实验框架。你可以用同一条航线比较 PID、ADRC 和 MPC，也可以接入学习策略，检查跟踪精度和舵角变化。

**[18 项算法实验与报告](docs/atlas/README.md)** · 每项都提供方法说明、运行命令、实测曲线和局限。可从 [反步控制](docs/atlas/Backstepping.md)、[DeePC](docs/atlas/DeePC.md) 或 [MPPI](docs/atlas/MPPI.md) 开始。

**第一次运行** · 在仓库根目录执行 `python -m pip install numpy matplotlib`，然后选一个示例。修改示例里的 Python 参数，重新运行即可。

| 实验 | 运行命令 | 输出 |
|---|---|---|
| [无人艇航线跟踪](examples/course.py) | `python examples/course.py` | 两组 PID 的轨迹、误差与舵角对比图 `runs/course.png` |
| [从论文到仿真](docs/nomoto/README.md) | `python examples/paper_nomoto.py` | 解析解校验与同一 PID 换船对比图，见 `runs/nomoto/` |
| [水下机器人定深](examples/depth.py) | `python examples/depth.py` | 深度和艉舵曲线 `runs/depth.png` |

[目录地图](#map) · [运行与调参](#run) · [代码调用关系](#flow) · [其他示例](#demos) · [测试](#tests) · [ROS 2 与外部项目](#ecosystem)

<a id="map"></a>
## 1. 代码放在哪里

```text
MarineRoboLab/
├── examples/                  运行入口和配置样例
│   ├── run_lab.py             列出任务、运行评测、启动旧示例
│   ├── course.py / depth.py   直接改 Python 参数，运行并画图
│   ├── mini_benchmark.py      直接运行 MiniASV 评测
│   └── tuning.json            同场比较六组 PID 和 ADRC 参数
├── src/                       实际实现
│   ├── marinerobolab/         公共框架，负责注册任务、执行闭环和统计指标
│   ├── mini_asv_task/         MiniASV 任务，组合航线、控制器和训练流程
│   ├── armsauv_task/          水下机器人定深任务、PID 搜索和验证
│   ├── simulation/            数值模型、传感器、制导与通用控制算法
│   ├── learning/              模型预测与 MPC 实验
│   ├── rl/                    强化学习任务、TD3 训练器与策略评估
│   ├── operator_ui/           ROS 2 多船网页上位机
│   └── …                      消息接口、感知、编队和硬件适配
├── tests/                     自动检查框架接口与跨模块行为
├── viewer/                    S175 航迹离线回放
└── docs/                      开发指南、实验结果与跨仓库约定
```

**为什么同时有 `examples/` 和 `tests/`？** 以 PID 为例，运行 [速度阶跃示例](examples/pid_speed.py) 可以观察积分增益如何改变稳态误差。[控制器测试](tests/test_control.py) 会自动判断误差、采样时间和指标计算是否符合预期。两者调用同一套实现。

**为什么有两层 `simulation/`？** 外层 [src/simulation](src/simulation) 是 ROS 2 包目录，包含安装配置、示例和测试。内层 [simulation](src/simulation/simulation) 才是 Python 源码。其他 ROS 2 包也保留各自的 `test/` 和包级示例，方便单独构建和验证。

<a id="run"></a>
## 2. 跑一次，再改一个参数

以下命令在仓库根目录执行。建议使用 Python 3.12。前三种控制器只需 NumPy 和 Matplotlib，可以在没有 ROS 2、Gazebo 和 PyTorch 的环境中运行。

```bash
python -m pip install numpy matplotlib
python examples/mini_benchmark.py --output runs/base
python examples/mini_benchmark.py --set PID.kp=25 --output runs/kp25
```

第二次只改 PID 比例增益，默认值为 38。打开两个目录里的 `course.png` 对照轨迹、误差和舵角。再看 `metrics.json` 中每个方法的 `mean.rmse`（东向位置误差，米）和 `mean.command_variation`（舵角总变差，弧度）。`controllers.json` 保存实际使用的经典控制器参数，`trajectory.csv` 保存每一步的数据。

<details>
<summary>展开查看五种方法的实测曲线与多组调参命令</summary>

![MiniASV 航线、东向误差和舵角随时间变化](docs/mini-course/course.png)

上图包含两个学习方法。安装 PyTorch 后，加 `--learn` 会在 CPU 上训练 LSTM 和 TD3，再与三种经典控制器对照。

```bash
python -m pip install torch
python examples/mini_benchmark.py --learn --output runs/all
python examples/mini_benchmark.py --config examples/tuning.json --seeds 10 11 12 --output runs/tune
```

[参数表与复现实验](docs/tuning.md) · [五种控制器的评测结果](docs/mini-course/README.md) · [LSTM 预测误差与闭环误差](docs/mini-prediction.md)

</details>

<a id="flow"></a>
## 3. 运行 MiniASV 时，代码怎么走

下图展示批量评测的两个入口。单次实验由 [course.py 示例](examples/course.py) 直接调用 [run()](src/mini_asv_task/experiment.py)，跳过多轮汇总。公共框架负责反复执行“读取反馈、计算控制量、推进模型”，任务决定船型、航线、传感信息和控制方法。

```mermaid
flowchart TD
  A["examples/mini_benchmark.py"] --> B["mini_asv_task/benchmark.py<br/>组装实验、保存图表"]
  R["examples/run_lab.py<br/>通过任务名启动"] --> B
  B --> C["mini_asv_task/config.py<br/>读取参数，创建控制器工厂"]
  B --> D["marinerobolab/benchmark.py<br/>按方法和随机种子重复实验"]
  C --> D
  D --> E["marinerobolab/control.py<br/>每个采样周期执行一次闭环"]
  E --> F["mini_asv_task/methods.py<br/>计算并限制舵角"]
  F --> G["mini_asv_task/course.py<br/>施加扰动，调用数值模型"]
  G --> H["simulation/dynamics/mini_asv_3dof.py<br/>计算加速度"]
  H --> G
  G -->|下一步反馈| E
  classDef task fill:#d9f5e5,stroke:#90c5aa,color:#006b38
  classDef core fill:#e4efff,stroke:#abc6e9,color:#174b85
  class B,C,F,G task
  class D,E core
```

| 想改什么 | 先打开这里 |
|---|---|
| 只调参数，保留控制算法 | [tuning.json](examples/tuning.json) · [配置解析](src/mini_asv_task/config.py) |
| 改 MiniASV 的 PID、ADRC、MPC | [methods.py](src/mini_asv_task/methods.py) · [通用 PID 实现](src/simulation/simulation/control/pid.py) |
| 改航线、扰动、动作、观测或奖励 | [course.py](src/mini_asv_task/course.py) 中的 `Course` 和 `CourseEnv` |
| 改预测器或训练过程 | [prediction.py](src/mini_asv_task/prediction.py) · [td3.py](src/mini_asv_task/td3.py) · [底层 TD3](src/rl/marine_rl/algorithms/td3.py) |
| 改公共指标或排名 | [单次闭环与指标](src/marinerobolab/control.py) · [多轮汇总](src/marinerobolab/benchmark.py) |
| 改图表、CSV 或报告 | [单次实验与绘图](src/mini_asv_task/experiment.py) · [任务评测入口](src/mini_asv_task/benchmark.py) |
| 给自己的船写一个任务 | [注册表](src/marinerobolab/registry.py) · [MiniASV 注册示例](src/mini_asv_task/__init__.py) · [独立任务包指南](docs/tasks.md) |

<a id="demos"></a>
## 4. 其他示例从哪里启动

```bash
python examples/run_lab.py list-envs
python examples/run_lab.py list-demos
python examples/run_lab.py benchmark MiniASV-Course-v0 --output runs/mini
```

### 把任务装到命令行

上述源码入口会加载 MiniASV 和 ArmsAUV。希望在仓库以外运行时，在根目录安装核心、本地 simulation 包和离线任务插件。三个路径放在同一条安装命令里。

```bash
python -m pip install . ./src/simulation ./src
marinerobolab list-envs
marinerobolab inspect ArmsAUV-Depth-v0
marinerobolab benchmark ArmsAUV-Depth-v0 --output runs/depth
marinerobolab benchmark MiniASV-Course-v0 --set PID.kp=25 --output runs/course
```

[ArmsAUV 定深、超调和 PID 参数搜索](docs/armsauv-depth/README.md) · [任务插件清单](src/pyproject.toml) · [接入自己的任务](docs/tasks.md)

只安装 `pip install .` 时，核心依旧只依赖标准库，任务列表可以为空。上面的离线任务安装包含经典控制器。要在安装版运行 MiniASV 的 `--learn`，还需在仓库根目录执行 `python -m pip install torch ./src/rl`。

### 原有示例

`list-demos` 显示离线脚本。旧脚本保留自己的仿真循环和参数，统一入口通过子进程启动它们。

| 我想做的实验 | 在根目录执行 |
|---|---|
| [PID 速度阶跃](docs/controllers.md) | `python examples/run_lab.py demo pid_speed --ki 0 0.3 0.5` |
| [S175 航迹跟踪](src/simulation/examples/s175_path_following.py) | `python examples/run_lab.py demo s175_path_following --help` 查看可调参数 |
| [ArmsAUV 定深对照](src/simulation/examples/depth_control_comparison_armsauv.py) | `python examples/run_lab.py demo depth_control_comparison_armsauv --pid-kp 0.13 --adrc-lookahead 4` |
| [S175 的 LOS 与 ALOS 对照](viewer/compare.py) | `python viewer/compare.py --no-browser` 生成 `viewer/output/comparison.html` |
| [外部 AUV 定深任务](https://github.com/Agn4869/auv-rl-control-lab) | 按[安装说明](docs/tasks.md)接入，再运行 `marinerobolab inspect MarineRoboLab-AUV-Depth-v0` |

<a id="tests"></a>
## 5. 修改后怎么验证

```bash
python -m pip install pytest
python -m pytest -q tests/test_mini_config.py
python -m pytest -q tests
```

第一条测试命令检查参数是否生效、不同控制器是否共享状态、保存的配置能否重放，以及命令行能否生成报告。第二条运行根目录测试。未安装 PyTorch 时，相关可选测试会跳过。直接在根目录运行 `pytest` 还会收集各 ROS 2 包的测试，需要配好 ROS 2、ament 和生成的消息接口。

<details>
<summary>在 ROS 2 Jazzy 中复查消息接口、航点测试和各包代码风格</summary>

在干净的源码副本中使用下列 Bash 命令。可使用 `ros:jazzy-ros-base` 容器。请在各包内运行 ament 风格检查，避免扫描整个仓库或 pip 构建留下的 `build/lib` 副本。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/interfaces
source install/setup.bash
PYTHONPATH="$PWD/src/simulation:$PWD/src/perception:$PYTHONPATH" python3 -m pytest -q \
  src/perception/test/test_ros_messages.py \
  src/simulation/test/test_{legacy_waypoint_bridge,s175_waypoint_demo,mqtt_legacy_telemetry_reporter}.py
for package in simulation learning rl; do
  (cd "src/$package" && python3 -m pytest -q test/test_{copyright,flake8,pep257}.py) || break
done
```

三个包原有的版权测试均显式跳过。感知模块的离线标定测试还依赖 SciPy，可用 `python -m pip install scipy` 安装。

</details>

<a id="ecosystem"></a>
## 6. 什么时候需要 ROS 2 或其他仓库

本库保留小型参考模型，方便独立验证算法。需要实时多船状态与航点下发时，使用 [operator_ui](src/operator_ui/README.md)。需要扩展系统时，参阅 [消息接口](src/interfaces/README.md)、[感知](src/perception/README.md)、[编队](src/formation/README.md)、[硬件](src/hardware/README.md)、[预测控制](src/learning/README.md) 和 [强化学习](src/rl/README.md)。`autonomy`、`bringup` 目前只有规划说明。

<details>
<summary>ROS 2 Jazzy 构建步骤（Ubuntu 24.04，Python 3.12）</summary>

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

依赖已就绪时，可以用 `colcon build --symlink-install --packages-select simulation` 单独编译仿真包。[更多仿真示例](src/simulation/README.md)

</details>

| 项目 | 负责什么 |
|---|---|
| MarineRoboLab（本库） | 算法、任务、参考模型、评测和轻量二维回放 |
| [MarineRoboAssets](https://github.com/Agn4869/MarineRoboAssets) | [在线三维模型库](https://agn4869.github.io/MarineRoboAssets/)、物理资产、版本与授权来源 |
| [MarineRoboSim](https://github.com/Agn4869/MarineRoboSim) | PVS 和 Simulink 教学模型、外部 FMU 运行及通信接口 |
| [MarineRoboStudio](https://fmu.agncode.top/) | 在线近海试验区、三维交互和[场景图集](https://agn4869.github.io/MarineRoboLab/simulation.html#display)，源码私有 |

外部 FMU 替换和三维平台状态同步仍需联调。详见[四库协作与坐标约定](docs/integration.md)和 [v0.2 源码审计](docs/audit-v0.2.md)。
