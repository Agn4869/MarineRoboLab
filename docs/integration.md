# MarineRoboLab 与船舶模型、三维仿真平台如何协作

[返回 MarineRoboLab 首页](../README.md) · [MarineRoboSim 船舶模型库](https://github.com/Agn4869/MarineRoboSim)

[在线查看 S175 状态与 MQTT 样例](https://agn4869.github.io/MarineRoboLab/simulation.html) · [复现离线编码](learning-site.md#s175)

ASV 路径跟踪有三个入口。[MarineRoboLab](../examples/asv/path_following/) 运行控制器对比，[MarineRoboSim](https://github.com/Agn4869/MarineRoboSim/blob/main/docs/asv/path_following.md) 独立运行离线航线并导出记录，[MarineRoboStudio](https://github.com/Agn4869/MarineRoboStudio/tree/main/examples/asv/harbor_navigation) 管理港池场景和评分。Studio 从 [MarineRoboAssets](https://github.com/Agn4869/MarineRoboAssets/tree/main/assets/vehicles/asv/asv_175) 取得显示和碰撞网格。只有主动运行 Sim 的 MiniASV 数值对照时，才需要本地 Lab 检出目录。

以“换一条船后，ALOS 还能否跟完同一条航线”为例。先在本库用 S175 跑出基准，再在模型库核对新船的输入输出。接入新模型后，复用相同航点、环境和评价方法。需要观察船体和场景时，再把同一份状态送给 MarineRoboStudio。

**目前能独立完成 S175 基准实验。** 外部 FMU 替换和 MarineRoboStudio 状态转发仍需适配与联调。下文把现有代码和接入建议分开列出。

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
  M["MarineRoboSim · 船舶模型"] -. 替换内置模型时需适配 .-> F
  F -. 状态转发待联调 .-> G["MarineRoboStudio · 三维仿真与展示"]
  A["MarineRoboAssets · 物理资产"] -. 参数与版本 .-> M
  A -. 网格与坐标 .-> G
  classDef marine fill:#d9f5e5,stroke:#a4cfb6,color:#006b38
  class P,C,S,V,R,U,M,G,A marine
```

实线表示已有的库内数据流。虚线表示计划接入的外部项目。离线验证和 ROS 2 监控可分别运行。

<a id="references"></a>
## 代码入口与引用方向

| 谁使用谁 | 可查阅的实现 | 现在的关系 |
| --- | --- | --- |
| 二维回放 → 闭环示例 | [compare.py](../viewer/compare.py) 调用 [simulate_path_following](../src/simulation/examples/s175_path_following.py) | 调用同一个 Python 示例两次，分别运行 LOS 和 ALOS，生成一个离线 HTML |
| 闭环示例 → 算法和内置模型 | [制导](../src/simulation/simulation/guidance)、[控制](../src/simulation/simulation/control)、[S175](../src/simulation/simulation/dynamics/s175_identified_3dof.py)、[积分器](../src/simulation/simulation/core/simulator_3dof.py) | 本库直接引用这些模块。更换制导律时保留同一模型和控制器 |
| ROS 2 上位机 ↔ ROS 2 节点 | [多船上位机说明](../src/operator_ui/README.md) | 通过 Odometry 读取状态，通过 Path 发布航线。离线 viewer 不参与此通信 |
| 外部 FMU ↔ 算法 | [运行器](https://github.com/Agn4869/MarineRoboSim/blob/main/python/usv_simulator/fmu_runner.py)、[状态与命令](https://github.com/Agn4869/MarineRoboSim/blob/main/python/usv_simulator/models.py)、[MQTT 桥](https://github.com/Agn4869/MarineRoboSim/blob/main/python/usv_simulator/mqtt_bridge.py) | 接口由模型库维护。S175 示例没有导入外部运行器，也没有订阅其 MQTT 状态 |
| MarineRoboStudio → 本库 | [二维航海图绘制代码](../src/operator_ui/web/js/operator.js) | 已有绘图代码改编关系。三维平台独立运行，尚未验证实时状态互通 |

离线示例无需并排克隆其他仓库。MarineRoboStudio 源码访问受限，团队成员可在该项目首页查阅各版本的后端说明。修改绘图逻辑时，分别检查两处实现，改编过的文件不会自动同步。

### 资产、模型和时钟由谁维护

[五张实景图](https://agn4869.github.io/MarineRoboLab/simulation.html#display) 截自 AgnSim，裁去控制面板后压缩为 WebP。[机器人资产目录](https://github.com/Agn4869/MarineRoboAssets/tree/main/assets/studio) 提供 9 个 OBJ 网格及其材质、来源与许可，网页截图和物理仿真结果需分别解读。

[MarineRoboAssets](https://github.com/Agn4869/MarineRoboAssets/blob/main/README.zh-CN.md) 维护可复用的物理描述，已有 CAD、URDF 和 MuJoCo 资产示例。复用前检查 [NOTICE](https://github.com/Agn4869/MarineRoboAssets/blob/main/NOTICE.md)。建议从一个有来源的船型开始，并按以下约定做联调。当前没有验证同一船型已贯穿四库。

1. 资产库发布带版本的几何、惯量、碰撞体、坐标原点和参数来源。模型库记录引用的资产版本、辨识参数、有效工况及 FMU 变量映射。运行器与具体模型文件分别核验。
2. MarineRoboLab 选择任务、控制器和仿真后端。记录任务版本、资产版本、模型校验和、随机种子、坐标系、单位和步长。经典控制与学习策略使用同一航线和评价方法。
3. 每次只选一个时钟和积分器。离线实验由本库推进，FMU 模式由运行器推进，Gazebo 物理模式由 Gazebo 推进。按仿真时间和序号对齐状态、动作与下一帧。显示端回放外部状态时禁用同一船体的本地动力学。
4. 先用直行、左右转和暂停恢复检查方向与时间，再核对二维与三维同一时间的轨迹。要宣称实船数字孪生，还需验证实测状态同步、延迟、失联和重连。

独立案例向框架注册任务或读取日志，核心包不反向依赖案例。首个 AUV 案例见[任务指南](tasks.md)。ASV 可从同输入的模型回放做起，再比较制导和控制。数据驱动预测器先用[独立实验](mini-prediction.md)验证。

### 新功能放在哪里

- **新算法**放在本库对应的算法目录。用闭环示例组合算法和模型，测试放在 [simulation/test](../src/simulation/test)。保留参考模型，方便没有 FMU 的开发者复现实验。
- **新船型和 FMU 变量映射**由模型库维护。本库接入时只在适配层转换状态、命令、时间和单位。制导律无需读取 MQTT 消息或导入 FMU 运行器。
- **新场景与三维交互**放在 MarineRoboStudio。二维回放只读取实验记录。若 MarineRoboStudio 展示外部仿真，同一艘船在同一时刻只采用一个后端给出的位姿，避免重复积分。

<a id="signals"></a>
## 数据和坐标约定

以下依据模型库 Python 实现与本库 S175 示例整理。它们描述各自现有的接口，接入时仍需编写转换代码。

| 数据 | 模型库 Python 侧 | 本库使用方式 |
| --- | --- | --- |
| 位置 | MQTT 桥把状态 x、y 分别按北、东米数处理，再相对配置原点发布经纬度 | S175 的 pose_ned 前两项是北、东，单位米。使用经纬度时先核对原点并转为局部坐标 |
| 航向与航迹向 | heading 来自 yaw_deg，course 来自 true_course_deg | 航向和航迹向分别保留。角度转弧度后再做坐标系转换 |
| 速度 | northSpeed、eastSpeed 是地理坐标轴分量 | velocity_frd 使用船体轴。对齐参考系后再比较纵向和横向速度 |
| 控制 | ControlCommand 使用百分比，范围为 −100 至 100 | S175 示例使用推进 PWM 微秒和舵角。需要按具体模型标定映射，不能直接复制数值 |
| 时间 | MQTT 消息头使用系统时间 | viewer 使用仿真秒数。接入时分别记录仿真时刻和接收时刻，以仿真时刻对齐数据 |

模型库 Python MQTT 桥默认订阅命令主题 `1234`、发布状态主题 `4321`，均可配置。先核对实际配置、字段和单位，再接入。ROS 2 的 Odometry 与 Path 需要单独转换。

### 用一个已知位置检查方向

船在原点以北 10 m、以东 3 m，船头朝北。NED 位姿为 `[10, 3, 0]`，转换到 ROS ENU 后应为 `[3, 10, π/2]`。直接复用 [frames.py](../src/simulation/simulation/core/frames.py) 的 `pose_ned_to_enu`。二维回放按东向右、北向上绘图。

<a id="checks"></a>
## 联调检查

1. **建立基准。** 在本库根目录运行 `python viewer/compare.py --no-browser`。打开 `viewer/output/comparison.html`，记录两组的完成状态、时间和横向误差 RMSE。保留各自的完整记录。
2. **独立检查模型。** 在模型库按其 README 准备本地 FMU。核对 FMI 版本、变量类型、单位和平台支持，单独试跑。模型文件需另行提供。
3. **替换动力学后端（待实现）。** 每一步读取状态、计算命令、转换命令、推进一次模型并记录下一状态。先用已知位置和朝向验证转换，再比较相同工况下的航迹。记录两个仓库的提交版本、模型版本、原点、步长和水流。
4. **验证三维展示（待联调）。** 先单向回放相同记录。比较起点、转弯点和终点的时刻、位置与朝向。若二维曲线正确而三维轨迹镜像，优先检查东、北轴顺序和航向正方向。
