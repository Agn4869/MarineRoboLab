# 传统控制、学习控制与强化学习共存决策

## 结论

框架保留多条可比较路线，但只共享状态、参考量和船型命令等稳定边界，不把所有算法
强制塞进同一个函数签名：

```text
传统路径跟踪
Waypoints → LOS/ALOS → desired heading/speed
          → PID / pole-placement PID / integral SMC
          → vessel-specific actuator command

智能路径跟踪
Path or local reference + estimated state
          → MPC
          → vessel-specific actuator command
          └── repeatedly calls an acceleration predictor

低层强化学习定深
depth state + target depth
          → RL policy
          → ArmsAUV stern command

高层强化学习定深
mission state + target depth
          → RL policy
          → depth-reference rate
          → DepthReference → PID → ArmsAUV stern command

高层强化学习协同任务
team state + sensor-node state
          → RL policy
          → depth-rate / yaw-rate / speed references
          → lower-level controller or Ideal reference executor
```

当前只保留四个明确契约：

```text
平面预测模型：velocity + vessel command → [u_dot, v_dot, r_dot]
纵向定深模型：longitudinal state + ArmsAUVCommand → next state
分层定深控制：DepthReference → PID → ArmsAUVCommand
协同任务规划：team observation → high-level motion references
```

平面 3DOF 和 ArmsAUV 纵向模型不强行共享同一个基类。只有出现第二个真实调用方并且
签名已经稳定后，才提取更通用的接口。

## 目录边界

| 位置 | 内容 | 当前状态 |
| --- | --- | --- |
| `simulation/control/pid.py` | 通用固定步长 PID | 已有基线 |
| `simulation/control/pole_placement.py` | 极点配置 PID | 已有实现 |
| `simulation/control/integral_smc.py` | 积分滑模航向控制 | 已有实现 |
| `simulation/control/dynamic_positioning.py` | 全驱动船舶 DP | 已有实现 |
| `simulation/control/otter_allocation.py` | 双推进器控制分配 | 已有基线 |
| `simulation/control/command_levels.py` | `DepthReference` 等控制层级契约 | 已有基线 |
| `simulation/control/depth_pid_armsauv.py` | ArmsAUV 有界深度 PID | 已有基线 |
| `simulation/control/adrc_armsauv.py` | ArmsAUV TD、ESO、NLSEF 定深 ADRC | 已完成第一版 |
| `simulation/dynamics/armsauv_longitudinal.py` | 定深用纵向动力学 | 已有基线 |
| `simulation/dynamics/remus100_pvs.py` | 可选 PVS REMUS100 6DOF 状态与控制适配 | 已接入 S-surface |
| `learning/prediction/` | 参数、MLP、PINN 加速度预测器 | 参数分支已迁移 |
| `learning/control/` | MPC 等依赖预测模型的控制器 | shooting MPC 已迁移 |
| `rl/marine_rl/tasks/depth_actuator_control/` | RL 直接输出艉舵命令 | 已有同步环境 |
| `rl/marine_rl/tasks/depth_reference_planning/` | RL 输出参考，PID 执行 | 已有多速率环境 |
| `rl/marine_rl/tasks/cooperative_data_collection/` | 多 AUV 高层数据采集 | 已有 Ideal 基线 |
| `rl/marine_rl/algorithms/td3.py` | 可选 PyTorch 的最小 TD3 | 已有训练、保存和加载闭环 |

## 使用边界

- S175 是欠驱动舵桨船，不能直接使用要求 `[X, Y, N]` 三方向独立执行器的 DP。
- Otter 双推进器可以使用控制分配，但没有直接横向推进器时也不是完整 DP 平台。
- 极点配置 PID 与积分 SMC 适合做航向控制器，与普通 PID 并列比较。
- MPC 可以绕过 LOS+航向 PID，直接从局部路径参考计算舵角；也可以只接收上层生成的
  局部参考。两种模式必须在示例名称和日志中明确区分。
- 参数模型、完整 PINN 和真实 S175 都必须分别报告，不能都简称为“S175 模型”。
- ArmsAUV 纵向模型锁定横向、横滚和艏摇自由度，不能称为完整通用 6DOF 模型。
- 低层 RL 可以绕过 PID，但必须输出船型专用命令，不能让 `simulation` 依赖策略代码。
- 高层 RL 的一次决策包含多个 PID/仿真子步；不能让高层策略按每个动力学步直接操舵。
- AUV-RSControl 数据采集任务当前使用论文中的 Ideal 执行层来固定任务语义；没有接入
  REMUS100 6DOF 与 S-surface 前，不报告论文级抗扰或控制性能结论。
- 训练循环直接调用纯 Python 同步接口，ROS 2 只用于部署、联调和可视化。

## ArmsAUV 控制算法迁移顺序

| 优先级 | 旧算法 | 处理方式 |
| --- | --- | --- |
| A | 深度 PID | 已作为简单闭环基线 |
| A | 深度/纵倾 ADRC | 已提取 TD、ESO、NLSEF，并接收仿真传感器观测 |
| B | ADRC-S、ADRC-SMC | 复用同一 TD/ESO，待标准 ADRC 回归稳定后添加 |
| B | 双环 LQR | 复用深度制导和 ESO 扰动估计，需先核对增益来源 |
| C | Single/Double STSMC | 依赖 `u/w`、水动力系数和微分质量，模型校准后迁移 |
| C | MFAC | 依赖舵角增量与在线伪偏导估计，需要独立激励和鲁棒性测试 |
| 暂停 | 旧纵向 MPC | 历史 `pitchMPCController()` 只是固定舵角，不作为 MPC 迁移 |

第一版 ADRC 的公开接口全部使用 SI 单位。为了先验证历史行为，非线性核心内部保留旧
控制器的度制调参值；完成日志回放后，再决定是否统一改成弧度并重新整定。

## KISS 约束

1. 不因为算法名字不同而拆 ROS 2 包；TD3、PPO 等训练器属于同一个 `rl` 包。
2. 不在只有一个实现时设计抽象工厂、插件注册表或通用船舶基类。
3. 不把 PyTorch、Gymnasium、经验回放或 checkpoint 依赖放进 `simulation`。
4. 不复制历史工程；只迁移经过理解、简化和测试的模型、任务语义与指标。
5. 不让配置字段无限增长；只有实际对照实验使用的参数才进入正式配置。
6. 不先写 ROS 节点再补数学测试；模型、控制器和环境必须先能离线运行。
7. 不用一个聚合分数隐藏失败；定深分别报告到达、过冲、保持和安全终止，协同采集
   分别报告服务节点、碰撞、越界、能耗和目标距离。

## 本轮停点

当前已经停在一个可运行但刻意收敛的边界：

- `simulation` 已有 ArmsAUV 纵向模型、深度参考和 PID 基线；
- `rl` 已有低层直接操舵和高层参考生成两类同步环境；
- `rl` 已有 AUV-RSControl 数据采集任务的 Ideal 高层闭环和确定性基线；
- `rl` 已有一个共享策略的最小 TD3 训练器、经验回放、checkpoint 和离线评估入口；
- `simulation/dynamics` 已有可选 PVS REMUS100 6DOF 模型适配，调用历史 fork 的
  `Ssurface_nref_nv`；`rl` 只编排多艇参考，并可注入固定相位 JONSWAP 流场和可重放
  USBL 观测；
- PPO 仍只有配置契约，尚未迁移历史 checkpoint、Gazebo 适配器和 LLM 调参循环；
- 尚未增加 RL ROS 2 推理节点。

协同数据采集任务的语义来源是论文
[Never too Prim to Swim](https://arxiv.org/abs/2503.00527)与
[AUV-RSControl-Code](https://github.com/360ZMEM/AUV-RSControl-Code)。当前代码是按本框架
边界重新实现的最小版本，不直接复制其 PVS、训练产物或可视化目录。

下一步只做能形成闭环证据的工作：使用相同 seed 分别运行 Ideal、PVS、PVS+JONSWAP
和 PVS+JONSWAP+USBL，并比较训练曲线、有效经验量、参数更新次数和安全终止。当前 PVS
随机预热会频繁触发边界，专用配置已把预热固定为 128 个高层决策步。没有多 seed 对照
结果前不继续增加 PPO、船型或部署层。
