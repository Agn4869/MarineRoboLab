# 强化学习任务与评估

[MarineRoboLab](../../README.md) / [源码](../) / `rl`

`rl` 定义训练场景、观测、动作和奖励，并提供策略适配与离线评估。训练循环使用同步 Python 接口，无需启动 ROS 2 通信。船模和传统控制器来自 [simulation](../simulation/)。

命令示例假设仓库位于 `~/marine_ros2_ws`。若克隆到其他位置，请换成实际路径。

## 目录

```text
marine_rl/
├── common/                         # 场景、指标与课程
├── tasks/
│   ├── depth_actuator_control/     # RL 直接输出 ArmsAUV 艉舵动作
│   ├── depth_reference_planning/   # RL 输出深度参考率，PID 高频执行
│   └── cooperative_data_collection/# 多 AUV 高层数据采集规划
├── algorithms/                     # 最小 TD3 训练器与 PPO 配置契约
├── policies/                       # 确定性基线与后续策略适配
└── evaluation/                     # 通用 rollout 与小型可执行 demo
configs/
├── depth_actuator/
├── depth_reference/
└── cooperative_data_collection/
```

旧的 `tasks/depth_actuator`、`tasks/depth_reference` 和
`tasks/depth_common.py` 暂时只作为兼容入口；新代码使用上面的明确目录。

## 三类任务

```text
低层定深
state + target depth → policy → normalized stern action
                     → ArmsAUVCommand → longitudinal dynamics

高层定深
mission state → policy → depth-reference rate
              → DepthReference → PID → ArmsAUVCommand → dynamics

协同数据采集
team/task observation → policy → [depth rate, yaw rate, speed]
                      → 可注入的下层执行边界 → task transition
```

三个环境均采用 Gymnasium 风格但不依赖 Gymnasium：

```python
observation, info = environment.reset()
observation, reward, terminated, truncated, info = environment.step(action)
```

## AUV-RSControl demo

`cooperative_data_collection` 参考 IROS 2025 论文
[Never too Prim to Swim](https://arxiv.org/abs/2503.00527)及其开源仓库
[360ZMEM/AUV-RSControl-Code](https://github.com/360ZMEM/AUV-RSControl-Code)，保留了
首个可复用闭环所需的核心语义：

- 多 AUV 与随机传感节点；
- 每艇三维高层动作：深度变化率、艏向变化率、速度；
- 节点缓存与“价值减距离”目标选择；
- 航点、采集、碰撞、边界、深度净空和能耗奖励；
- 已服务节点、碰撞、越界、能耗和目标距离指标。

默认实现对应论文中的 `Ideal` 高层基线。可选 `pvs_remus100` 执行路径使用
`simulation/dynamics/remus100_pvs.py` 管理历史 PVS REMUS100 6DOF 状态和
`Ssurface_nref_nv` 下层控制器，并使用 `simulation` 中已整理的 JONSWAP 波致流与 USBL
观测接口。两条路径共享任务的观测宽度、动作、奖励和评估指标。
当前仍不声称复现论文训练曲线、抗扰性能或最终数值；视频、历史 checkpoint 和 LLM 调参
循环没有迁入工作区。

运行 demo：

```bash
ros2 run rl rl_rscontrol_demo --steps 120 --seed 7
```

源码环境也可以直接运行：

```bash
python3 -m marine_rl.evaluation.rscontrol_demo --steps 120 --seed 7
```

比较两条定深基线：

```bash
ros2 run rl rl_compare_depth
```

## 可选 GPU 训练环境

训练依赖放在工作区虚拟环境中，不加入 `simulation`。WSL 2 会通过 Windows NVIDIA
驱动使用显卡，不需要在 WSL 内再安装完整 CUDA Toolkit。Quadro P620 已验证可使用仍
支持 Pascal 的 PyTorch 2.6.0 CUDA 11.8 wheel：

```bash
cd ~/marine_ros2_ws
python3 -m venv --system-site-packages .venv
./.venv/bin/python -m pip install \
  torch==2.6.0+cu118 \
  --index-url https://download.pytorch.org/whl/cu118
```

先确认真实 CUDA 运算可用：

```bash
./.venv/bin/python -c \
  "import torch; x=torch.randn((1024,1024),device='cuda'); \
print(torch.__version__, torch.cuda.get_device_name(0), (x@x).mean().item())"
```

构建并加载工作区后，训练一个共享 TD3 策略：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
./.venv/bin/python -m marine_rl.train_rscontrol_td3 \
  --config src/rl/configs/cooperative_data_collection/td3.json \
  --output runs/rscontrol_td3 \
  --device cuda
```

加载 checkpoint 做确定性评估：

```bash
./.venv/bin/python -m marine_rl.evaluation.rscontrol_demo \
  --checkpoint runs/rscontrol_td3/latest.pt \
  --steps 120 \
  --seed 7
```

训练会额外写入 `training_curve.jsonl`。每行记录回合 seed、回合步数、累计环境步、replay
大小、TD3 更新次数、损失和任务指标，用于区分“生成了 checkpoint”和“真的发生了参数
更新”。

## PVS、S-surface 与扰动路径

REMUS100 适配器使用 [AUV-RSControl-Code 的 PVS](https://github.com/360ZMEM/AUV-RSControl-Code/tree/6e34cc29e698716651cfc36b3204c094fe995810/PVS) 提供的 S-surface 控制参数。标准 PythonVehicleSimulator 的同名模块缺少 `control`、`k_yaw` 和 `k_depth` 接口。建议单独使用训练虚拟环境，避免两个同名包互相覆盖。在 MarineRoboLab 根目录运行

```bash
git clone https://github.com/360ZMEM/AUV-RSControl-Code.git ../AUV-RSControl-Code
git -C ../AUV-RSControl-Code checkout 6e34cc29e698716651cfc36b3204c094fe995810
python -m pip install -e ../AUV-RSControl-Code/PVS
python -m pytest -q -rs src/simulation/test/test_rscontrol_environment_models.py
```

运行 REMUS100、S-surface、JONSWAP 和 USBL 组合配置：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
./.venv/bin/python -m marine_rl.train_rscontrol_td3 \
  --config src/rl/configs/cooperative_data_collection/td3_pvs.json \
  --output runs/td3_pvs_seed7 \
  --seed 7 \
  --device cuda
```

`td3_pvs.json` 使用 0.05 s 的 PVS 子步、`Ssurface_nref_nv`、固定 JONSWAP 相位和可重放
USBL 噪声。JONSWAP 只进入 REMUS100 海流输入，USBL 只改变策略观测；奖励、安全终止和
评估仍使用真实仿真位置。

4 GB 显存适合当前小型 MLP 与单机验证，不用于推断大型网络的训练能力。默认配置只
固定最小可复现实验入口；若随机预热频繁触发安全终止，应先检查场景和预热步数，不以
继续增加网络或算法掩盖任务问题。

## 运行依赖

```text
rl → simulation
```

- `simulation` 不导入 `rl`；
- PyTorch、Gymnasium、经验回放和 checkpoint 不进入 `simulation`；
- `algorithms/td3.py` 提供最小可测试训练器，`ppo.py` 仍只保留配置契约；
- PyTorch 是 `rl` 的可选训练依赖，基础 ROS 2 构建仍可在未安装 PyTorch 时导入；
- PVS 是 `rl` 训练环境的可选执行依赖，不进入 `simulation` 的安装依赖；
- 不复制历史仓库和训练产物，只迁移能形成测试与对照证据的任务语义；
- Ideal 与 PVS 路径必须使用相同 seed、任务配置和指标进行比较。
