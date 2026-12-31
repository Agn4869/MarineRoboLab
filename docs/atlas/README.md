# 控制与规划算法实验

这里收录 18 项实验。每篇报告都列出运行方法、对照结果和适用范围。

[仓库主页](../../README.md) · [运行入口](../../examples/atlas.py) · [逐场景数据](data/) · [自动测试](../../tests/test_atlas.py)

想减少航迹误差，先看[反步法](Backstepping.md)。想从离线数据构造控制器，比较 [DeePC](DeePC.md) 和 [Koopman MPC](Koopman.md)。想知道强化学习为什么需要基线，可以并排看 [PPO 直接控舵](PPO.md) 和 [PPO 调 PID](RL-PID.md)。

<a id="run"></a>
## 运行与修改

在仓库根目录使用 Python 3.12。普通控制器、DeePC、Koopman 和二维规划只需 NumPy、Matplotlib。

```bash
python -m pip install numpy matplotlib
python examples/atlas.py DeePC
```

运行整套实验还需 PyTorch 和 Stable-Baselines3。下面列出本次使用的版本，PyTorch 使用 CPU。

```bash
python -m pip install numpy==2.3.5 matplotlib==3.10.8 torch==2.6.0 stable-baselines3==2.7.1 gymnasium==1.2.3
python examples/atlas.py all
```

结果写入 `runs/atlas/`，包括逐步 CSV、指标 JSON、PNG 和本地训练的策略 ZIP。重复运行会覆盖同名结果。可指定 `--output runs/second`，或执行 `python examples/atlas.py TD3 --reuse` 复用自己训练的可信权重。仓库保留报告、图和指标，训练权重与逐步轨迹由命令重新生成。不同平台和依赖版本可能带来训练差异。

想直接调参数，在 [course.py](../../examples/asv/path_following/compare_pid_gains.py) 的 `activate()` 后使用以下代码。

```python
from marinerobolab.tasks.asv.path_following import run, plot
from marinerobolab.tasks.asv.path_following.advanced import Backstepping

trials = {f"gain={k}": run(Backstepping, gain=k) for k in (0.8, 1.2)}
plot(trials, "runs/gains.png")
```

## 航线跟踪 · 16 项实验与 3 个基线

MiniASV 三自由度模型，初速 2 m/s，固定转速指令 10。参考曲线为 E = 5(1 − cos(N/35))，单位米。每次 900 步，每步 0.1 s，最大舵角 0.35 rad，每步最大变化 0.035 rad。每个方法都在 42、43、44 三组相同的艏摇角加速度扰动下测试。先按每条轨迹计算东向误差均方根和相邻舵角变化绝对值之和，再对三次结果取平均。报告图统一展示种子 42。

**反步法的平均 RMSE 比 PID 低 21.7%，舵角总变差增加约 1.5%。** 本次没有跨船型测试、参数寻优或统计显著性检验。PPO 的低舵角变化伴随严重偏航，应结合轨迹判断。

| 点击方法查看报告 | 东向 RMSE (m) | 舵角总变差 (rad) |
|---|---:|---:|
| [PID 基线](data/PID.json) | 0.22762 | 1.961 |
| [ADRC 基线](data/ADRC.json) | 0.27260 | 3.242 |
| [MPC 基线](data/MPC.json) | 0.26617 | 1.561 |
| [积分滑模](Sliding.md) | 0.24646 | 2.052 |
| [动态面反步控制](Backstepping.md) | 0.17834 | 1.990 |
| [在线自适应控制](Adaptive.md) | 0.26665 | 2.036 |
| [线性扩张状态观测器补偿](ESO.md) | 0.27167 | 3.528 |
| [逆模型扰动观测器](DOB.md) | 0.27213 | 4.070 |
| [非线性误差反馈 ADRC](NADRC.md) | 0.27265 | 3.216 |
| [正则化数据驱动预测控制](DeePC.md) | 0.26510 | 2.467 |
| [Koopman MPC](Koopman.md) | 0.26615 | 1.594 |
| [LSTM 预测控制](LSTM-MPC.md) | 0.26752 | 1.556 |
| [确定性策略梯度](DDPG.md) | 1.93662 | 12.269 |
| [双延迟确定性策略梯度](TD3.md) | 3.50507 | 23.214 |
| [软演员评论家](SAC.md) | 10.45035 | 22.891 |
| [近端策略优化](PPO.md) | 95.39535 | 0.385 |
| [PPO 调节 PID 比例增益](RL-PID.md) | 0.22815 | 1.980 |
| [PPO 调节 ADRC 带宽](RL-ADRC.md) | 0.27212 | 3.266 |
| [PPO 残差控制](Residual.md) | 0.23512 | 1.968 |

![反步法与 PID 的对比](Backstepping.png)

<a id="rl"></a>
### 强化学习如何比较

[策略适配与训练代码](../../src/marinerobolab/tasks/asv/path_following/policies.py) 使用 Stable-Baselines3。四个直接控舵策略和三个混合策略各训练 18,000 步，使用同一个网络随机种子 7 和训练扰动编号 1000–1019。三组评测共用一次训练的策略，只反映扰动变化，无法估计不同训练初始化的波动。

- 观测为归一化的角速度误差、艏摇角速度、横荡速度和上一步实际舵角。策略不直接观察位置或完整航线。
- 每步奖励为 `−|东向误差| − |角速度误差|/0.035 − 0.02 × |实际舵角增量|/0.035`，按步进后的状态计算。混合策略分别改变 PID 增益、ADRC 带宽或附加舵角。
- 两层隐藏层各 64 个单元，学习率 0.0005。DDPG、TD3、SAC 预热 900 步，每 4 步更新 2 次，批量 128。PPO 每 450 步训练 5 轮，批量 90。同样的环境步数不代表相同的梯度更新次数。
- 直接控舵的四组策略都未达到 PID 的精度。下一轮可先固定评测场景，改变训练随机种子与预算，记录验证误差随训练步数的变化。当前结果不适合实船使用。

## 二维规划 · 2 项实验

固定起终点，20 个独立场景，场景编号 500–519。障碍圆心北向 14–26 m、东向 −3 至 3 m，半径 2–4 m。净距按每条连续线段到圆边界的最小距离计算。以下为几何路径结果，未连接航迹跟踪器。

| 方法 | 成功 | 碰撞 | 平均长度 (m) | 各场景最小净距的均值 (m) |
|---|---:|---:|---:|---:|
| [MPPI](MPPI.md) | 20/20 | 0 | 41.213 | 1.095 |
| [模仿学习路径规划](LearnedPath.md) | 20/20 | 0 | 40.273 | 0.784 |

![MPPI 前四个场景](MPPI.png)
