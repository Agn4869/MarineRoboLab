# v0.3 开发版 · 同一条航线上比较五种控制器

[框架入口](../../src/marinerobolab/benchmark.py) · [航线与测量](../../src/mini_asv_task/course.py) · [经典控制与预测控制](../../src/mini_asv_task/methods.py) · [TD3 训练](../../src/mini_asv_task/td3.py)

在仓库根目录运行。核心包只使用标准库，下面的示例直接引用源码树中的 simulation 与 rl。

```bash
python -m pip install numpy matplotlib
python examples/mini_benchmark.py --output runs/classic

# 加入两个学习方法，再独立验证 TD3 平滑效果
python -m pip install torch
python examples/mini_benchmark.py --learn --output runs/all
python examples/mini_smoothing.py runs/all
```

默认对照 PID、ADRC、物理模型 MPC。加上 --learn 后训练一次 LSTM 和 TD3，再冻结参数。可用 --seeds 42 43 44 指定评测种子。不同实验请指定独立的输出目录。trajectory.csv 包含每一步的参考、位姿分量、控制量、角速度和扰动。course.png 画第一组种子，metrics.json 给出全部分项和排名。学习模式另存 td3.pt，供平滑实验使用。

## 90 秒航线实验

![种子 42 的平面轨迹、东向误差和舵角](course.png)

固定北向坐标 N 上的目标东向位置为 5(1−cos(N/35)) 米。初速 2 m/s，转速指令 10 rpm，前视 14 m，同一制导律带侧滑角补偿。共同使用 0.1 s 欧拉积分、±0.35 rad 舵角和每步 ±0.035 rad 变化限制。每个种子预生成正弦与高斯叠加的艏摇角加速度扰动，方法之间逐步重放。每轮 900 步，最终北向进度在 252.02–252.13 m 左右。

下表为 [42、43、44 三组结果](metrics.json)。按每轮东向位置误差 RMSE 的均值排序，± 为三组总体标准差。误差在每次积分后按实际北向位置计算，和最短垂线距离有区别。舵角总变差累加相邻实际指令的绝对差，首帧之前的动作不计。总变差用于观察抖动，无法直接代表能耗。

| 方法 | 东向 RMSE (m) | 舵角总变差 (rad) |
|---|---:|---:|
| PID | 0.2276 ± 0.0023 | 1.961 |
| TD3 | 0.2341 ± 0.0052 | 17.541 |
| MPC | 0.2662 ± 0.0019 | 1.561 |
| LSTM-MPC | 0.2675 ± 0.0018 | 1.556 |
| ADRC | 0.2726 ± 0.0020 | 3.242 |

PID 与一阶线性 ADRC 跟踪制导输出的角速度，ADRC 为本任务的二状态观测器实现。两种 MPC 对相同的 11 个恒舵角序列预测 5 步，比较终端角速度误差和舵角变化。物理模型不预知扰动。LSTM 沿用[八帧历史预测实验](../mini-prediction.md)，候选共用相同初始历史，只有执行的指令进入下一步。

TD3 复用 marine_rl，CPU 训练 16 回合共 14,400 步。观测为归一化的角速度误差、角速度、横向速度和上一实际舵角。奖励惩罚下一步角速度误差及请求动作相对上一实际动作的变化。训练环境种子 1000–1015，网络种子 7。三组评测共享一个策略。此次在 Python 3.12、NumPy 2.3.5、PyTorch 2.6 CPU 上运行。单一船型、固定调参和一次训练不能推断其他海况或实船表现。

## TD3 的舵角抖动

在[额外种子 45、46、47](smoothing.json) 上，使用同一策略，先对请求舵角做一阶低通，再执行统一限幅。时间常数 0.3 s，每步在上次实际舵角上加 25% 的请求差值。没有重新训练。

| 方法 | 东向 RMSE (m) | 舵角总变差 (rad) |
|---|---:|---:|
| PID | 0.22697 | 1.954 |
| TD3 | 0.23127 | 16.645 |
| TD3 + 低通 | 0.23154 | 3.456 |

平滑后总变差下降 79.2%，RMSE 增加约 0.28 mm。对急转弯的响应延迟尚未验证。

## 接入自己的控制器

已有控制器可[通过配置调参](../tuning.md)。新增控制律可在 src/mini_asv_task/benchmark.py 配置完成后给 methods 字典加一项，例如 `methods["MyRate"] = lambda: Rudder(MyRate())`。实现 reset() 与 update(signals, dt)，返回弧度制舵角。Rudder 统一处理限幅。若需要原始观测，可直接提供符合 [Controller 接口](../controllers.md) 的工厂，并在输出端调用 limited。

其他固定时长任务可用以下公共接口。每个方法和种子都创建新的模型与控制器，任务负责按种子固定外部输入。提前退出会中止排名，避免短轨迹获得虚假的低误差。可变终止时长的任务继续使用 run_controller 和公共时段指标。

```python
from marinerobolab import benchmark

report = benchmark(plant_factory, {"PID": pid_factory, "ADRC": adrc_factory},
                   seeds=[42, 43, 44], dt=0.1, steps=900)
print(report["ranking"])
```
