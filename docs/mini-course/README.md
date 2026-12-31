# MiniASV 航线跟踪

在相同航线和扰动下比较 PID、ADRC、MPC、LSTM 和 TD3。先检查跟踪误差，再比较舵角变化。

[框架入口](../../src/marinerobolab/benchmark.py) · [航线与测量](../../src/marinerobolab/tasks/asv/path_following/course.py) · [经典控制与预测控制](../../src/marinerobolab/tasks/asv/path_following/methods.py) · [TD3 训练](../../src/marinerobolab/tasks/asv/path_following/td3.py)

## 直接用 Python 调参数

从源码运行 [examples/asv/path_following/compare_pid_gains.py](../../examples/asv/path_following/compare_pid_gains.py)，或在仓库根目录执行一次 `python -m pip install . ./src/simulation ./src`，再从任意目录运行以下代码。

```python
from marinerobolab.tasks.asv.path_following import run, plot

a = run(kp=38)
b = run(kp=25)
print(a.rmse, b.rmse)
plot({"PID kp=38": a, "PID kp=25": b}, "course.png")
```

![两组 PID 同场比较](pid-gains.png)

默认种子 42，Kp 从 38 改为 25 后，本次东向 RMSE 从 0.2256 m 降至 0.2174 m。每次运行都会重新初始化控制器和扰动。叠图要求相同种子。单次实验只需 `run("ADRC", observer_bandwidth=2).plot()` 或 `run("MPC", horizon=8).plot()`。结果的 `metrics` 保存指标，`rows` 包含每步状态与动作。单次调用不会自动写文件或训练模型。

## 批量评测

在仓库根目录运行。核心包只使用标准库，下面的示例直接引用源码树中的 simulation 与 rl。

```bash
python -m pip install numpy matplotlib
python examples/asv/path_following/benchmark_controllers.py --output runs/classic

# 加入两个学习方法，再独立验证 TD3 平滑效果
python -m pip install torch
python examples/asv/path_following/benchmark_controllers.py --learn --output runs/all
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

把自己的控制器类传给 run。每次实验创建新实例，先调用 reset()，再每 0.1 秒调用 update()。返回值为弧度制舵角，任务统一限制舵角和变化速度。

```python
from marinerobolab.tasks.asv.path_following import run

class MyRate:
    def __init__(self, kp):
        self.kp = kp

    def reset(self):
        pass  # 纯比例控制没有历史状态

    def update(self, signals, dt):
        return self.kp * (signals["target_rate"] - signals["rate"])

result = run(MyRate, kp=25)
print(result.rmse)
```

可用信号见 [Course.feedback](../../src/marinerobolab/tasks/asv/path_following/course.py)。要让一组控制器按种子重复运行，参阅[批量参数对照](../tuning.md)。

其他固定时长任务可用以下公共接口。每个方法和种子都创建新的模型与控制器，任务负责按种子固定外部输入。提前退出会中止排名，避免短轨迹获得虚假的低误差。可变终止时长的任务继续使用 run_controller 和公共时段指标。

```python
from marinerobolab import benchmark

report = benchmark(plant_factory, {"PID": pid_factory, "ADRC": adrc_factory},
                   seeds=[42, 43, 44], dt=0.1, steps=900)
print(report["ranking"])
```
