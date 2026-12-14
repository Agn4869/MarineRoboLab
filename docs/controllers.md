# 独立开发控制器

控制器可以独立接受参考值、测量值和采样周期。只要能运行 Python 3.10+，就能用核心包进行标量跟踪实验。控制器不必提供奖励函数、训练代码或模型权重。

## 从已有控制器开始

在 MarineRoboLab 仓库根目录执行以下命令。示例从源码树读取现有的 [PIDController](../src/simulation/simulation/control/pid.py)，核心包保持独立。

```bash
python -m pip install -e .
python examples/pid_speed.py
```

[速度阶跃示例](../examples/pid_speed.py) 在一阶教学模型上比较两组积分增益。原有 PID 的 reset() 和 update(error, dt) 接口保持不变。ErrorController 在每回合开始时清空历史，再传入参考值减测量值及采样周期。试着修改积分增益、饱和限幅或采样周期，并观察稳态误差和控制量变化。修改周期时，仿真模型与控制器使用同一个 DT。

- [航向 PID 与 LOS / ALOS 路径跟踪](../src/simulation/examples/s175_path_following.py)
- [ArmsAUV 定深 PID](../src/simulation/simulation/control/depth_pid_armsauv.py) 与 [ADRC](../src/simulation/simulation/control/adrc_armsauv.py)
- [原数值仿真及运行说明](../src/simulation/README.md)

这些模块仍可按各自文档直接运行。数值仿真可能另需 NumPy 等依赖。

## 写自己的控制律

具体任务决定变量的单位、正方向与输出范围。下例使用有积分限幅的 PI 控制器，输出范围为 0 到 1。

```python
from marinerobolab import Feedback, run_controller

class PI:
    def reset(self, initial):
        self.integral = 0.0

    def update(self, feedback, dt):
        self.integral = max(-1, min(1, self.integral + feedback.error * dt))
        return max(0, min(1, feedback.error + 0.5 * self.integral))

class Plant:
    def reset(self):
        self.velocity = 0.0
        return Feedback(1.0, self.velocity)

    def step(self, command):
        self.velocity += 0.05 * (2 * command - self.velocity)
        return Feedback(1.0, self.velocity)

trial = run_controller(Plant(), PI(), dt=0.05, max_steps=300)
print(trial.reason, trial.samples[-1], trial.metrics())
```

控制器的 reset(initial) 可以从首次测量初始化观测器。Feedback.signals 可以提供俯仰角和角速度等附加反馈。Plant 在回合结束时填写 Feedback.reason。每个 Sample 记录施加指令后的时间、参考值、实测值和本步请求的指令。PolicyController 可把同一对象的 observation 转给无状态推理函数。

## 做公平比较

使用同一模型、采样周期、初值、目标和终止条件。若各回合长度不同，取最短步数 n，对每条记录调用 trial.metrics(n)。同时查看结束原因及完整曲线，避免提前失败的回合被误判为更好。

| 指标 | 解释 |
| --- | --- |
| rmse | 跟踪误差均方根，单位与测量值相同 |
| iae | 绝对误差的时间积分 |
| command_rms | 请求指令的均方根，不能直接换算为能耗 |
| command_variation | 相邻请求指令之差的绝对值之和，不计初始跳变 |

## 接入外部 AUV 案例

按照[任务安装指南](tasks.md)安装两个仓库后，执行以下命令即可比较 PD 和 ADRC。该案例使用 Torch 实现动力学，运行传统控制器无需训练。

```bash
marinerobolab benchmark MarineRoboLab-AUV-Depth-v0
```

其他任务也可通过 Task 的 benchmark 参数提供同类命令。任务自行定义测量和单位转换，核心框架不依赖具体的船型。
