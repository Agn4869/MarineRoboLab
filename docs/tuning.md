# 从示例到控制器调参

在源码仓库根目录运行，使用 Python 3.10+、NumPy 和 Matplotlib。训练或运行学习模型时另装 PyTorch。根目录 wheel 只发布 marinerobolab 核心。[离线任务插件](tasks.md)可单独安装。源码入口 run_lab.py 额外加载相邻包并在当前进程加载 MiniASV-Course-v0 和 ArmsAUV-Depth-v0。

| 需求 | 位置 |
|---|---|
| 看用法、复制一组参数、运行演示 | [examples](../examples) |
| 修改控制律、训练逻辑、环境或参数校验 | [src/marinerobolab/tasks/asv/path_following](../src/marinerobolab/tasks/asv/path_following) |
| 修改可供其他任务使用的框架接口 | [src/marinerobolab](../src/marinerobolab) |
| 检查参数生效、重复运行一致、任务注册和 CLI | [tests](../tests/test_mini_config.py) |
| 维护原有 ROS 包的局部算法和测试 | 例如 [simulation](../src/simulation) 内部的 simulation/ 和 test/ |

## 先跑，再调

```bash
python examples/run_lab.py list-envs
python examples/run_lab.py list-demos
python examples/run_lab.py benchmark MiniASV-Course-v0 --output runs/base
python examples/run_lab.py benchmark MiniASV-Course-v0 \
  --set PID.kp=25 --set ADRC.observer_bandwidth=2 --set MPC.horizon=8 \
  --output runs/manual
```

也可直接运行 `python examples/asv/path_following/benchmark_controllers.py`，支持相同评测参数。每次试验创建新的控制器，避免继承积分和观测器状态。修改参数后重新运行，各方法仍共用舵角和舵速约束。单次运行中参数保持固定。

| 名称 | 参数及默认值 | 含义 |
|---|---|---|
| PID | kp=38, ki=3, kd=1, integral_limit=0.02 | 角速度环增益及积分状态限幅 |
| ADRC | observer_bandwidth=4, control_bandwidth=1.1, b0=0.026258 | 两个带宽（每秒）及名义输入增益。步长 0.1 s 时要求观测器带宽在 (0, 20) 内 |
| MPC | horizon=5, candidates=11, move_weight=0.0002 | 预测步数、含零变化的奇数候选数、舵角增量惩罚 |

加 `--learn` 时，LSTM-MPC 使用名为 MPC 且类型为 MPC 的配置，若没有该项就使用默认值。TD3 训练参数由 [td3.py](../src/marinerobolab/tasks/asv/path_following/td3.py) 管理。两种学习方法的最终设置写在 metrics.json 内。不要用训练种子 1000–1015 评估 TD3。

## 同场比较多个参数组合

[配置示例](../examples/asv/path_following/controller_variants.json) 中每一项的名字是图例和报告的键，type 选择控制律。省略字段取默认值，--set 按名字覆盖单个字段。未知字段、非法数值和重复的 JSON 键会报错。

```bash
python examples/run_lab.py benchmark MiniASV-Course-v0 \
  --config examples/asv/path_following/controller_variants.json --seeds 10 11 12 --output runs/tune
python examples/run_lab.py benchmark MiniASV-Course-v0 \
  --config runs/tune/controllers.json --seeds 48 49 50 --output runs/check
```

controllers.json 保存解析后的经典控制器参数。复现同一实验时还要使用 metrics.json 中相同的种子、代码版本和学习模式。对照各目录的 course.png、metrics.json 和 trajectory.csv。只比较同一任务与工况下的值。

本次在 10–12 上比较六组设置。用保存的配置复跑，轨迹 CSV 逐字节相同。下表使用另外三组扰动 48–50，单位分别为米和弧度。其余参数不变。

| 方法 | 东向 RMSE | 舵角总变差 |
|---|---:|---:|
| PID kp=38 | 0.2297 | 1.896 |
| PID kp=25 | 0.2214 | 1.449 |
| PID kp=50 | 0.2374 | 2.306 |
| ADRC 观测器带宽 4 | 0.2683 | 3.137 |
| ADRC 观测器带宽 2 | 0.2677 | 1.547 |
| ADRC 观测器带宽 6 | 0.2684 | 7.025 |

低带宽在这组缓弯航线上减少了舵角变化，急转和模型失配仍需另测。默认值保留，便于对比早期结果。

## 用 Python 直接试控制器

在仓库根目录启动 `PYTHONPATH=src:src/simulation python`，Windows 可在 IDE 配置这两个源码目录。

```python
import marinerobolab as lab
from marinerobolab.tasks.asv.path_following import TASK_ID, TASK
from marinerobolab.tasks.asv.path_following.course import Course, DT, STEPS
from marinerobolab.tasks.asv.path_following.methods import RatePID, Rudder

if TASK_ID not in lab.list_tasks():
    lab.register_task(TASK_ID, TASK)
env = lab.make(TASK_ID, seed=48)  # 归一化动作，供策略使用
methods = {f"kp={k}": lambda k=k: Rudder(RatePID(kp=k)) for k in (25, 38)}
report = lab.benchmark(Course, methods, seeds=[48, 49, 50], dt=DT, steps=STEPS)
print(report["ranking"])
```

## 旧示例和测试

```bash
python examples/run_lab.py demo pid_speed --kp 1 --ki 0 0.3 0.5
python examples/run_lab.py demo s175_path_following --help
python examples/run_lab.py demo depth_control_comparison_armsauv \
  --pid-kp 0.13 --adrc-lookahead 4 --seed 7 --output-dir runs/depth
python -m pytest -q tests
```

速度 PID 示例使用公共 benchmark。ArmsAUV 深度环可以用 --pid-kp、--pid-ki、--pid-kd 调整 PID，--adrc-lookahead 为三个非线性 ADRC 变体的深度前视距离（米）。其参数体系与 MiniASV 角速度环不同。旧脚本通过子进程保留独立的参数和绘图流程。诊断、状态估计和二维回放不参与控制器排名。联网发送脚本不在离线 demo 列表中。完整 ROS 测试的环境要求见[审计记录](audit-v0.2.md)。
