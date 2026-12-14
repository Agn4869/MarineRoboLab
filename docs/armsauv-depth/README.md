# ArmsAUV 定深控制

比较不同参数下的深度误差和超调量。先用 PID 跑一次，再改变目标深度或切换到 ADRC。

[任务入口](../../src/armsauv_task/__init__.py) · [评测](../../src/armsauv_task/benchmark.py) · [参数搜索](../../src/armsauv_task/tune.py) · [原始闭环](../../src/simulation/simulation/diagnostics/depth_control_armsauv.py) · [回归测试](../../tests/test_armsauv_task.py)

## 调整 PID 参数

在仓库根目录运行 `python examples/depth.py`。直接编辑[这个示例](../../examples/depth.py)里的参数即可。已安装任务包时，自己的 Python 文件只需以下几行。

```python
from armsauv_task import run

result = run(kp=0.12, kd=0.5, derivative_filter_n=1)
print(result.rmse)
result.plot("depth.png")
```

`run()` 使用原始 PID 默认值。每次调用都会重建控制器和传感器，默认种子为 7。`result.plot()` 直接显示图像，`result.metrics` 提供超调、稳定时间等指标。想比较几个参数，直接写循环。

```python
for distance in (2, 3, 4):
    result = run("ADRC", depth_lookahead_m=distance, target_depth_m=3)
    print(distance, result.rmse, result.metrics["overshoot_m"])
```

两组结果叠图时请使用相同目标深度和相同噪声种子。

```python
from armsauv_task import run, plot

plot({"PID": run(), "ADRC": run("ADRC")}, "depth-compare.png")
```

## 安装并批量评测

从仓库根目录在同一个虚拟环境里安装三个本地项目。安装后可切换到任意工作目录。两个任务通过 Python entry points 注册，无需配置 PYTHONPATH、ROS 2 或 PyTorch。

```bash
python -m pip install . ./src/simulation ./src
marinerobolab list-envs
marinerobolab inspect ArmsAUV-Depth-v0
marinerobolab benchmark ArmsAUV-Depth-v0 --seeds 7 8 9 --output runs/depth
```

也可以在源码目录运行 `python examples/run_lab.py benchmark ArmsAUV-Depth-v0`。该任务使用本库的纵向模型，与独立插件 [MarineRoboLab-AUV-Depth-v0](../tasks.md) 的观测和执行器约定不同，权重不能直接互换。

## 先看控制效果，再看排名

深度向下为正，初始深度 0 m，目标 3 m。步长 0.05 s，持续 50 s。每个控制器收到带噪声的深度、俯仰角和俯仰角速度。评分使用每次积分后的真实深度。每个种子重新生成相同的传感器噪声序列。

| 控制器 | 平均 RMSE (m) | 最大超调 (m) | 稳定轮数 | 平均艉舵总变差 (rad) |
|---|---:|---:|---:|---:|
| PID | 1.3560 | 1.931 | 0/3 | 6.29 |
| ADRC | 1.5288 | 0.012 | 3/3 | 15.24 |
| ADRC-SMC | 1.5292 | 0.009 | 3/3 | 38.35 |
| ADRC-S | 1.5373 | 0.185 | 3/3 | 2.24 |

上表使用默认参数和种子 7、8、9。PID 更快接近目标，随后反复越过目标。只看全程 RMSE 会遗漏这一点。稳定时间取第一次进入目标 ±0.1 m 且至本轮结束始终留在带内的时刻，未达到时 JSON 记录为 null。这个定义不保证 50 s 之后的表现。

- `depth.png`、SVG 和 PDF 显示第一个种子的深度、俯仰、艉舵和观测器估计。
- `trajectory.csv` 逐步记录控制前的深度观测、本步指令和控制后的真实状态。
- `metrics.json` 保留配置、公共指标和逐轮 diagnostics。公共总变差以弧度计，累加相邻指令差的绝对值。旧诊断的 stern_total_variation_deg 用度数，额外计入从零到首个指令的变化。

## 搜索 PID 增益和微分滤波

```bash
python -m armsauv_task.tune --filters 0.5 1 2 5 --max-variation 15 --output runs/grid
marinerobolab benchmark ArmsAUV-Depth-v0 --seeds 81 82 83 --pid-kp 0.12 --pid-ki 0 --pid-kd 0.5 --pid-filter-n 1 --output runs/selected
```

固定 Ki=0，搜索 4 个 Kp、5 个 Kd 和 4 个滤波系数 N。微分项一阶滤波每步采用 dt × N 作为新样本权重。使用种子 20、21、22 筛选，要求每轮超调不超过 0.1 m、在 50 s 内稳定，且三轮平均艉舵总变差不超过 15 rad。在满足条件的候选中按平均 RMSE 选择。15 rad 是本次实验设置的对比条件。没有可行组合时程序报告错误。

三组独立验证噪声 81、82、83 未参与选参。[完整选择结果](selection.json) 中的最慢稳定时间在任一轮未稳定时记为空。运行目录另有 grid.csv，包含全部候选的筛选指标。

| 参数 (Kp, Kd, N) | 平均 RMSE (m) | 最大超调 (m) | 最慢稳定时间 (s) | 平均总变差 (rad) |
|---|---:|---:|---:|---:|
| 原默认 (0.12, 0.08, 5) | 1.3562 | 1.9311 | 未全部稳定 | 6.26 |
| 只搜索增益 (0.16, 1, 5) | 1.1373 | 0.0027 | 22.95 | 61.05 |
| 联合搜索 (0.12, 0.5, 1) | 1.0938 | 0.0026 | 12.65 | 6.89 |

中间一行通过 `python -m armsauv_task.tune --output runs/gains` 复现，固定 N=5 且不设总变差上限。两轮搜索的约束不同，不能把差异全部归因于滤波。下图比较原默认与联合搜索结果，使用种子 81。默认参数保持不变。这里仅验证了同一纵向模型、一个深度阶跃与三组噪声，尚未覆盖其他航速、模型失配或实艇。

![3 米定深与艉舵指令对照](comparison.png)

## 用自己的策略

```python
import marinerobolab as lab

env = lab.make("ArmsAUV-Depth-v0", seed=7, target_depth_m=3.0)
obs, info = env.reset()
obs, reward, terminated, truncated, info = env.step(0.0)
```

策略观测依次为带噪深度误差 (m)、俯仰角 (rad) 与俯仰角速度 (rad/s)。归一化动作 ±1 对应艉舵 ±20°，推进力 2.4 N，奖励为真实深度绝对误差的负值。第 1,000 步截断，需要重新 reset。对照控制器使用原有物理量接口，评测通过 benchmark_runs 复用公共统计与轨迹校验。
