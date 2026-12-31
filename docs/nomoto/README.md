# Nomoto 模型与航向控制

同一套 PID 参数换到另一条船上，响应会怎样变化？先用解析解检查模型，再比较闭环航迹。

在仓库根目录运行以下示例，无需下载论文或安装 ROS。

```bash
python -m pip install numpy matplotlib
python examples/paper_nomoto.py
```

[示例源码](../../examples/paper_nomoto.py) 先验证一阶 Nomoto 方程，再保持 PID、航线和扰动种子不变，替换船舶模型。改模型只需传一个 Python 对象。

```python
from marinerobolab.tasks.asv.path_following import Nomoto, plot, run

boat = Nomoto(K=0.105, T=4.0)
a = run("PID", model=boat, kp=38)
b = run("PID", model=boat, kp=25)
plot({"kp=38": a, "kp=25": b}, "runs/gains.png")
```

在仓库内可直接修改示例中的代码。在其他目录使用前，先在仓库根目录执行 `python -m pip install . ./src/simulation ./src`。

## 论文给了什么

Xu、Fossen 和 Guedes Soares（2021），[Uniformly Semiglobally Exponential Stability of Vector Field Guidance Law and Autopilot for Path-Following](https://www.fossen.biz/publications/2021%20Xu%20et%20al%20EJC.pdf)，作者版 PDF 第 11 页，式（20）。

```text
dψ/dt = r
T dr/dt + r = K δ + b₀
```

- 航向 ψ 和舵角 δ 用弧度，艏摇角速度 r 用 rad/s。论文中的有界偏置 b₀ 在这里取常数 `bias`，单位 rad/s。
- 论文用该式设计自动舵。第 16 页第 6 节的整船仿真使用 Esso Osaka 非线性三自由度模型。这里仅验证式（20），没有复现原文滑模控制器或整船曲线。
- **示例假设**为 T = 4 s、K = 0.105 s⁻¹、bias = 0。K/T 取近似 MiniASV 初始舵效的数值。论文没有给出这组参数。纵向速度固定为 2 m/s，横向速度为零，忽略转速指令。

## 先检查方程，再看闭环

从静止转艏状态施加 0.2 rad 恒定舵角，关闭扰动。解析解为
`r(t) = (K δ + bias) (1 − exp(−t/T))`。在 20 s 内，以 0.1 s 步长做前向欧拉积分，最大绝对误差为 9.76 × 10⁻⁵ rad/s。[自动测试](../../tests/test_course_models.py) 还检查了负舵角、非零初值与偏置，以及步长减半时角速度和航向误差是否减小。

![解析解和积分结果，下图放大误差](step.png)

闭环使用默认 PID、种子 42、90 s 和相同的艏摇角加速度扰动。两船速度不同，覆盖的弯道不同，不能用下表给控制器排名。要比较控制器，请固定模型后再换算法。

| 模型 | 终点北向坐标 | 东向位置 RMSE |
|---|---:|---:|
| MiniASV 三自由度 | 252.06 m | 0.2256 m |
| 一阶 Nomoto | 178.99 m | 0.0835 m |

![两种模型的轨迹、东向误差和舵角](course.png)

## 拿到下一篇 PDF 怎么做

可选工具 [paper_pages.py](../../examples/paper_pages.py) 依赖 Poppler（Ubuntu 软件包 `poppler-utils`）。页码从 PDF 首页开始计数。先搜关键词，再按命中页码导出原页图。

```bash
python examples/paper_pages.py xu.pdf --find Nomoto --find "Esso Osaka"
python examples/paper_pages.py xu.pdf --pages 11 16
```

本例对应文件 SHA256 为 `c0859324ea313d792c0c5df4e6320568712b2ab442fa06a09a118d6d5e782fe2`。工具将摘要、逐页文本和选定页的 PNG 存在本地 `runs/papers/<哈希前16位>/`。仅搜索文本层，扫描件需另做 OCR 或看原图。工具不执行 PDF 中的代码，也不自动把公式转成模型。

1. 对着原页图核对正负号、坐标系、单位、采样周期和初始条件。分开记录论文值和假设值。先找解析解、实验数据或可读的原图作为验证依据。
2. 参照 [Nomoto](../../src/marinerobolab/tasks/asv/path_following/nomoto.py) 实现 `acceleration(self, velocity, command)`。船体坐标取前、右、下，输入为 `[u, v, r]` 与 `command.rudder_angle_rad` 等指令，返回三个有限数 `[du/dt, dv/dt, dr/dt]`。任务负责积分和加扰动。含内部记忆、额外状态或不同执行器的模型需要单独适配。
3. 用 `run("PID", model=boat)` 或 `CourseEnv(model=boat)` 接入航线。物理 MPC 会反复调用同一模型预测候选舵角，模型内部不能推进状态。ADRC 的输入增益默认沿用 MiniASV 标称值，本例可显式传 `run("ADRC", model=boat, b0=boat.K/boat.T)`。这里的增益和论文式（20）的偏置是两个量。
