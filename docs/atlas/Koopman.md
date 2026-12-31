# Koopman MPC · Koopman

[返回实验总表](README.md) · [算法实现](../../src/marinerobolab/tasks/asv/path_following/data_mpc.py) · [运行入口](../../examples/atlas.py) · [逐种子数据](data/Koopman.json)

## 用了什么方法

用最小二乘拟合带控制的 EDMD。升维字典包含 v、r、v·abs(v)、r·abs(r)、vr 和常数，输入为 sin(δ)。在升维空间推进 5 步，对 11 个恒舵候选比较终端角速度和动作代价。

horizon=5，move_weight=0.0002。更换船型后需重新采集数据并检查字典。

以种子 17 生成 3000 步无扰动离线样本。转速指令固定 10，舵角为逐步随机信号和每 10 步保持信号的加权和，权重 0.45 和 0.55。采集未限制舵速，闭环测试限制舵速。

## 怎么跑

按[安装说明](README.md#run)准备环境，在仓库根目录执行

```bash
python examples/atlas.py Koopman
```

打开 `runs/atlas/Koopman.csv` 查看逐步轨迹，或用同名 PNG 检查种子 42 与 PID 的对照。修改上方实现里的默认参数后重新运行，可用 `--output runs/second` 保留第一次结果。

## 效果如何

MiniASV 三自由度模型，90 秒，步长 0.1 秒。三组扰动下平均东向 RMSE 为 **0.26615 m**，对照 [MPC](data/MPC.json) 为 0.26617 m。全部采样点的最大绝对东向偏差为 0.448 m。

| 扰动种子 | RMSE (m) | 绝对误差积分 (m·s) | 舵角总变差 (rad) |
|---|---:|---:|---:|
| 42 | 0.26720 | 20.922 | 1.666 |
| 43 | 0.26776 | 20.953 | 1.554 |
| 44 | 0.26349 | 20.502 | 1.561 |
| 平均 | 0.26615 | 20.792 | 1.594 |

平均误差与物理 MPC 相差不到 0.1 毫米。字典借用了已知动力学的非线性项，不能直接外推到未知船型。

![Koopman 与 PID 的航线、误差和舵角](Koopman.png)
