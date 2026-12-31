# 在线自适应控制 · Adaptive

[返回实验总表](README.md) · [算法实现](../../src/marinerobolab/tasks/asv/path_following/advanced.py) · [运行入口](../../examples/atlas.py) · [逐种子数据](data/Adaptive.json)

## 用了什么方法

将转艏动态近似为 ṙ = a r + b δ。用 −γ r e 更新 a 的估计，投影到 ±0.6，再抵消估计漂移。

gamma=1400，gain=1.25。调整 gamma 时观察误差与舵角是否一起增大。

## 怎么跑

按[安装说明](README.md#run)准备环境，在仓库根目录执行

```bash
python examples/atlas.py Adaptive
```

打开 `runs/atlas/Adaptive.csv` 查看逐步轨迹，或用同名 PNG 检查种子 42 与 PID 的对照。修改上方实现里的默认参数后重新运行，可用 `--output runs/second` 保留第一次结果。

## 效果如何

MiniASV 三自由度模型，90 秒，步长 0.1 秒。三组扰动下平均东向 RMSE 为 **0.26665 m**，对照 [PID](data/PID.json) 为 0.22762 m。全部采样点的最大绝对东向偏差为 0.452 m。

| 扰动种子 | RMSE (m) | 绝对误差积分 (m·s) | 舵角总变差 (rad) |
|---|---:|---:|---:|
| 42 | 0.26867 | 20.909 | 2.028 |
| 43 | 0.26563 | 20.710 | 2.004 |
| 44 | 0.26567 | 20.635 | 2.076 |
| 平均 | 0.26665 | 20.751 | 2.036 |

常规航线下误差高于 PID。当前实验没有改变船体参数，不能据此判断载荷突变时的自适应能力，也没有验证参数收敛。

![Adaptive 与 PID 的航线、误差和舵角](Adaptive.png)
