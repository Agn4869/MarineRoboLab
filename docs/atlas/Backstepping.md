# 动态面反步控制 · Backstepping

[返回实验总表](README.md) · [算法实现](../../src/marinerobolab/tasks/asv/path_following/advanced.py) · [运行入口](../../examples/atlas.py) · [逐种子数据](data/Backstepping.json)

## 用了什么方法

先把制导给出的受限航向误差转成虚拟角速度，用一阶滤波器求虚拟指令导数。内环叠加该导数、角速度反馈和航向误差耦合项。

gain=1.2，coupling=0.045，tau=0.6 s。增大 tau 可减缓虚拟指令变化。

## 怎么跑

按[安装说明](README.md#run)准备环境，在仓库根目录执行

```bash
python examples/atlas.py Backstepping
```

打开 `runs/atlas/Backstepping.csv` 查看逐步轨迹，或用同名 PNG 检查种子 42 与 PID 的对照。修改上方实现里的默认参数后重新运行，可用 `--output runs/second` 保留第一次结果。

## 效果如何

MiniASV 三自由度模型，90 秒，步长 0.1 秒。三组扰动下平均东向 RMSE 为 **0.17834 m**，对照 [PID](data/PID.json) 为 0.22762 m。全部采样点的最大绝对东向偏差为 0.319 m。

| 扰动种子 | RMSE (m) | 绝对误差积分 (m·s) | 舵角总变差 (rad) |
|---|---:|---:|---:|
| 42 | 0.17834 | 13.751 | 1.980 |
| 43 | 0.18082 | 14.043 | 1.972 |
| 44 | 0.17586 | 13.207 | 2.018 |
| 平均 | 0.17834 | 13.667 | 1.990 |

三个种子的误差均低于 PID，代价是平均舵角总变差略增。外环使用截断后的航向误差，这组曲线不能证明全局稳定性。

![Backstepping 与 PID 的航线、误差和舵角](Backstepping.png)
