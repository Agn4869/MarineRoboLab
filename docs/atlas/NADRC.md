# 非线性误差反馈 ADRC · NADRC

[返回实验总表](README.md) · [算法实现](../../src/marinerobolab/tasks/asv/path_following/advanced.py) · [运行入口](../../examples/atlas.py) · [逐种子数据](data/NADRC.json)

## 用了什么方法

沿用线性 ESO，将反馈换为归一化 fal 函数。阈值内保持线性，阈值外按带符号的分数次幂增长。

alpha=0.7，threshold=0.004 rad/s。alpha=1 可退回线性反馈。

## 怎么跑

按[安装说明](README.md#run)准备环境，在仓库根目录执行

```bash
python examples/atlas.py NADRC
```

打开 `runs/atlas/NADRC.csv` 查看逐步轨迹，或用同名 PNG 检查种子 42 与 PID 的对照。修改上方实现里的默认参数后重新运行，可用 `--output runs/second` 保留第一次结果。

## 效果如何

MiniASV 三自由度模型，90 秒，步长 0.1 秒。三组扰动下平均东向 RMSE 为 **0.27265 m**，对照 [ADRC](data/ADRC.json) 为 0.27260 m。全部采样点的最大绝对东向偏差为 0.480 m。

| 扰动种子 | RMSE (m) | 绝对误差积分 (m·s) | 舵角总变差 (rad) |
|---|---:|---:|---:|
| 42 | 0.27529 | 21.565 | 3.215 |
| 43 | 0.27221 | 21.116 | 3.214 |
| 44 | 0.27043 | 21.412 | 3.220 |
| 平均 | 0.27265 | 21.364 | 3.216 |

结果与线性 ADRC 几乎重合。当前任务不足以说明大误差区域的收益。本实现只改变反馈律，未引入非线性观测器。

![NADRC 与 PID 的航线、误差和舵角](NADRC.png)
