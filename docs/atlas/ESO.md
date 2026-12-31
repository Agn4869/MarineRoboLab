# 线性扩张状态观测器补偿 · ESO

[返回实验总表](README.md) · [算法实现](../../src/marinerobolab/tasks/asv/path_following/advanced.py) · [运行入口](../../examples/atlas.py) · [逐种子数据](data/ESO.json)

## 用了什么方法

二阶 ESO 由实测角速度与估计值之差校正角速度和总扰动。用实测角速度做比例反馈，并减去扰动估计。标准 ADRC 使用观测角速度反馈。

observer_bandwidth=4，control_bandwidth=1.1，b0=0.026258。先固定控制带宽再改观测带宽。

## 怎么跑

按[安装说明](README.md#run)准备环境，在仓库根目录执行

```bash
python examples/atlas.py ESO
```

打开 `runs/atlas/ESO.csv` 查看逐步轨迹，或用同名 PNG 检查种子 42 与 PID 的对照。修改上方实现里的默认参数后重新运行，可用 `--output runs/second` 保留第一次结果。

## 效果如何

MiniASV 三自由度模型，90 秒，步长 0.1 秒。三组扰动下平均东向 RMSE 为 **0.27167 m**，对照 [ADRC](data/ADRC.json) 为 0.27260 m。全部采样点的最大绝对东向偏差为 0.479 m。

| 扰动种子 | RMSE (m) | 绝对误差积分 (m·s) | 舵角总变差 (rad) |
|---|---:|---:|---:|
| 42 | 0.27434 | 21.479 | 3.522 |
| 43 | 0.27135 | 21.038 | 3.539 |
| 44 | 0.26932 | 21.288 | 3.522 |
| 平均 | 0.27167 | 21.268 | 3.528 |

与线性 ADRC 相比，误差差距不足 1 毫米，舵角变化却更大。这里测量的是补偿闭环，未单独测量扰动估计精度。

![ESO 与 PID 的航线、误差和舵角](ESO.png)
