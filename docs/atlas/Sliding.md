# 积分滑模 · Sliding

[返回实验总表](README.md) · [算法实现](../../src/marinerobolab/tasks/asv/path_following/advanced.py) · [运行入口](../../examples/atlas.py) · [逐种子数据](data/Sliding.json)

## 用了什么方法

把艏摇角速度误差 e 与受限积分相加形成滑模面 s。用 tanh(s/width) 平滑切换，保留线性误差项。

slope=0.22，switch=0.004，width=0.003。缩小 width 会让切换更陡，应同时看舵角变化。

## 怎么跑

按[安装说明](README.md#run)准备环境，在仓库根目录执行

```bash
python examples/atlas.py Sliding
```

打开 `runs/atlas/Sliding.csv` 查看逐步轨迹，或用同名 PNG 检查种子 42 与 PID 的对照。修改上方实现里的默认参数后重新运行，可用 `--output runs/second` 保留第一次结果。

## 效果如何

MiniASV 三自由度模型，90 秒，步长 0.1 秒。三组扰动下平均东向 RMSE 为 **0.24646 m**，对照 [PID](data/PID.json) 为 0.22762 m。全部采样点的最大绝对东向偏差为 0.437 m。

| 扰动种子 | RMSE (m) | 绝对误差积分 (m·s) | 舵角总变差 (rad) |
|---|---:|---:|---:|
| 42 | 0.24633 | 18.872 | 2.003 |
| 43 | 0.24494 | 18.703 | 1.995 |
| 44 | 0.24812 | 19.175 | 2.157 |
| 平均 | 0.24646 | 18.917 | 2.052 |

最大误差仍超过 0.4 m，平滑切换没有换来比 PID 更小的舵角总变差。未注入传感器噪声，不能据此判断抖振鲁棒性。

![Sliding 与 PID 的航线、误差和舵角](Sliding.png)
