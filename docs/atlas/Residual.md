# PPO 残差控制 · Residual

[返回实验总表](README.md) · [算法实现](../../src/marinerobolab/tasks/asv/path_following/policies.py) · [运行入口](../../examples/atlas.py) · [逐种子数据](data/Residual.json)

## 用了什么方法

保留 PID 原始三项，PPO 学习附加舵角。将 PID 输出与 0.06a 相加，再统一限制幅值和变化率。

残差上限 0.06 rad。调到 0 可退回原始 PID。

使用 Stable-Baselines3 2.7.1，CPU 训练 18,000 步，训练随机种子 7，扰动种子 1000–1019。评测冻结策略并关闭探索。仅训练一次。[观测、奖励与更新参数](README.md#rl)。

## 怎么跑

按[安装说明](README.md#run)准备环境，在仓库根目录执行

```bash
python examples/atlas.py Residual
```

打开 `runs/atlas/Residual.csv` 查看逐步轨迹，或用同名 PNG 检查种子 42 与 PID 的对照。修改上方实现里的默认参数后重新运行，可用 `--output runs/second` 保留第一次结果。

## 效果如何

MiniASV 三自由度模型，90 秒，步长 0.1 秒。三组扰动下平均东向 RMSE 为 **0.23512 m**，对照 [PID](data/PID.json) 为 0.22762 m。全部采样点的最大绝对东向偏差为 0.435 m。

| 扰动种子 | RMSE (m) | 绝对误差积分 (m·s) | 舵角总变差 (rad) |
|---|---:|---:|---:|
| 42 | 0.23320 | 17.889 | 1.921 |
| 43 | 0.23390 | 18.039 | 1.963 |
| 44 | 0.23827 | 18.204 | 2.021 |
| 平均 | 0.23512 | 18.044 | 1.968 |

相对 PID，平均误差增加约 7.5 毫米，舵角总变差也略高。当前残差没有带来收益。

![Residual 与 PID 的航线、误差和舵角](Residual.png)
