# PPO 调节 PID 比例增益 · RL-PID

[返回实验总表](README.md) · [算法实现](../../src/marinerobolab/tasks/asv/path_following/policies.py) · [运行入口](../../examples/atlas.py) · [逐种子数据](data/RL-PID.json)

## 用了什么方法

PPO 每步给出动作 a，令 kp = 38 × (1 + 0.5a)。PID 保留积分和微分状态，生成舵角。

kp 范围 19–57，ki=3，kd=1。调整倍率时保持比例增益为正。

使用 Stable-Baselines3 2.7.1，CPU 训练 18,000 步，训练随机种子 7，扰动种子 1000–1019。评测冻结策略并关闭探索。仅训练一次。[观测、奖励与更新参数](README.md#rl)。

## 怎么跑

按[安装说明](README.md#run)准备环境，在仓库根目录执行

```bash
python examples/atlas.py RL-PID
```

打开 `runs/atlas/RL-PID.csv` 查看逐步轨迹，或用同名 PNG 检查种子 42 与 PID 的对照。修改上方实现里的默认参数后重新运行，可用 `--output runs/second` 保留第一次结果。

## 效果如何

MiniASV 三自由度模型，90 秒，步长 0.1 秒。三组扰动下平均东向 RMSE 为 **0.22815 m**，对照 [PID](data/PID.json) 为 0.22762 m。全部采样点的最大绝对东向偏差为 0.424 m。

| 扰动种子 | RMSE (m) | 绝对误差积分 (m·s) | 舵角总变差 (rad) |
|---|---:|---:|---:|
| 42 | 0.22646 | 17.333 | 1.931 |
| 43 | 0.22759 | 17.535 | 1.970 |
| 44 | 0.23039 | 17.526 | 2.039 |
| 平均 | 0.22815 | 17.465 | 1.980 |

与固定 PID 相比，平均误差和总变差都略有增加。单航线试验没有显示动态调节比例增益的优势。

![RL-PID 与 PID 的航线、误差和舵角](RL-PID.png)
