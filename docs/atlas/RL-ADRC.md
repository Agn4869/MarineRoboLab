# PPO 调节 ADRC 带宽 · RL-ADRC

[返回实验总表](README.md) · [算法实现](../../src/marinerobolab/tasks/asv/path_following/policies.py) · [运行入口](../../examples/atlas.py) · [逐种子数据](data/RL-ADRC.json)

## 用了什么方法

保持 ESO 状态，每步令控制带宽为 1.1 × (1 + 0.5a)。策略只能调节带宽，舵角仍由 ADRC 生成。

控制带宽范围 0.55–1.65，观测带宽固定为 4。

使用 Stable-Baselines3 2.7.1，CPU 训练 18,000 步，训练随机种子 7，扰动种子 1000–1019。评测冻结策略并关闭探索。仅训练一次。[观测、奖励与更新参数](README.md#rl)。

## 怎么跑

按[安装说明](README.md#run)准备环境，在仓库根目录执行

```bash
python examples/atlas.py RL-ADRC
```

打开 `runs/atlas/RL-ADRC.csv` 查看逐步轨迹，或用同名 PNG 检查种子 42 与 PID 的对照。修改上方实现里的默认参数后重新运行，可用 `--output runs/second` 保留第一次结果。

## 效果如何

MiniASV 三自由度模型，90 秒，步长 0.1 秒。三组扰动下平均东向 RMSE 为 **0.27212 m**，对照 [ADRC](data/ADRC.json) 为 0.27260 m。全部采样点的最大绝对东向偏差为 0.477 m。

| 扰动种子 | RMSE (m) | 绝对误差积分 (m·s) | 舵角总变差 (rad) |
|---|---:|---:|---:|
| 42 | 0.27493 | 21.541 | 3.262 |
| 43 | 0.27209 | 21.107 | 3.267 |
| 44 | 0.26933 | 21.324 | 3.268 |
| 平均 | 0.27212 | 21.324 | 3.266 |

与固定 ADRC 相比平均误差改善不足 1 毫米，舵角总变差略升。训练随机性可能覆盖该差值。

![RL-ADRC 与 PID 的航线、误差和舵角](RL-ADRC.png)
