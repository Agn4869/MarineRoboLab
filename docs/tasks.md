# 从独立仓库接入 MarineRoboLab

框架只依赖 Python 3.10+ 标准库。任务包自行管理动力学、训练器和仿真依赖。安装时请使用同一个 Python 环境。下面的命令从两个仓库所在的父目录运行，使用支持任务注册的版本。

## 本库的离线任务

在 MarineRoboLab 根目录执行 `python -m pip install . ./src/simulation ./src`。用 `marinerobolab list-envs` 查看 [MiniASV-Course-v0](mini-course/README.md) 和 [ArmsAUV-Depth-v0](armsauv-depth/README.md)。这两个任务提供 inspect、benchmark 和 Python make 接口。仅安装核心不会自动安装离线插件。

<a id="auv"></a>
## 外部案例 · AUV 定深

```bash
git clone https://github.com/Agn4869/MarineRoboLab.git
git clone https://github.com/Agn4869/auv-rl-control-lab.git
python -m pip install -e ./MarineRoboLab -e ./auv-rl-control-lab
marinerobolab list-envs
python auv-rl-control-lab/examples/marinerobolab_depth.py
```

只安装主框架时，任务列表为空。安装案例后应出现 `MarineRoboLab-AUV-Depth-v0`。示例使用 PD 策略，目标深度 3 m，执行成功时输出 `success=True`。不需要 ROS 2 或 Gazebo。可提前安装适合机器的 Torch 版本。

### 训练并读取权重

```bash
marinerobolab train MarineRoboLab-AUV-Depth-v0 --output_dir runs/auv-td3
marinerobolab play MarineRoboLab-AUV-Depth-v0 --run runs/auv-td3 --output_dir runs/auv-play
```

本任务训练调用案例自带的向量化 TD3，默认使用 CPU、8 个并行环境和 4096 个环境步。play 从同一目录读取 train_summary.json 的环境配置与最终 actor，生成 trajectory.csv、summary.json 和回放图。只加载自己信任的权重。重复实验时为每次运行指定独立目录。

检查 summary.json 中的 `episodes.policy_eval.end_reason`。只有 `success_hold` 表示满足持续定深条件。调试预设用于检查数据流，可能越过深度限制或超时。详见 [案例仓库](https://github.com/Agn4869/auv-rl-control-lab)。

一次 CPU 复核中，[PD 示例](https://github.com/Agn4869/auv-rl-control-lab/blob/76be49265e6e81526dcfbd6a0cbaf2803ad40e32/examples/marinerobolab_depth.py) 在第 157 步满足保持条件，深度 3.078 m。TD3 调试训练能生成和加载权重，但回放在第 112 步触发 `unsafe_depth`，深度 4.523 m。两个预设用途不同，不能据此比较算法优劣。多种子评估见[案例报告](https://github.com/Agn4869/auv-rl-control-lab/blob/main/docs/pd_guided_v1.md)。

## 自己写一个策略

```python
import marinerobolab as lab

env = lab.make("MarineRoboLab-AUV-Depth-v0", device="cpu")
episode = lab.rollout(env, lambda observation: 0.0, max_steps=10)
print(episode.steps, episode.total_reward, episode.info["depth"])
```

环境的 reset() 返回 (observation, info)，step(action) 返回 (observation, reward, terminated, truncated, info)。rollout 处理单环境，先 reset，再把每步观测传给策略。任务完成或失败时 terminated 为真，达到时间上限或调用者的步数上限时 truncated 为真。向量化训练由插件管理。

## 发布自己的任务

在外部项目的 pyproject.toml 中声明入口，确保 my_lab 随该包安装。

```toml
[project.entry-points."marinerobolab.tasks"]
MyLab-Depth-v0 = "my_lab.plugin:DEPTH"
```

在 my_lab/plugin.py 中导出任务。这里假设你已实现自己的环境和训练函数。

```python
from marinerobolab import Task
from .environment import MyDepthEnv
from .training import train, play

DEPTH = Task(make_env=MyDepthEnv, train=train, play=play)
```

- make_env 接受 lab.make 传入的关键字参数，返回符合上述协议的环境。
- train 和 play 可省略。每个函数接收任务 ID 后面的命令行参数列表，由插件解析。缺少对应函数时 CLI 会明确提示。
- 安装后执行 `marinerobolab list-envs`。列表仅读取元数据，选择任务才导入模块。同名插件会在加载时报告冲突。修改入口声明后需要重新安装。
- 在单个 Python 进程中试验时可改用 `lab.register_task("Local-v0", DEPTH)`。这个注册不会传递到新进程。

开发验证可在两个仓库的父目录执行 `python -m pytest -q MarineRoboLab/tests auv-rl-control-lab/tests`。需要另装 pytest。

## v0.2 · 配置单环境任务

设计参考 [mjlab 的环境配置](https://github.com/mujocolab/mjlab/blob/main/src/mjlab/envs/manager_based_rl_env.py) 和 [任务注册](https://github.com/mujocolab/mjlab/blob/main/src/mjlab/tasks/registry.py)。这里用标准库实现单环境适配，任务包提供自己的仿真后端。无需安装 MuJoCo 或 mjlab。

先运行 `marinerobolab inspect MarineRoboLab-AUV-Depth-v0` 查看分组。插件可以通过 `Task(make_env=..., env_cfg=...)` 提供返回 EnvCfg 的工厂。未提供配置的旧插件保留原来的接口。

下面的实验在默认奖励之外增加一个动作代价，并将回合限制为 20 步。

```python
import marinerobolab as lab

name = "MarineRoboLab-AUV-Depth-v0"
cfg = lab.load_env_cfg(name)
cfg.rewards["effort"] = lab.RewardTerm(lambda t: t.action ** 2, weight=-0.05)
cfg.terminations["budget"] = lab.TerminationTerm(
    lambda t: t.info["steps"] >= 20, timeout=True
)
env = lab.make(name, cfg=cfg, device="cpu")
episode = lab.rollout(env, lambda obs: 0.25, max_steps=100)
print(episode.steps, episode.truncated, episode.info["episode_rewards"])
```

| 配置项 | 调用及结果 |
| --- | --- |
| actions | 按插入顺序处理动作，再交给后端 |
| observations | reset 和 step 后执行。policy 组送给策略，全部组保存在 info["observations"] |
| rewards | 每个函数接收原始 Transition，乘上权重后求和。按步查看 reward_terms，环境结束时查看 episode_rewards |
| terminations | 各项命中情况见 termination_terms。保留原后端的结束信号。终止和超时同时发生时优先终止 |

Transition 包含原始观测、info、处理后的动作、原始奖励以及结束标志。reset 时没有动作。使用无状态函数，避免通过闭包共享可变状态。每个环境保留独立的配置副本和回合计数。若 rollout 的 max_steps 提前截断，环境没有收到结束信号，需用配置中的超时项取得完整分项统计。

这些 Python 覆盖只影响 lab.make 创建的单环境。训练使用案例的原生 Torch 批量计算，调整训练参数请使用插件预设或训练命令参数。AUV 两条路径共享 16 个奖励分项的名称及计算公式。核心不导入 Torch。
