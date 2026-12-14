# MarineRoboLab v0.2.0 源码审计

基线 [792300a](https://github.com/Agn4869/MarineRoboLab/tree/v0.2.0) 与 [AUV 案例 76be492](https://github.com/Agn4869/auv-rl-control-lab/tree/v0.2.0)。标签标记合并后的代码，未认证实船或 ROS 部署。下文区分标签与后续分支。

## 检查范围

- 枚举 276 个跟踪文件。221 个 Python 文件共 23,476 行，含测试、示例与安装脚本，全部通过 AST 解析及编译。检查 JSON、GeoJSON、XML 解析及 JS 语法。语法通过无法证明运行正确。
- 在各源码目录可见时，排除 setup、示例、launch 和 test，对 144 个 Python 模块做导入检查。133 个成功。其余分布在 hardware 1、operator_ui 2、perception 3、simulation 5，缺 rclpy、消息包、ament_index_python 或 cv_bridge。13 个 setup 入口静态定位到 main。
- 12 个离线入口运行到结束，包括 PID、二维回放、AUV 机动 turn、定深对照、ADRC、EKF、S175 航向/路径/稳定性/回转/Z 字和 run_demo。未验证实时通信、硬件、外部 FMU、Gazebo 或长时间训练。
- 去掉文档字符串后比对至少 8 行的同步函数体 AST，排除路径中的 test 目录。另查空类和空函数。此方法无法穷举改名、向量化或不同单位下的语义重复。

## 处置清单

| 优先级 | 位置与证据 | 处置 |
|---|---|---|
| 高 | 根目录 pytest 收集 viewer/test_compare.py 依赖 compare 路径。operator_ui 的纯函数测试经 node 导入 ament | 分支配置 pytest 源码路径和 importlib，主题解析提取到 topics.py，路径解析直接从 http_server 导入 |
| 高 | 9 个 ament 检查和 4 个 ROS 测试在本环境不能收集，文件见下方命令 | 单独用 ROS 2 工作区构建 interfaces 并 source 后跑 colcon test，保留全量检查。根目录 pip 只发布 marinerobolab 核心 |
| 高 | simulation/sensors/usv_usbl.py 第 173、240 行。信号格式超出 active/passive 或 real_t ≥ 1 秒时抛 NotImplementedError | 明示适用范围，补边界测试后再扩展 |
| 中 | simulation/dynamics 下 frigate_norrbin、supply_vessel、tanker 的 _velocity3 完全重复 | 分支统一复用 core.validation.validated_vector，保持形状和有限性校验 |
| 中 | simulation/communication 下 mqtt.py:96 和 udp.py:91 的 publish_status 相同，状态和命令发布也相似 | 先对比两种传输的序列化结果，后续共用编码逻辑，保留连接生命周期 |
| 中 | rl/marine_rl/algorithms/ppo.py 提供配置。AUV 案例通过 SB3 训练。两库各有 TD3 路径 | 标注训练入口。对齐动作缩放、终止与截断、存档结构后再判断能否复用训练器 |
| 中 | learning/learning/prediction/s175_parameter_model.py 仅含参数模型分支。shooting_mpc 使用无历史的加速度接口 | 暂不宣称实现神经残差。带历史的预测器须按候选序列隔离内部状态 |
| 低 | autonomy、bringup 只有说明。rl 的 depth_actuator、depth_reference 为兼容入口 | 标明规划状态，保留旧导入路径 |
| 低 | 8 个 package.xml 维护邮箱为占位值，仓库根目录无统一 LICENSE | 维护者确认联系方式和各来源授权，避免把 simulation 的许可扩大到整个仓库 |

检出的 17 个空定义包括协议方法、异常和警告类型、关闭 HTTP 日志的 log_message 以及无状态策略 reset。未发现据此可直接删除的算法。formation 的数值逻辑与 ROS 节点分开验证，hardware、perception 和 interfaces 的在线功能仍需联调。保留经典控制器独立入口与轻量参考模型。

## 可复查的测试结果

Python 3.12，CPU PyTorch 2.6。标签上手动加入各包源码路径后 173 项通过，15 个收集错误。再加入 viewer 后 174 项通过，3 项跳过，14 个收集错误。此分支在根目录执行以下命令，第一条在无 ROS 环境仍返回非零，193 项通过、3 项跳过、13 个收集错误。第二条只测离线范围，193 项通过、3 项跳过（两项可选 PVS、一项要求无 Torch 环境）。

```bash
python -m pytest -q --continue-on-collection-errors -rs
python -m pytest -q --ignore-glob='*/test_copyright.py' --ignore-glob='*/test_flake8.py' --ignore-glob='*/test_pep257.py' \
  --ignore=src/perception/test/test_ros_messages.py \
  --ignore=src/simulation/test/test_legacy_waypoint_bridge.py \
  --ignore=src/simulation/test/test_mqtt_legacy_telemetry_reporter.py \
  --ignore=src/simulation/test/test_s175_waypoint_demo.py
```

[四库联调约定](integration.md) · [预测与控制实验](mini-prediction.md)
