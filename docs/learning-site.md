# MarineRobo 系列网站维护说明

[在线体验](https://agn4869.github.io/MarineRoboLab/) · [算法报告](atlas/README.md)

从「开始实验」进入反步控制，点击播放或拖动进度条，切换到「跟踪误差」。点击「对照 PID」隐藏或显示基线。换一个扰动种子，观察右侧指标如何变化。选择路径规划卡片可切换障碍场景。要修改参数，点击「本地复现实验」获取命令。

网站回放已有轨迹，不上传数据、不在线训练。控制实验显示 3 个种子，每 0.5 秒绘制一个点，指标由原始 0.1 秒数据计算。规划实验展示前 4 个场景，卡片统计全部 20 个场景。

## 本地预览

在仓库根目录运行 `python -m http.server 8000 --directory site`，用浏览器打开 `http://localhost:8000`。页面使用相对路径，无需 Node 或外部资源。

## 更新

仅修改布局时无需生成数据。更新算法时先按[安装说明](atlas/README.md#run)准备依赖，在仓库根目录执行

```bash
python examples/atlas.py all
python examples/export_site.py
```

检查报告说明、曲线、数值和更新后的 `site/data.js` 是否一致。合入主分支后，在最新的 main 上运行以下命令，仅发布 site 目录。普通推送遇到远端更新时会停止，请先核对差异。

```bash
git fetch origin gh-pages
tree=$(git rev-parse HEAD:site)
release=$(git commit-tree "$tree" -p origin/gh-pages -m "Publish learning site")
git push origin "$release:refs/heads/gh-pages"
```

<a id="s175"></a>
## 仿真与通信演示

[打开交互演示](https://agn4869.github.io/MarineRoboLab/simulation.html) · [查看第 76 帧](https://agn4869.github.io/MarineRoboLab/simulation.html?law=alos&frame=75&tab=packet)

网页使用两份独立记录。算法图鉴使用 `site/data.js`，S175 示范使用 `site/frames.js`。只需静态服务器就能查看。点击「复制当前视图链接」可分享制导律、进度、视角与数据选项卡。URL 中的 frame 从 0 开始，报文序号从 1 开始。

要更新 S175 记录，在本仓库根目录使用 Python 3.12，另备一份公开模型仓库源码。以下命令用独立目录检出本次验证的版本。

```bash
python -m pip install numpy paho-mqtt==2.1.0 pytest
git clone https://github.com/Agn4869/usv-fmu-simulator.git ../fmu-site-source
git -C ../fmu-site-source checkout --detach 8ba4bfbb237027fe57eeaf40762c4abc84b245e0
python examples/export_simulation.py ../fmu-site-source
python -m pytest -q viewer
```

[导出器](../examples/export_simulation.py) 调用与原版 [S175 对比页](../viewer/compare.py) 相同的数值仿真，再把状态映射到模型库的 VesselState。用 [Python 通信桥](https://github.com/Agn4869/usv-fmu-simulator/blob/8ba4bfbb237027fe57eeaf40762c4abc84b245e0/python/usv_simulator/mqtt_bridge.py) 生成主题 4321 的 JSON，在发布函数处截获，禁止网络发送。为方便复现，用固定起点加仿真时间替代消息系统时间，headingAcc 为 0 占位。跨仓库测试只覆盖离线编码，未加载外部 FMU、连接 MQTT 服务器或调用三维站。网页斜视图由平面坐标投影生成。

[自动测试](../viewer/test_site_frames.py) 按相同场景重新仿真，对照位置、时刻、全程误差和帧序号，检查速度合成与示例原点附近的经纬度。更新后按上文发布流程同步网站。

## 知识图谱与运控演进

两张图共用 `site/knowledge.js`。条目包含稳定 ID、主题组号、名称、所引版本年份、DOI 或链接、问题、原理、适用边界与关联 ID。连线表示阅读联系，不推断引用或因果。增加条目时检查 `site/research.js` 的时间刻度和专题路线，复查时间线标签间距。年份按所选资料标注。

[海况与扰动](sea-states.md)使用独立快照 `site/studies.js`。重新生成后，核对网页下方三段解读和文档中的数值。

## 理论学习

[交互课](https://agn4869.github.io/MarineRoboLab/theory.html) 参考 Fossen《Handbook of Marine Craft Hydrodynamics and Motion Control》第 2 版（2021）。按问题选讲，章节号用于延伸阅读。[作者目录和课件](https://github.com/cybergalactic/FossenHandbook) 中部分材料会更新到新版。

从 [课程索引](../site/lessons.js) 查找课程 ID、章节、知识点和源码位置。[讲义](../site/theory.js) 定义问题、滑块范围、示例、解读和自测。[图示](../site/theory-lab.js) 用 JavaScript 在浏览器本地计算简化算例。Python 链接固定在所对照的版本，更新链接时要重新核对行号、单位、符号和公式假设。

例如 `theory.html#los` 讲解向北直线的几何关系。点击 LOS 进入 `research.html#map/los`，节点卡片会按课程索引生成返回入口。知识图谱的年份沿用各节点所引文献的版本，可能早于交互课采用的教材版本。

在根目录运行 `python -m pytest -q tests/test_theory.py`。跨语言数值对照需要 Node.js，网页运行本身不需要 Node.js。

### 章节导读

[章节入口](https://agn4869.github.io/MarineRoboLab/handbook.html) 按[作者的第二版目录](https://github.com/cybergalactic/FossenHandbook/tree/adcfd8c98ae0cab105c8cd166c003929d3315e25) 编排。链接如 `handbook.html#6-2` 表示第 6 章的第 2 个本站算例。A 至 D 为附录，X 为独立选读。编号与教材小节无关。

在 `site/handbook-data.js` 维护章节、算例、图谱 ID 和源码路径。图示一次改变一个输入量，其余条件见图下说明。图谱按章节反向索引，原有 `theory.html` 图解链接仍可直接使用。
