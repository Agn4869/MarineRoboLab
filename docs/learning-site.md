# 交互实验室维护说明

[在线体验](https://agn4869.github.io/MarineRoboLab/) · [算法报告](atlas/README.md)

从「开始导览」进入反步控制，点击播放或拖动进度条，切换到「跟踪误差」。点击「对照 PID」隐藏或显示基线。换一个扰动种子，观察右侧指标如何变化。选择路径规划卡片可切换障碍场景。要修改参数，点击「本地复现实验」获取命令。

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
