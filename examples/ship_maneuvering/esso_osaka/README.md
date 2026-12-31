# Esso Osaka 船模艏摇响应辨识

用公开的随机操舵试验拟合 `r[k+1] = a r[k] + b δ[k]`。训练用 8 月 6 日的五个航次，验证用 7 月 31 日的三个航次。脚本分航次报告单步预测和从初始实测状态开始的整段推演误差，角速度单位为 rad/s。

```bash
git clone https://github.com/NAOE-5thLab/FRT-DS-ESSO.git ../FRT-DS-ESSO
git -C ../FRT-DS-ESSO checkout --detach e694dfd62932bff755f3bc975b5863d649023bc0
python -m pip install numpy
python examples/ship_maneuvering/esso_osaka/fit_yaw_response.py ../FRT-DS-ESSO
```

结果写入 `runs/esso_osaka/yaw_response.json`。这是公开、轻量的一阶基线，用于演示数据读取、参数辨识和按航次验证。完整的非线性 MMG、镜像约束及论文实验保存在研究归档中。

数据由大阪大学 NAOE-5thLab 发布，适用 [CC BY-NC 4.0](https://github.com/NAOE-5thLab/FRT-DS-ESSO/blob/e694dfd62932bff755f3bc975b5863d649023bc0/LICENSE)。[原始数据、变量和推荐引用](https://github.com/NAOE-5thLab/FRT-DS-ESSO/tree/e694dfd62932bff755f3bc975b5863d649023bc0)。
