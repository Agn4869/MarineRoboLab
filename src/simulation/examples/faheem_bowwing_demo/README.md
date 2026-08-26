# Faheem/APOR Bow-Wing AUV Mini Demo

这个目录是临时“小盒子”，只用于复现和查看 `C:\Users\WangHR\Desktop\faheem` 中可吸收的 bow-wing AUV 操纵性模型。
暂时不接 ROS 节点，也不和 S175、ArmsAUV 主模型混在一起。

## 运行

```bash
cd ~/marine_ros2_ws/src/simulation
PYTHONPATH=. python3 examples/faheem_bowwing_demo/run_demo.py
```

输出：

```text
examples/faheem_bowwing_demo/output/demo.log
examples/faheem_bowwing_demo/output/fig_01_pitch_zigzag.png
examples/faheem_bowwing_demo/output/fig_02_yaw_zigzag.png
```

## 系数说明

默认系数来自 `bow_auv_coefficients_apor_published.mlx` 的 `matlab/output.xml` 输出块。`main.m` 里的注释块包含旧的或中间 ASE 值；Published APOR 校正后，部分关键系数不同，例如：

```text
M_dotq:  -74.9354 -> -149.8707
N_dotr:  -68.1762 -> -1124.9
N_ur:    -64.7284 -> -339.8243
Z_uuds:  -37.3258 -> -3.1105
M_uuds:   41.0584 -> 3.4215
```

因此 demo 固定使用 `.mlx` 输出块，避免把 MATLAB 注释中的旧值误当成最终发布模型。