<img src="docs/visual/banner.svg" width="100%" alt="ROS 1 无人车导航监测" />

<p align="center"><a href="README.md">English</a> &nbsp;·&nbsp; <a href="demo.py">离线回放</a> &nbsp;·&nbsp; <a href="ros_monitor.py">只读订阅节点</a> &nbsp;·&nbsp; <a href="tests/">测试用例</a> &nbsp;·&nbsp; <a href="LICENSE">MIT</a> &nbsp;·&nbsp; <a href="https://github.com/ihffu3">祝宇畅</a></p>

<h1 align="center">ROS 1 无人车导航监测</h1>

<p align="center"><strong>3 路传感器数据</strong>　·　23 项离线测试　·　ROS 1 只读监测</p>

传感器回调持续触发时，消息也可能已经过期。程序同时检查激光雷达、融合里程计和轮速里程计的**接收时间与消息时间戳**，并在系统校时后丢弃旧数据。

<img src="docs/visual/replay-cn.svg" width="100%" alt="激光断流后车轮仍在滑行，确认静止后才恢复。系统时钟回拨触发第二次等待。" />

我独立完成了基于 ROS 1 Melodic 的无人车竞赛系统。这个仓库公开其中的导航计算、定位质量判断和时钟模块，并将异常恢复逻辑整理为只读监测程序。示例使用合成数据，程序不向底盘下发运动指令。

## 复现一次数据中断

在仓库根目录运行以下命令即可回放和执行 23 项测试。离线部分只依赖 Python 3 标准库。

```sh
python demo.py
python -m unittest discover -s tests
```

| 回放时刻 | 事件 | 监测状态 |
| ---: | --- | --- |
| 0.14 秒 | 三路数据持续更新，车轮静止 | READY |
| 0.94 秒 | 激光数据中断 | WAIT |
| 0.96 秒 | 消息恢复，轮速仍为 0.01 m/s | WAIT |
| 1.10 秒 | 连续新样本确认车轮静止 | READY |
| 1.12 秒 | 系统时钟回拨 3 秒 | WAIT |
| 1.26 秒 | 三路数据均在校时后重新采集 | READY |

[计时模块](navigation/race_clock.py)使用单调时间计算间隔。[监测逻辑](navigation/monitor.py)在时钟跳变后清空旧快照，等待新数据和静止确认。READY 只表示观测数据满足检查条件，无法据此判断车辆能否安全行驶。

## 导航计算

- [激光净空](navigation/motion.py)区分墙面距离与车身沿指定方向运动时的净空。例如，车后方的墙很近，但若它处于横移路径之外，便不会占用横向净空。
- [定位质量](navigation/position_math.py)按圆周角计算航向离散度，处理 ±180° 附近的跨界情况，并检查定位协方差、静止状态与扇区缺测。
- [墙线拟合](navigation/wall_heading.py)利用 RANSAC 筛选内点，再以跨度、残差和角度判断结果。墙面参考会随测距位置变化，这部分仅用于离线诊断。

加载 ROS 1 环境后，`python ros_monitor.py` 可订阅 `/scan`、`/odom`、`/wheel_odom`。示例使用系统时间戳、`laser_link` 坐标系和前移 6 cm 的雷达安装位置。复用时需核对坐标系与车身尺寸。本次验证覆盖离线逻辑，未连接实车或运行现场 ROS 节点。
