<img src="docs/visual/banner.svg" width="100%" alt="ROS 1 navigation diagnostics" />

<p align="center"><a href="README_CN.md">中文</a> &nbsp;·&nbsp; <a href="demo.py">Run the replay</a> &nbsp;·&nbsp; <a href="ros_monitor.py">ROS subscriber</a> &nbsp;·&nbsp; <a href="tests/">Tests</a> &nbsp;·&nbsp; <a href="LICENSE">MIT</a> &nbsp;·&nbsp; <a href="https://github.com/ihffu3">Yuchang Zhu</a></p>

<h1 align="center">ROS 1 navigation diagnostics</h1>

<p align="center"><strong>3 sensor streams</strong> · 23 offline tests · Read-only ROS 1 observer</p>

A robot can keep receiving callbacks even when its sensor timestamps have stopped advancing. This project checks **both the arrival time and the source time** of laser, fused odometry and wheel odometry messages.

<img src="docs/visual/replay.svg" width="100%" alt="Replay. Stale laser data and moving wheels delay recovery. A later clock step triggers a second wait." />

I developed the ROS 1 Melodic competition system independently. This release extracts its navigation math and adapts the recovery logic into a read-only observer. It includes synthetic fixtures and an offline replay. It sends no motion commands.

## Replay a sensor outage

Only Python 3 and its standard library are needed for the replay and 23 tests.

```sh
python demo.py
python -m unittest discover -s tests
```

| Replay time | Event | Observer state |
| ---: | --- | --- |
| 0.14 s | Three fresh streams and stationary wheels | READY |
| 0.94 s | Laser stream stalls | WAIT |
| 0.96 s | Data returns, wheels still moving at 0.01 m/s | WAIT |
| 1.10 s | New samples confirm the robot is stationary | READY |
| 1.12 s | Wall clock steps backwards by 3 s | WAIT |
| 1.26 s | All streams refresh in the new clock epoch | READY |

[RaceClock](navigation/race_clock.py) measures elapsed time independently of wall-clock corrections. A detected step invalidates the previous snapshot. [The observer](navigation/monitor.py) requires new data across all streams and a settling interval before returning to READY. READY describes the observation stream only.

## Geometry and integration

- [Laser geometry](navigation/motion.py) separates wall distance from directional clearance. A return behind the chassis can be close to the robot while remaining outside its lateral swept path.
- [Pose statistics](navigation/position_math.py) use circular heading differences near ±180° and flag unstable samples or missing sectors.
- [Wall fitting](navigation/wall_heading.py) uses RANSAC and checks span, residuals and angle. It is an offline diagnostic. A wall reference can change with distance and should be calibrated before use.

In a sourced ROS 1 environment, `python ros_monitor.py` subscribes to `/scan` (LaserScan), `/odom` and `/wheel_odom` (Odometry). It expects wall-clock timestamps, a laser frame named `laser_link` and the example's 6 cm forward offset. Review the footprint and frame assumptions before reusing the geometry. The replay uses a synthetic clock and needs no ROS master.

The tests exercise offline logic. Live ROS integration and vehicle behavior were outside this release check.
