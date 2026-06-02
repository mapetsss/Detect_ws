# ceshi_raoquan 与 ROS 2 / PX4 链路

本文档只描述 `ceshi_raoquan` 运行前必须接通的定位、MAVROS 和 PX4 数据链路。
`fastlio_ws` 只作为上游定位工作区使用，不需要修改。

## 总链路

```text
MID360
  -> livox_ros_driver2
  -> /livox/lidar, /livox/imu
  -> fast_lio
  -> /Odometry, /cloud_registered
  -> drone_bridge
  -> /mavros/odometry/out
  -> MAVROS
  -> PX4 EKF2 external vision fusion
  -> /mavros/local_position/pose
  -> ceshi_raoquan
  -> /mavros/setpoint_position/local
  -> MAVROS
  -> PX4 OFFBOARD position control
```

`ceshi_raoquan` 只做最后一段 offboard 位置控制。它不会启动 Livox、FAST-LIO、
`drone_bridge`、MAVROS 或 PX4，也不会发送解锁命令。

## 当前 fastlio_ws 对接核对

已只读核对 `/home/banana/fastlio_ws`，当前可对接关系如下：

```text
livox_ros_driver2/msg_MID360_launch.py
  -> livox_ros_driver2_node
  -> /livox/lidar, /livox/imu

fast_lio/mapping.launch.py config_file:=mid360.yaml
  -> fastlio_mapping
  -> /Odometry, /cloud_registered

drone_bridge/fastlio_to_px4_odom.launch.py
  -> bridge_node
  -> /mavros/odometry/out
```

`drone_bridge` 当前 launch 中的关键参数：

```text
input_topic: /Odometry
output_topic: /mavros/odometry/out
parent_frame: odom
child_frame: base_link
parent_yaw_deg: 157.5
```

`odom_to_mavros.py` 只把 FAST-LIO pose 和 covariance 转给 MAVROS；twist 被故意写成
`NaN` 并给很大 covariance，所以不要把 `/Odometry` 或 `/mavros/odometry/out` 当作速度源。
需要看 PX4 EKF2 融合后的速度时，只看 `/mavros/local_position/odom`。

`ceshi_raoquan` 与上游的接口是：

```text
subscribe: /mavros/state
subscribe: /mavros/local_position/pose
publish:   /mavros/setpoint_position/local
service:   /mavros/set_mode
```

这和 `fastlio_ws -> MAVROS -> PX4 EKF2` 链路一致；`ceshi_raoquan` 不直接订阅 FAST-LIO
的 `/Odometry`，而是使用 PX4 EKF2 融合后的 `/mavros/local_position/pose`。

## 启动顺序

每个命令建议单独开一个终端。除 MAVROS 终端外，都先加载两个工作区环境：

```bash
source /opt/ros/humble/setup.bash
source /home/banana/fastlio_ws/install/setup.bash
source /home/banana/detect_ws/install/setup.bash
```

1. 启动 MID360 驱动：

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

2. 启动 FAST-LIO：

```bash
ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml rviz:=false
```

3. 启动 FAST-LIO 到 MAVROS 的 odometry 桥：

```bash
ros2 launch drone_bridge fastlio_to_px4_odom.launch.py
```

4. 启动 MAVROS，`fcu_url` 按当前飞控串口和波特率修改：

```bash
source /opt/ros/humble/setup.bash
ros2 launch mavros px4.launch fcu_url:=/dev/ttyACM0:57600
```

如果你的飞控实际使用 `115200`，改成：

```bash
ros2 launch mavros px4.launch fcu_url:=/dev/ttyACM0:115200
```

5. 确认 PX4 EKF2 已开始输出本地位姿后，启动绕圈测试：

```bash
source /opt/ros/humble/setup.bash
source /home/banana/fastlio_ws/install/setup.bash
source /home/banana/detect_ws/install/setup.bash
ros2 launch ceshi_raoquan raoquan.launch.py
```

进入 `OFFBOARD` 后用遥控器手动解锁。不要提前运行其他 offboard 节点。

## 坐标和方向

`drone_bridge/odom_to_mavros.py` 发布给 MAVROS 的是 ROS ENU/FLU 语义的
`nav_msgs/Odometry`。PX4 通过 MAVROS 和 EKF2 融合后，再由 MAVROS 输出
`/mavros/local_position/pose`。

`ceshi_raoquan` 实际发布 setpoint 时使用 MAVROS 的本地 pose 坐标。任务开始时会锁定当前
`/mavros/local_position/pose` 的位置和 yaw，然后把任务局部路径旋转到真实 `map` 坐标：

```text
局部 +X = 锁定 yaw 时的实际前方
局部 +Y = 锁定 yaw 时的实际左侧
```

当前 NED 图只是为了按 PX4 习惯表达飞行方向：`N` 对应任务局部前方，`E` 对应任务局部右方，
`D` 向下。代码本身不会直接向 MAVROS 发布 NED setpoint。

## 启动前检查

确认 Livox 原始数据：

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
```

确认 FAST-LIO 输出：

```bash
ros2 topic hz /Odometry
ros2 topic echo /Odometry --once
```

确认 bridge 已把 FAST-LIO 位姿送到 MAVROS：

```bash
ros2 topic hz /mavros/odometry/out
ros2 topic echo /mavros/odometry/out --once
```

确认 MAVROS 已连接飞控：

```bash
ros2 topic echo /mavros/state --once
```

`connected` 应为 `true`。

确认 PX4 EKF2 输出的本地位姿已经刷新：

```bash
ros2 topic hz /mavros/local_position/pose
ros2 topic echo /mavros/local_position/pose --once
ros2 topic info /mavros/local_position/pose -v
```

`ceshi_raoquan` 订阅 `/mavros/local_position/pose` 使用 `SensorDataQoS()`，
用于匹配 MAVROS 常见的 `BEST_EFFORT` 位姿发布 QoS。

确认绕圈节点唯一发布 setpoint：

```bash
ros2 topic info /mavros/setpoint_position/local -v
```

飞行测试时只能保留一个 `/mavros/setpoint_position/local` 发布者。

## 各段来源

- `livox_ros_driver2/msg_MID360_launch.py` 发布 MID360 数据。
- `fast_lio/mapping.launch.py` 默认使用 `mid360.yaml`，订阅 `/livox/lidar` 和 `/livox/imu`。
- `fast_lio` 在 `laserMapping.cpp` 中发布 `/Odometry` 和 `/cloud_registered`。
- `drone_bridge/fastlio_to_px4_odom.launch.py` 启动 `bridge_node`，把 `/Odometry` 转成 `/mavros/odometry/out`。
- `drone_bridge/odom_to_mavros.py` 只转 pose 和 covariance，twist 被故意写成 `NaN`，不作为速度源融合。
- MAVROS 把 `/mavros/odometry/out` 输入给 PX4，PX4 EKF2 融合后从 MAVROS 输出 `/mavros/local_position/pose`。
- `ceshi_raoquan` 订阅 `/mavros/state` 与 `/mavros/local_position/pose`，发布 `/mavros/setpoint_position/local`，并通过 `/mavros/set_mode` 请求 `OFFBOARD` 和 `AUTO.LAND`。

## PX4 / QGC 侧要求

PX4 必须已经配置为融合 MAVROS 外部视觉里程计。当前 `drone_bridge` 设计假设
`EKF2_EV_CTRL = 11`，也就是使用外部视觉位置、高度和航向，不使用 FAST-LIO 速度。

不要把 `/Odometry`、`/mavros/odometry/out` 的 twist 当作可信速度源。需要看 EKF2
融合后的速度时，用：

```bash
ros2 run drone_bridge px4_ekf2_velocity_monitor
```

该监控脚本只读取 `/mavros/local_position/odom`。

## 常见断点

`/livox/lidar` 或 `/livox/imu` 没数据：
检查 MID360 网口、雷达 IP 和 `MID360_config.json`，当前基准使用主机
`192.168.2.50/24`、雷达 `192.168.2.154`。

`/Odometry` 没数据：
先确认 FAST-LIO 已经收到 `/livox/lidar` 和 `/livox/imu`，并且 `mapping.launch.py`
使用的是 `config_file:=mid360.yaml`。

`/mavros/odometry/out` 没数据：
确认 `drone_bridge` 已启动，且 `/Odometry` 正在刷新。

`/mavros/local_position/pose` 没数据或很慢：
检查 MAVROS 是否连接、PX4 EKF2 是否接受外部视觉输入、QGC 中 EKF2 参数是否正确。

`ceshi_raoquan` 一直等待 fresh pose：
先执行：

```bash
ros2 topic hz /mavros/local_position/pose
ros2 topic info /mavros/local_position/pose -v
```

如果位姿频率很低，可以临时增大：

```bash
ros2 launch ceshi_raoquan raoquan.launch.py pose_timeout_s:=5.0
```

`OFFBOARD` 进不去：
确认 `ceshi_raoquan` 已经预发送 setpoint，MAVROS 已连接飞控，并且没有另一个节点同时发布
`/mavros/setpoint_position/local`。
