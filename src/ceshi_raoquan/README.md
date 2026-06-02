# ceshi_raoquan

`ceshi_raoquan` 是从 `mavros_offboard` 中单独拆出来的绕圈测试包，只发布
`/mavros/setpoint_position/local` 并请求飞控切入 `OFFBOARD`。节点不会调用
`/mavros/cmd/arming`，进入 `OFFBOARD` 后需要用遥控器手动解锁。

不要和其他会发布 `/mavros/setpoint_position/local` 的 offboard 节点同时运行。

完整 ROS 2 / PX4 / MAVROS / FAST-LIO 链路见
[`docs/ros2_px4_chain_zh.md`](docs/ros2_px4_chain_zh.md)。

## 任务流程

```text
WAIT_CONNECTION
WAIT_POSE
PRESTREAM
SET_OFFBOARD
WAIT_ARM
TAKEOFF
FLY_TO_ORBIT_START
ORBIT
RETURN_TO_INITIAL
LAND
LANDING
FINISHED
```

默认任务几何关系：

```text
A = (0, 0, flight_altitude_m)                  # 实际起飞后的初始点
S = (orbit_radius_m, 0, flight_altitude_m)      # 向前飞 R 后的绕圈起点
C = (orbit_radius_m, -orbit_radius_m)           # 圆心在飞机前方 R、右侧 R
```

节点起飞到 `A`，沿局部 `+X` 前方飞一个半径到 `S`，然后在右侧圆心 `C`
周围开始顺时针绕圈。
绕圈结束后先回到 `A`，然后请求 `AUTO.LAND` 降落。

任务开始时会锁定当前 `/mavros/local_position/pose` 的实际位置和 yaw。上面的 `A/S/C`
是任务局部坐标，发布给 MAVROS 前会按当前 yaw 旋转到真实 `map` 坐标。局部 `+X`
对应飞机在定点模式下的实际前方，局部 `-Y` 对应实际右方，因此不是写死场地绝对
X/Y。

## 手动接管

任务进入过 `OFFBOARD` 之后，如果你用遥控器或 QGC 切到以下模式，节点会立刻停止自动 setpoint 控制：

```text
POSCTL
STABILIZED
```

停止后节点不会继续发布 `/mavros/setpoint_position/local`，也不会再自动请求切回
`OFFBOARD`。这是单向中断保护；需要重新测试时重新启动 launch。

## 构建

```bash
cd /home/banana/detect_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select ceshi_raoquan
source install/setup.bash
```

## 启动

先启动定位、MAVROS 和 PX4 链路，确认 `/mavros/state` 已连接、
`/mavros/local_position/pose` 持续更新，然后只启动这一个 offboard 测试节点：

```bash
ros2 launch ceshi_raoquan raoquan.launch.py
```

## 记录轨迹

飞行前可以单独开一个终端记录“发布航点”和“实际轨迹”：

```bash
cd /home/banana/detect_ws
source /opt/ros/humble/setup.bash
source /home/banana/fastlio_ws/install/setup.bash
source /home/banana/detect_ws/install/setup.bash

./tools/record_raoquan_trajectory.py --name raoquan_test_01
```

它会同时记录：

```text
/mavros/setpoint_position/local   # ceshi_raoquan 发布的目标点
/mavros/local_position/pose       # PX4 EKF2/MAVROS 输出的实际飞行轨迹
```

停止记录时按 `Ctrl+C`，输出默认保存在：

```text
/home/banana/detect_ws/flight_logs/
```

包括一个 CSV 和一张 PNG 对比图。

常用参数示例：

```bash
ros2 launch ceshi_raoquan raoquan.launch.py turn_count:=2 turn_duration_per_circle_s:=12.0 orbit_radius_m:=1.5
```

## 参数

- `takeoff_x_m`, `takeoff_y_m`: 相对任务锁定点的偏移，按当前飞机 yaw 旋转，默认 `(0.0, 0.0)`。
- `flight_altitude_m`: 起飞和绕圈高度，默认 `1.4`。
- `orbit_radius_m`: 绕圈半径，默认 `1.024`。
- `turn_count`: 顺时针绕圈圈数，最小为 `1`，默认 `1`。
- `turn_duration_per_circle_s`: 每圈耗时，默认 `10.0`。
- `position_tolerance_m`: 到点判定距离，默认 `0.15`。
- `pose_timeout_s`: 位姿超时时间，默认 `2.5`。
- `land_mode`: 降落模式，默认 `AUTO.LAND`。
