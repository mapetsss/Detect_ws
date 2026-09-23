# car_vision

`car_vision` 独占打开向下安装的 RealSense D435，只根据深度图拟合地面并检测连续凸起目标。它不参与无人机定位，也不发布任何 MAVROS 或视觉里程计话题。

## 5x5 分区

```text
 0  1  2  3  4
 5  6  7  8  9
10 11 12 13 14
15 16 17 18 19
20 21 22 23 24
```

像素坐标采用左上角为原点，`u` 向右、`v` 向下：

```text
col = clamp(int(target_u / (image_width / 5.0)), 0, 4)
row = clamp(int(target_v / (image_height / 5.0)), 0, 4)
grid_id = row * 5 + col
```

## ROS 接口

输入：

```text
/car_vision/enable    std_msgs/Bool
```

输出：

```text
/car_vision/target    car_vision_msgs/CarTarget
/car_vision/ready     std_msgs/Bool
```

`CarTarget` 在每个处理帧中完整描述一次检测结果。无目标时 `valid=false`、`grid_id=-1`；有效目标的 `error_u_px` 向右为正，`error_v_px` 向下为正。

`enabled_on_start=false` 时，节点启动不会创建或打开 D435 pipeline。收到 `/car_vision/enable=true` 后才打开相机；15 FPS 配置下丢弃前 15 帧，第 16 个有效同步帧到达后发布 `/car_vision/ready=true`。该话题使用 Reliable、Transient Local QoS。关闭、断流或启动失败时发布 `false` 并释放 pipeline；后续 enable 信号可重试启动。

## 启动

```bash
source /opt/ros/humble/setup.bash
source /home/banana/depth_ws-main/install/setup.bash
ros2 launch car_vision car_vision.launch.py
ros2 topic pub --once /car_vision/enable std_msgs/msg/Bool '{data: true}'
ros2 topic echo /car_vision/ready
ros2 topic echo /car_vision/target
```

正式飞行配置默认等待控制节点启用检测，并关闭 OpenCV 窗口。`image_rotation_degrees` 应配置为使画面上方对应机头 A-B 方向；控制方向符号还需在拆桨状态下确认。
