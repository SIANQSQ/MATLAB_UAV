# PX4 Offboard 正方形飞行

`agv_mission` 通过 `/ctrl_mode` 把任务交给 `uav_mission`。本 C++ 节点用于单独验证无人机的 Offboard 位置控制，直接接入同一套 ROS Noetic、MAVROS 和 PX4，启动 launch 文件即发起一次任务。

## 轨迹

以前、右、上为相对坐标，原点和机头朝向取自起飞前的 MAVROS 本地里程计。目标航点按顺序为 `(0, 0, 2)` → `(1, 0, 2)` → `(1, 1, 2)` → `(0, 1, 2)` → `(0, 0, 2)`，单位为米。飞行过程中保持起飞时的目标航向。

程序先以 20 Hz 预发地面位置，再请求 `OFFBOARD`。收到飞控模式及解锁确认后开始起飞。实际水平误差和高度误差都在 0.15 m 内持续 1 秒后，才进入下一航点。回到起飞点上方后请求 `AUTO.LAND`，以飞控反馈的落地和上锁为完成条件。航点超时且飞控仍在已解锁的 `OFFBOARD` 时请求降落，手动切出 `OFFBOARD` 会结束任务。

## 编译和启动

将 `agv_offboard_square` 目录放到运行 MAVROS 的无人机工作区 `src/` 下，在工作区根目录执行：

```bash
source /opt/ros/noetic/setup.bash
catkin_make --pkg agv_offboard_square
source devel/setup.bash
test -x devel/lib/agv_offboard_square/offboard_square_node
```

先在 PX4 SITL 中启动 MAVROS，确保它提供 `mavros/state`、`mavros/local_position/odom` 和 `mavros/extended_state`。测试时单独运行本节点，避免其它飞行任务同时发送设定点。**以下命令会自动切入 Offboard、解锁并起飞。**

```bash
roslaunch agv_offboard_square offboard_square.launch
```

需要对比目标轨迹和实际轨迹时，可在启动任务前从另一个终端开始记录：

```bash
rosbag record -O offboard_square.bag /mavros/setpoint_position/local \
  /mavros/local_position/odom /mavros/state /mavros/extended_state
```

用里程计的 `pose.pose.position.x/y` 检查实际平面轨迹，减去起飞时的 `z` 检查爬升高度。在日志中核对 `takeoff`、`forward`、`right`、`back`、`left` 的到达记录以及最后的 `landed and disarmed`。
