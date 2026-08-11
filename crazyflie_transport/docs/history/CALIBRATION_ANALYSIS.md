# 三机运输基线标定实验

本功能为两种实验各增加一份独立的“标定版”程序，原飞行程序保持不变：

- 原无载往返：`hover_tests/flight/three_drone_forward_return_nokov.py`
- 新无载往返标定版：`hover_tests/calibration/three_drone_forward_return_calibration_nokov.py`
- 原悬挂负载单程：`hover_tests/flight/three_drone_payload_transport_nokov.py`
- 新悬挂负载单程标定版：`hover_tests/calibration/three_drone_payload_transport_calibration_nokov.py`

标定版只包裹原来的 Arm、takeoff、goTo/trajectory、return、land 控制调用，
增加观测与记录，不修改固件，也不启用新的 Crazyflie firmware log block。

## 1. 环境和构建

```bash
cd /home/nav/crazyswarm2
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
cd src/crazyswarm2/crazyflie_transport
```

只检查本次 Python 文件的语法：

```bash
python3 -m py_compile \
  hover_tests/recording/transport_experiment_recorder.py \
  hover_tests/calibration/three_drone_forward_return_calibration_nokov.py \
  hover_tests/calibration/three_drone_payload_transport_calibration_nokov.py \
  hover_tests/recording/record_transport_calibration_bag.py \
  hover_tests/analysis/analysis_transport_baseline.py
```

## 2. 每次只运行一个 trial

先启动现有 Crazyflie/NOKOV launch。另开终端启动 rosbag：

```bash
cd /home/nav/crazyswarm2
source /opt/ros/humble/setup.bash
source install/setup.bash
cd src/crazyswarm2/crazyflie_transport

python3 hover_tests/recording/record_transport_calibration_bag.py \
  --experiment-id baseline_001 \
  --trial-id duration10_repeat1 \
  --experiment-kind unloaded_forward_return \
  --notes "unloaded, 10 s outbound and return"
```

再开一个终端运行一次无载往返标定实验：

```bash
python3 hover_tests/calibration/three_drone_forward_return_calibration_nokov.py \
  --experiment-id baseline_001 \
  --trial-id duration10_repeat1 \
  --duration 10.0
```

`--duration` 只允许 YAML 中的 `10.0`、`7.5` 或 `6.0`。程序不会自动连续
执行 9 次。每次 trial 都要重新运行程序并由操作者输入 `FLY`。等待确认时，
`input()` 位于独立工作线程，主线程继续执行 ROS spin，不会阻塞回调。

悬挂负载单程运输的 rosbag 参数改为
`--experiment-kind suspended_payload_one_way`，飞行命令为：

```bash
python3 hover_tests/calibration/three_drone_payload_transport_calibration_nokov.py \
  --experiment-id payload_001 \
  --trial-id trial_001
```

该程序使用 YAML 的 0.80 m 高度、1.50 m 单程距离、8 s 起飞、15 s 七阶
平滑运输和 8 s 降落。当前只观察 `nokov1`、`nokov2`、`nokov3`，不假设或
使用负载刚体。

## 3. rosbag 话题和快照

统一 rosbag 脚本记录：

| Topic | 消息类型 |
|---|---|
| `/poses` | `motion_capture_tracking_interfaces/msg/NamedPoseArray` |
| `/nokov1/pose`～`/nokov3/pose` | `geometry_msgs/msg/PoseStamped` |
| `/nokov1/status`～`/nokov3/status` | `crazyflie_interfaces/msg/Status` |
| `/transport_experiment/events` | `std_msgs/msg/String`，内容为 JSON |
| `/transport_experiment/commands` | `std_msgs/msg/String`，内容为 JSON |
| `/crazyflie_transport/timing` | `crazyflie_transport_interfaces/msg/TimingStats` |
| `/crazyflie_transport/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` |

bag 目录同时保存本次 YAML、`crazyflies.yaml`、Git commit/status、记录器版本、
程序快照、rosbag 命令和实验说明 Markdown。bag 脚本只记录，不启动飞行。

## 4. 程序 CSV

每个 trial 的目录包含以下原始 CSV：

- `events.csv`：ROS/monotonic 时间、experiment/trial、命令序号、phase、事件、
  命令类型、relative、目标增量、duration、Python 调用前后时间和调用耗时。
- `commands.csv`：三机逻辑编号、刚体名、URI、命令顺序、发送方式、起终点、
  relative、duration、yaw、group mask，以及 trajectory 参数/七阶系数。
- `poses.csv`：`/poses` Header/接收时间、刚体存在性、三机位置和四元数、
  Header/接收 dt 和 callback 执行时间。
- `individual_poses.csv`：三个单机 pose topic 的原始位姿、消息年龄、接收 dt/
  频率和 callback 耗时。
- `status.csv`：原始电池、pm/supervisor、RSSI、广播/单播收发计数、单播延迟、
  消息年龄、接收频率和 callback 耗时。
- `timing.csv`、`diagnostics.csv`：现有 transport observer 话题的原始字段。
- `queue_stats.csv`：队列深度、累计入队/写入、总 drop_count、各流丢弃数和错误。

高频回调只复制字段并尝试入队；独立写盘线程批量写 CSV，按 YAML 周期 flush，
退出时排空队列。队列满时不会阻塞 ROS 回调，而是增加 drop_count。

当前电源策略为：仅在 `PRE_TAKEOFF` 读取并记录一次三机电压和 `pm_state`，
不设置自定义电压阈值；飞行期间的电压和电源状态继续原样写入 `status.csv`，但
`LOW_POWER` 不再触发程序中止。电池承载能力和接插件状态仍须由操作者负责确认。

## 5. 离线分析

```bash
python3 hover_tests/analysis/analysis_transport_baseline.py \
  hover_tests/experiment_data/transport_calibration/baseline_001/duration10_repeat1
```

也可用 `--poses-csv`、`--status-csv`、`--events-csv` 和 `--commands-csv`
指定从 rosbag 同步导出的等价 CSV。分析使用真实 Header 时间戳；位置先做
Savitzky-Golay 平滑，速度按真实时间求梯度后再次平滑，加速度由滤波后的速度
按真实时间求梯度，不对原始位置直接二阶差分。实际滤波参数另存
`filter_parameters.json`。

主要定义如下：

- 响应延迟：command send 到速度大于 YAML 阈值且连续满足指定帧数的首帧。
- 最大/p95 速度与加速度：分别由滤波后速度和由其求得的加速度计算。
- 加速、减速、停止时间：相对各运动段检测到的运动开始/峰值速度/停止时刻。
- 超调：沿命令起点到终点的有向轴，实际最大投影超过目标距离的正值。
- 稳定时间：进入目标容差球且持续达到 YAML `settle_hold_time_s` 的首时刻。
- 横向误差：位置到命令起终点直线的垂直距离。
- 去程/回程重合 RMSE：按路径进度各重采样到 200 点，将回程反向后计算三维 RMSE。
- 编队形状误差：三机相对编队中心的偏移相对 PRE_HOVER 基准偏移的三维 RMS。
- 三机差异：三机响应延迟、最大速度、峰值加速度、超调和稳定时间的极差。
- 电池：每机起始/最低/结束电压与下降量，以及三机在起始、最低、结束状态的电压极差。

输出包括 `summary.json`、`metrics.csv`、`anomalies.csv` 和以下图片：

`command_timeline.png`、`position_xyz.png`、`velocity.png`、
`acceleration.png`、`response_delay.png`、`formation_error.png`、
`pairwise_distance.png`、`battery_voltage.png`、`dt_jitter.png`、
`outbound_return_overlay.png`。

## 6. 实机前检查

- 确认只运行一个 trial，上一份飞行程序和 rosbag 已正确退出。
- 核对 NOKOV 名称为 `nokov1/2/3`，URI 末尾为 `E701/E702/E703`。
- 用 `ros2 topic hz /poses` 和 `ros2 topic echo --once /nokov1/status` 检查数据。
- 检查三机电池、螺旋桨、方向、吊点、绳长、负载固定和起始间距。
- 确保 1.5 m 路径、编队外廓和降落区无人员与障碍物。
- 对负载实验人工确认负载离地高度和摆动空间；当前程序无法判断负载刚体。
- 确认独立 emergency 终端可用，操作者保持可立即停机的位置。
- 先启动 rosbag，再启动飞行；结束后正常 Ctrl-C rosbag，并检查 CSV queue drop_count。

## 7. 当前话题无法提供的数据

- 固件内部每个时刻的完整期望位置/速度/加速度；当前仅真实记录命令端点、
  duration 和七阶 trajectory 系数，不伪造固件瞬时期望轨迹。
- 电机 RPM/推力、电机或总电流、ESC 动态以及真实负载力/绳张力。
- 无线包到达固件和固件真正开始执行命令的时间戳。
- NOKOV 每个刚体独立采集时间、tracking quality/遮挡质量指标。
- 负载位姿、摆角和绳张力（因为本轮明确不介入负载刚体）。
- transport timing/diagnostics 数据仅在对应 observer 节点实际发布时存在。

本机缓存的 firmware Log TOC 已确认存在 `ctrltarget.x/y/z`、
`ctrltarget.vx/vy/vz`、`ctrltarget.ax/ay/az` 和 `posCtl.targetX/Y/Z`。本次配置
中的 2 Hz 方案只是禁用状态的建议，未创建 log block，也未占用额外无线带宽。

## 8. 无线带宽风险

三机已有 pose/status、动捕外部位置和控制通信；增加 firmware logging 会继续
占用同一无线链路，并可能恶化已有广播接收率、延迟和控制时序。因此本轮只记录
现有 ROS topic。只有先实测无线利用率、确认 TOC 字段与带宽余量后，才考虑单独
批准 2 Hz 的低频目标字段记录；不要一次加入多个高频 log block。
