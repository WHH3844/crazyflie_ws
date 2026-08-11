# crazyflie_bi_apf_rrt

面向 Crazyswarm2、NOKOV/XINGYING 和静态箱形障碍物的单机/多机任务包。它提供两类任务：

- 飞到障碍物前的安全停止点，悬停 **5.0 秒**，随后原地垂直降落；
- 飞到障碍物前，再沿规划出的安全航点绕过障碍物，到达目标点后原地垂直降落。

两类任务各有单机和多机入口。障碍物既可以使用 YAML 中的固定坐标，也可以使用 NOKOV/XINGYING 发布的多个刚体位姿；当前 mocap 配置已经写入组成凹形的 `obstacle1/2/3` 三张凳子。

`stop_*` 与 `avoid_*` 是两个独立任务，绝不会在一次飞行中把“悬停后降落”和“悬停后继续绕障”串起来。当前三凳 mocap 配置飞行高度为 `0.40 m`。

两份固定障碍实机模板默认 `operation.dry_run: false`。三凳单机和多机配置当前均为 `dry_run: true`，用于复核刚移动后的障碍坐标、小场地路线，以及分离后的 `0.10 m` 红色紧急轮廓和 `0.17 m` 橙色规划轮廓；将已验证副本改为 false 后，多机入口才会在全部门禁通过后等待一次精确的大写 `FLY`。

> **安全提示**
>
> `mission_mocap_multi.yaml` 当前为 dry-run，不会显示 `FLY` 或发送 Arm。只有把同一个已验证副本显式改为 `dry_run: false` 后，输入 `FLY` 才会发送 Arm、Takeoff、绝对位置 `goTo`、Land 和 Disarm 指令。没有完成坐标、URI、障碍尺寸、整条航路和降落区检查时不要切换。`/all/emergency` 会立即停桨并使飞机掉落，只能用于迫近人员、即将碰撞、翻滚或严重失控等直接危险。

## 实现范围与论文关系

本包受到论文 *A BI-APF-RRT and Affine Transformation Framework for Multi-UAV Adaptive Formation and Obstacle Avoidance* 启发，但它是针对现有 Crazyswarm2 接口的工程化实现，**不是论文逐式复现**。

当前实现的范围是：

- 在固定飞行高度上规划二维 `XY` 路径；
- 使用静止、已知尺寸、仅含 yaw 姿态的三维箱体表示障碍物；
- 当飞行高度平面与障碍物的竖直范围相交时，将其 yaw 旋转矩形投影到 `XY` 平面参与碰撞检查；
- 使用目标偏置、双向树、APF 引导和随机后备方向生成一条可行路径；
- 对路径做碰撞保持的 shortcut、稠密化和逐段复检；
- 多机以编队质心规划路径；编队不随路径旋转时，把障碍物按各机质心偏移的相反方向平移为 configuration-space copies，再转换为每架飞机的绝对位置航点；
- 可选地根据障碍距离做简化的等比例编队压缩，并在起飞前检查每架飞机的完整扫掠线段和机间距。
- 在 RViz 中同时发布质心路线、每架飞机的彩色计划轨迹、实际动捕轨迹、任务关键点和编队快照；
- 为 stop 和 avoid 分别保存论文式 PNG/SVG，包含实体/安全障碍轮廓、逐机轨迹、编队尺度和最小机间距。实飞结束后的图可叠加安全检查通过的实际动捕轨迹。

当前实现**不声称**具备以下能力：

- 不是三维规划器，不能自动选择从障碍物上方或下方飞越；
- 不处理未知障碍物或移动障碍物；NOKOV 障碍刚体发生超时或移动时只会触发中止/恢复；
- 不实现论文中的真实三次 B 样条，shortcut 后的航点仍由 Crazyflie 高层 `goTo` 分段执行；
- 不实现论文的双积分器动力学、Leader-Follower 拉普拉斯控制或分布式共识控制；
- 不实现一般的非均匀缩放、剪切或完整仿射变形；当前可选变形只是旋转加等比例缩放这一子集；
- 不保证最优性、渐近最优性、动力学可行性或论文实验结果的复现。

### 对论文疑似公式歧义的工程解释

论文部分公式的排版或变量定义存在歧义。下面不是断言论文错误，而是说明本实现采用了符合正文目的和安全直觉的解释。

| 论文位置 | 歧义 | 本实现采用的解释 |
|---|---|---|
| 式 (5) | 打印条件看起来会在远离障碍物时加入 `F_random`，与“逃离局部极小值”的文字说明不一致 | 近障碍时才产生排斥；APF 方向和普通 RRT 方向不能安全扩展时，才继续尝试随机/侧向后备方向 |
| 式 (7) | 打印为 `d_min > gamma` 时 `sc=d_min/gamma`、否则为 1，会造成远处放大、近处不压缩 | 可选缩放采用近处 `clip(d_clear/gamma, s_min, 1)`，远离障碍时恢复 1 |
| 式 (6) | 矩阵实际写成 `diag(sc, sc)`，与正文所称非均匀缩放、剪切不一致 | 只称为等比例压缩，不声称完成各向异性缩放或剪切 |
| 路径切线角 | 文中写作类似 `atan2(delta_x, delta_y)` | 编队几何切线使用常规 `atan2(delta_y, delta_x)`；飞行指令 yaw 保持为 `0.0`，不依赖该式 |
| 平滑与最优性 | 论文没有给出完整伪代码、步长、增益和碰撞分辨率 | 所有数值都由 YAML 显式给定；只报告“找到并复检过的可行路径”，不报告“最优路径” |

## 两类任务与四个入口

| ROS 2 入口 | 飞机数量 | 行为 |
|---|---:|---|
| `stop_single` | 恰好 1 架 | 到主障碍物前的安全停止点，固定悬停 5.0 秒，降落、Disarm |
| `stop_multi` | 至少 2 架 | 编队到安全停止点，固定悬停 5.0 秒，降落、Disarm |
| `avoid_single` | 恰好 1 架 | 到障碍物前，按 BI-APF-RRT-Connect 航点绕行到目标，降落、Disarm |
| `avoid_multi` | 至少 2 架 | 为质心规划绕障路径，生成并复检每架飞机的绝对航点，执行后降落、Disarm |

`stop_*` 不运行 RRT；它分别检查每架飞机从起点朝目标平移时与各障碍膨胀边界的首次接触，取最早接触位置，再把质心后退 `stop_standoff_m` 得到停止点。`avoid_*` 先到同一障碍前区域，再执行绕障路径；可选的 `approach_hover_s` 只是过渡停留，当前三凳 mocap 配置为 `0.0`，不会执行独立悬停任务。

stop 图只包含起点、障碍前停止点和5秒悬停/降落语义；avoid 图才包含障碍前点、绕障段和最终目标，两类图和两类执行入口均强制分离。

实机入口使用六阶段日志显示进度。初检通过后只提示一次 `FLY`；等待输入期间后台持续处理 pose、status 和障碍刚体回调。输入后若最终门禁通过，程序不会再要求按键，而会完成整项任务。

飞行对象始终受 `robot_names` 限制。若选中集合与 Crazyswarm2 服务端的全部 enabled 飞机**完全相同**，共同的 Takeoff 和 Land 使用 `allcfs` 广播以获得更一致的起降时序；若还存在未选中的 enabled 飞机，则改为只向选中飞机逐机快速下发，避免广播带起或降落未选飞机。Arm/Disarm 仍逐机请求并检查响应。

每架飞机的绝对目标可能不同，因此所有编队平移、绕障和变阵 `goTo` 始终逐机调用 `cf.goTo(..., relative=False)`，同一航段使用相同时长。这不是严格的时钟同步多轨迹启动。多机的无线外部位姿注入仍由 Crazyswarm2 服务端广播，因此上述控制策略不能消除三机动捕广播负载问题。

每段指令时间按下面的保守规则计算：

```text
duration = max(min_segment_duration_s,
               2.2 * 本段所有飞机最大位移 / cruise_speed_mps)
```

`2.2` 用于给 Crazyflie 高层平滑 `goTo` 速度曲线留出加减速时间，因此 `cruise_speed_mps` 应理解为近似峰值速度上限，而不是整段平均速度或动力学保证。到达目标后还会等待 `settle_time_s`。

## 算法与执行流程

一次任务按以下顺序执行：

1. 读取并完整校验任务 YAML。
2. 从正在运行的 Crazyswarm2 服务端发现飞机，只选择单机/多机入口允许的目标集合，并核对 `expected_uris`。
3. 实机从 `/<name>/pose` 取得起始位置；只有仿真配置允许回退到 `crazyflies.yaml` 的 `initial_position`。
4. 解析固定障碍，或从 `/poses` 收集静止的 NOKOV 刚体样本并冻结其中位数位姿。
5. 计算编队质心、名义偏移和障碍物前的 staging point。
6. `stop_*` 生成停止路径；`avoid_*` 在 `rotate_with_path: false` 时按每架飞机的 offset 平移障碍物，建立质心 configuration-space copies，先检查直线，受阻时运行目标偏置的双向 APF-RRT-Connect。
7. RRT 路径只接受碰撞自由的 shortcut 线段，随后稠密化，并再次检查每个点和每条线段。
8. 将质心路径转换为逐机绝对航点；复检工作区、箱体膨胀边界、每架飞机的扫掠线段以及任意两机的最小扫掠距离。
9. 发布障碍、质心及逐机计划 Path、关键点、编队快照和静态 TF，并按配置保存独立的 stop/avoid 论文式 PNG/SVG。
10. `dry_run: true` 时到此结束，绝不 Arm；否则在后台持续 spin ROS 回调，同时等待操作者输入唯一一次精确的 `FLY`。
11. 收到 `FLY` 后先继续刷新 0.5 秒，再核对 URI、status、飞机 pose、三个障碍健康、起点漂移及起飞前最小机间距；任一项失败都会在 Arm 前中止。`max_start_drift_m` 超限时必须重新运行并重规划。
12. 二次门禁通过后自动逐机 Arm；若选中集合等于全部 enabled 飞机则广播同步起飞/降落，否则逐机快速下发起降；`goTo` 始终逐机按同一航段时长执行。安全检查通过的新动捕帧会同步记录为实际轨迹。落地阶段取得三个连续低高度样本后才确认 Disarm，随后保存计划/实际叠加图；中途没有第二次人工确认。异常时先尝试受控降落和逐机 Disarm。

碰撞膨胀的基础裕量为：

```text
vehicle_radius_m + obstacle_clearance_m
```

停止点按每架飞机的真实 world-frame 编队偏移求最早接触，并额外后退 `stop_standoff_m`；不会先把非圆形编队替换成一个大圆。

对于默认的 `rotate_with_path: false`，若第 `i` 架飞机相对质心的固定偏移为 `xi`，飞机位置就是 `q + xi`。程序把原障碍平移 `-xi`，使“飞机与障碍碰撞”等价为“质心 `q` 与平移副本碰撞”；同时保留原障碍副本。启用等比例压缩时，会在允许的缩放区间建立多组平移副本，并只增加半个缩放采样步长对应的覆盖量。这比无条件使用最大编队圆半径膨胀更贴合实际队形，尤其不会因为横向或非圆形编队而过度压缩可行空间。

如果启用 `rotate_with_path: true`，固定平移关系不再成立，质心规划会回退到完整名义编队圆半径膨胀。无论使用哪种质心模型，生成逐机目标后都会针对原始障碍物，按 `vehicle_radius_m + obstacle_clearance_m` 对每架飞机的每个端点和完整连续直线航段做硬碰撞复检，并检查航段中的最小机间距；质心规划通过本身不等于允许起飞。

当前固定障碍实机模板使用 `vehicle_radius_m: 0.07`、`obstacle_clearance_m: 0.10`、`stop_standoff_m: 0.10`。三凳动捕模板在本次首航段实测到约 `0.035 m` 横向跟踪偏差后，使用 `vehicle_radius_m: 0.07`、规划附加净空 `obstacle_clearance_m: 0.10`、实时紧急附加净空 `emergency_obstacle_clearance_m: 0.03` 和显式 `tracking_reserve_m: 0.07`。因此红色实时紧急轮廓总计 `0.10 m`，橙色规划轮廓总计 `0.17 m`；程序禁止规划轮廓侵占这 `0.07 m` 跟踪储备。两份多机模板还使用飞行中 `min_pair_distance_m: 0.25` 和只在起飞前使用的 `min_start_pair_distance_m: 0.45`，落地确认使用 `touchdown_tolerance_m: 0.10`。这些只是当前实验模板值，**不是对任意机型、保护圈、Marker 支架、动捕精度或场地都安全的通用常数**。应按桨叶/保护圈最大水平包络、定位抖动与延迟、障碍尺寸误差、气流和制动误差重新测量并留裕量；单机模板中的成对距离字段不参与单机成对检查。

## 目录结构

```text
crazyflie_bi_apf_rrt/
├── config/
│   ├── crazyflies_sim_single.yaml
│   ├── crazyflies_sim_multi.yaml
│   ├── mission_fixed_single.yaml
│   ├── mission_fixed_multi.yaml
│   ├── mission_mocap_single.yaml
│   ├── mission_mocap_multi.yaml
│   ├── mission_sim_single.yaml
│   ├── mission_sim_multi.yaml
│   ├── three_stools_pose_snapshot.yaml
│   └── bi_apf_rrt.rviz
├── launch/
│   └── simulation.launch.py
├── crazyflie_bi_apf_rrt/
│   ├── config.py              # YAML 读取和约束校验
│   ├── obstacle_source.py     # fixed/NOKOV 障碍位姿解析与静止性监控
│   ├── geometry.py            # yaw-OBB、膨胀和点/线段碰撞
│   ├── planner.py             # BI-APF-RRT-Connect、shortcut、densify
│   ├── formation.py           # 质心编队变换与逐机扫掠复检
│   ├── visualization.py       # 质心/逐机计划与实际轨迹、Marker、TF
│   ├── paper_plot.py          # stop/avoid 独立的论文式 PNG/SVG
│   ├── runtime.py             # 选机、状态门禁、逐机飞行与恢复
│   ├── mission.py             # stop/avoid 共用任务流程
│   └── entrypoints.py         # 四个 ROS 2 入口
├── test/
│   ├── test_config.py
│   ├── test_formation.py
│   ├── test_geometry.py
│   ├── test_obstacle_source.py
│   ├── test_paper_plot.py
│   ├── test_planner.py
│   ├── test_visualization.py
│   └── test_runtime.py
├── package.xml
├── setup.py
└── setup.cfg
```

## 障碍物坐标来源

### 方案 A：固定坐标 `source: fixed`

适用于障碍物已经用卷尺、全站仪或动捕刚体测量过，并且任务期间绝对不会移动的场景。它不要求为障碍物持续提供动捕位姿，但真实 Crazyflie 本身仍需要定位。

```yaml
primary_obstacle: obstacle1
obstacles:
  - name: obstacle1
    source: fixed
    center_xyz: [1.20, 0.00, 0.50]
    yaw_rad: 0.0
    geometry_yaw_offset_rad: 0.0
    size_xyz: [0.40, 0.80, 1.00]
    center_offset_xyz: [0.0, 0.0, 0.0]
```

坐标和尺寸单位均为米，yaw 单位为弧度。`size_xyz` 是障碍物本体坐标轴上的完整尺寸，不是半尺寸。

配置采用以下中心换算：

```text
p_geometry_center = p_input_origin
                    + Rz(raw_yaw) * center_offset_xyz
geometry_yaw = wrap(raw_yaw + geometry_yaw_offset_rad)
```

如果 `center_xyz` 已经是实体几何中心，则把 `center_offset_xyz` 设为 `[0, 0, 0]`。如果 `center_xyz` 是测量基准点或曾经的刚体原点，则 `center_offset_xyz` 必须写成从该原点指向几何中心的**输入/刚体本体系**偏移。`geometry_yaw_offset_rad` 是从输入轴到实体箱体轴的固定标定角；输入轴已沿实体长轴时保持 `0.0`。不能只填写一个 XYZ 点而省略实体尺寸。

### 方案 B：NOKOV/XINGYING 刚体 `source: mocap`

本程序**不能替你在 XINGYING 中创建刚体**，也不能远程修改 NOKOV 工程。必须先在厂商软件中人工完成：

1. 将障碍物固定，确认任务期间不会移动。
2. 在障碍物上牢固安装不易与无人机混淆的反光 Marker 组合。
3. 在 XINGYING 中创建刚体；单箱示例名称为 `obstacle1`，当前三凳场景必须分别命名为 `obstacle1`、`obstacle2`、`obstacle3`。
4. 定义刚体原点和本体 `+X/+Y/+Z` 轴；记录原点到障碍物几何中心的本体系偏移，以及刚体 `+X` 到凳子长轴的固定 yaw 外参。
5. 开启 VRPN 刚体输出，单位设为米。
6. 确认 ROS `/poses` 中出现全部所需名称；当前三凳场景必须同时出现 `obstacle1/2/3`。确认其 `frame_id` 为 `world`，位置、yaw 和坐标轴方向正确。
7. 实测障碍物沿实体轴的完整 `size_xyz`，把平移、转角外参分别写入 `center_offset_xyz`、`geometry_yaw_offset_rad`。

当前碰撞体只建模 yaw，因此障碍物应保持直立，刚体 `+Z` 应与 world `+Z` 对齐；明显的 roll/pitch 不属于本程序的规划模型。

下面只是单箱格式示例，不是当前三凳现场值：

```yaml
primary_obstacle: obstacle1
obstacles:
  - name: obstacle1
    source: mocap
    rigid_body_name: obstacle1
    size_xyz: [0.40, 0.80, 1.00]
    center_offset_xyz: [0.0, 0.0, 0.0]
    geometry_yaw_offset_rad: 0.0
    sample_count: 60
    sample_timeout_s: 5.0
    max_age_s: 0.25
    max_position_span_m: 0.02
    max_yaw_span_rad: 0.10
    max_live_drift_m: 0.03
```

程序会收集最近的 `sample_count` 个有效样本。只有样本的位置跨度和 yaw 跨度均在门限内时，才用中位数冻结障碍物几何中心与 yaw。若 `operation.monitor_obstacle_in_flight: true`，飞行中刚体数据超时或相对冻结位置漂移超限会触发恢复流程。

不要把 `obstacle1` 作为假飞机写入 `crazyflies.yaml`。`crazyflies.yaml` 只描述无线连接的飞机；障碍物属于任务 YAML，并由 `/poses` 或固定坐标提供。

### NOKOV 数据检查命令

启动 Crazyswarm2 后，在飞行前检查：

```bash
ros2 topic hz /poses
```

观察频率后按 `Ctrl-C`，再检查一帧内容：

```bash
ros2 topic echo /poses --once --qos-reliability best_effort
```

当前三凳应逐个检查原始动捕 TF（每条确认后按 `Ctrl-C` 再运行下一条）：

```bash
ros2 run tf2_ros tf2_echo world obstacle1_mocap
ros2 run tf2_ros tf2_echo world obstacle2_mocap
ros2 run tf2_ros tf2_echo world obstacle3_mocap
```

当前仓库的动捕配置使用 `{name}_mocap` 格式。如果现场修改过 `topics.tf.child_frame_id`，TF 名称也会随之改变。

### 当前三凳凹形的实测记录

2026-08-09 从 `/poses` 连续读取了 271 帧（约 90 Hz）。根据您确认的实体关系——`obstacle2` 长宽互换、`obstacle1/3` 平行、上下两个角与后壁角相接——以 obstacle2 为锚标定刚体到实体箱体的外参：

| 刚体 | 原始刚体 XYZ / yaw | `size_xyz` | `center_offset_xyz` / yaw offset | 规划几何中心 / yaw |
|---|---|---|---|---|
| `obstacle1` | `[0.322994,0.672425,0.458447]` / `-0.003422` | `[0.33,0.23,0.45]` | `[0.005645,-0.006730,-0.225]` / `0.007601` | `[0.328616,0.665675,0.233447]` / `0.004179` |
| `obstacle2` | `[0.609784,0.386848,0.477965]` / `0.004179` | `[0.23,0.33,0.45]` | `[0,0,-0.225]` / `0` | `[0.609784,0.386848,0.252965]` / `0.004179` |
| `obstacle3` | `[0.468780,0.186360,0.458637]` / `2.231636` | `[0.33,0.23,0.45]` | `[0.020899,0.158328,-0.225]` / `0.914136` | `[0.330957,0.105680,0.233637]` / `-3.137413` |

`obstacle3` 的几何 yaw 与前两者相差 π，矩形方向完全平行。两处角接点约为 `[0.494095,0.551366]`、`[0.495475,0.221369] m`；组合 world AABB 约 `0.562335 × 0.791372 m`，最大外宽约 0.79 m。凹口沿 obstacle2 的本体 `-X` 方向，朝当前三机起始质心 `[-0.793487,0.268966,0.042270] m`；obstacle2 继续作为后壁和 `primary_obstacle`。

这些 XY/yaw 外参是用当前刚体快照、实测 `0.33 × 0.23 × 0.45 m` 尺寸和“严格角接”约束反算的场景标定，不是新的独立卷尺测量；尤其 obstacle3 的中心校正约 0.160 m。首次必须用 dry-run/RViz 对照实体四角。完整记录位于 `config/three_stools_pose_snapshot.yaml`；程序不会把它当任务配置读取，每次仍从 `/poses` 各采集 60 帧并应用任务 YAML 中的外参。重建任一刚体、改变 Marker 坐标轴或移动三凳后，这组外参立即失效，必须重新标定。

## 配置文件选择

| 文件 | 用途 | 默认行为 |
|---|---|---|
| `mission_fixed_single.yaml` | `nokov1` 单机、固定障碍实机模板 | `dry_run: false`；初检后等待一次 `FLY`，再自动完成任务 |
| `mission_fixed_multi.yaml` | `nokov1/2/3` 多机、固定障碍实机模板 | `dry_run: false`；初检后等待一次 `FLY`，再自动完成任务 |
| `mission_mocap_single.yaml` | `nokov1`、三凳凹形 `obstacle1/2/3` | 当前 `dry_run: true`；确认现场路径后改 false |
| `mission_mocap_multi.yaml` | `nokov1/2/3`、三凳凹形 `obstacle1/2/3` | 当前 `dry_run: true`；复核新障碍位置和小场地路线后再改 false |
| `mission_sim_single.yaml` | 单机仿真任务 | `dry_run: false`；不询问 `FLY`，自动执行 |
| `mission_sim_multi.yaml` | 三机仿真任务 | `dry_run: false`；不询问 `FLY`，自动执行 |
| `crazyflies_sim_single.yaml` | 一架仿真机 `cf1` | 不适用 |
| `crazyflies_sim_multi.yaml` | 三架仿真机 `cf1/cf2/cf3` | 不适用 |

当前两个 sim 任务仍使用一个固定箱体，只验证通用算法和执行链路，不复现三凳凹形布局；三凳现场几何必须用上述 mocap 配置做 dry-run/RViz 检查。

四份实机模板已经明确写入 `nokov` 名称和当前仓库记录的 URI，不再依赖“空列表自动选择第一架/全部飞机”。这些 URI 只是模板，仍必须与现场实体机逐架核对；特别注意后文所述 `nokov2/nokov3` 历史映射冲突。

配置加载器对“`dry_run: false` 且 `require_live_pose: true`”的正式实机配置采用 fail-closed 校验：必须明确填写非空 `robot_names`，`expected_uris` 必须覆盖所有选中飞机，并且必须启用 `require_status`、唯一一次 `FLY` 确认和起飞前 Arm。缺少其中任一项会在配置加载阶段报错并禁止进入规划/Arm，不能通过删掉名称或 URI 来跳过门禁。仿真配置以 `require_live_pose: false` 使用 `initial_position`，不套用这组实机强制项。

不要直接把仿真任务 YAML 用于真机；它们故意关闭了实时 pose/status/Arm 门禁并关闭人工确认。

## 构建与测试

在工作区根目录执行：

```bash
cd /home/nav/crazyswarm2
source /opt/ros/humble/setup.bash

rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

只修改本包 Python、launch 或 YAML 后，可快速重建：

```bash
cd /home/nav/crazyswarm2
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select crazyflie_bi_apf_rrt
source install/setup.bash
```

运行纯算法测试：

```bash
colcon test --packages-select crazyflie_bi_apf_rrt --event-handlers console_direct+
colcon test-result --verbose
```

每个新终端都必须重新 source：

```bash
source /opt/ros/humble/setup.bash
source /home/nav/crazyswarm2/install/setup.bash
```

## Dry-run：手动开启，只规划，不 Arm

固定障碍实机模板默认 `operation.dry_run: false`；当前三凳单机和多机配置均为 true。dry-run 会连接正在运行的 Crazyswarm2 服务端、发现飞机、读取 pose/status、解析障碍、规划并发布 RViz 内容，但在任何 Arm 请求之前返回，也不会出现 `FLY` 提示。

> Dry-run 不会转动电机，但 Crazyswarm2 服务端仍会连接 CrazyRadio 和飞机。第一次实机 dry-run 仍应拆下桨叶。

先按后面的“实机三终端流程”启动服务端。另一个终端中执行：

```bash
source /opt/ros/humble/setup.bash
source /home/nav/crazyswarm2/install/setup.bash

BI_APF_SHARE="$(ros2 pkg prefix crazyflie_bi_apf_rrt)/share/crazyflie_bi_apf_rrt"

# 先复制，再编辑这个副本：核对全部现场参数，并把 operation.dry_run 改为 true
cp "$BI_APF_SHARE/config/mission_fixed_single.yaml" \
  /绝对路径/你的_mission_fixed_single.yaml

ros2 run crazyflie_bi_apf_rrt stop_single --ros-args \
  -p config_file:=/绝对路径/你的_mission_fixed_single.yaml
```

多机固定坐标 dry-run：

```bash
ros2 run crazyflie_bi_apf_rrt avoid_multi --ros-args \
  -p config_file:=/绝对路径/你的_mission_fixed_multi.yaml
```

NOKOV 三凳 `obstacle1/2/3` 多机 dry-run：

```bash
ros2 run crazyflie_bi_apf_rrt avoid_multi --ros-args \
  -p config_file:=/绝对路径/你的_mission_mocap_multi.yaml
```

做 dry-run 时应复制对应 YAML 并把实验副本明确设为 `dry_run: true`。单机使用 `mission_mocap_single.yaml`，多机使用 `mission_mocap_multi.yaml`；当前两份源码配置本身也是 true。省略 `config_file` 会落到单箱 fixed 模板，不能用于三凳场景。

确认日志中的逐机航点、缩放范围、障碍中心/尺寸/yaw、路径净距和 RViz 场景完全正确后，才把**同一个已验证副本**的 `operation.dry_run` 改回 `false`。实飞仍会等待唯一一次 `FLY`，不会因为关闭 dry-run 而跳过人工确认。

## 单机与多机仿真

仿真任务配置默认会自动起飞，不要求输入 `FLY`。一次只运行一条命令；结束后按 `Ctrl-C` 并等待旧节点退出，再启动下一项。

`crazyflie_sim` 运行时需要能够导入 Crazyflie 固件构建目录中的 `cffirmware`。每个仿真终端都应把自己的 `crazyflie-firmware/build` 加入 `PYTHONPATH`；本机当前实际路径 `/home/nav/crazyflie-firmware/build` 只是示例，若固件仓库位于别处必须替换。建议先显式验证导入：

```bash
cd /home/nav/crazyswarm2
source /opt/ros/humble/setup.bash
source install/setup.bash

export PYTHONPATH="/home/nav/crazyflie-firmware/build${PYTHONPATH:+:$PYTHONPATH}"
python3 -c 'import cffirmware; print(cffirmware.__file__)'

BI_APF_SHARE="$(ros2 pkg prefix crazyflie_bi_apf_rrt)/share/crazyflie_bi_apf_rrt"
```

若导入失败，先按 Crazyflie firmware/SITL 的构建流程生成该 `build` 目录；仅构建 ROS 2 工作区不会自动替你生成 `cffirmware`。

### 单机：障碍前悬停 5 秒后降落

```bash
ros2 launch crazyflie_bi_apf_rrt simulation.launch.py \
  executable:=stop_single \
  crazyflies_yaml_file:="$BI_APF_SHARE/config/crazyflies_sim_single.yaml" \
  mission_config_file:="$BI_APF_SHARE/config/mission_sim_single.yaml"
```

### 单机：绕过障碍物

```bash
ros2 launch crazyflie_bi_apf_rrt simulation.launch.py \
  executable:=avoid_single \
  crazyflies_yaml_file:="$BI_APF_SHARE/config/crazyflies_sim_single.yaml" \
  mission_config_file:="$BI_APF_SHARE/config/mission_sim_single.yaml"
```

### 三机：障碍前编队悬停 5 秒后降落

```bash
ros2 launch crazyflie_bi_apf_rrt simulation.launch.py \
  executable:=stop_multi \
  crazyflies_yaml_file:="$BI_APF_SHARE/config/crazyflies_sim_multi.yaml" \
  mission_config_file:="$BI_APF_SHARE/config/mission_sim_multi.yaml"
```

### 三机：编队绕过障碍物

```bash
ros2 launch crazyflie_bi_apf_rrt simulation.launch.py \
  executable:=avoid_multi \
  crazyflies_yaml_file:="$BI_APF_SHARE/config/crazyflies_sim_multi.yaml" \
  mission_config_file:="$BI_APF_SHARE/config/mission_sim_multi.yaml"
```

`simulation.launch.py` 默认就是 `avoid_multi`、三机 fleet 和三机任务，因此最后一条也可简写为：

```bash
ros2 launch crazyflie_bi_apf_rrt simulation.launch.py
```

### 仿真的重要限制

Crazyswarm2 当前 `np` 仿真只模拟 Crazyflie 状态，不包含本任务发布的障碍物物理碰撞体。红色立方体只是 RViz Marker；仿真器不会因为飞机穿过 Marker 而产生碰撞力或坠毁。

因此仿真验证的是：

- 配置是否能加载；
- 规划器和几何复检是否通过；
- 高层航点和编队变换是否按预期执行；
- RViz 中的路径与障碍物相对关系是否正确。

它不能代替真实尺寸测量、动捕检查、无线链路检查或实机安全距离验证。

## 实机前必须核对的内容

三凳多机配置当前为 `dry_run: true`；完成本轮 dry-run 后，在把已验证副本改为 false 并输入 `FLY` 前逐项确认：

- `robot_names` 只包含本次准备飞行的飞机；
- `expected_uris` 与每架实体机的实际无线地址逐项一致；
- `route.goal_xyz[2]` 与 `flight.height_m` 完全相等；
- `world` 的 `+X/+Y/+Z` 方向与现场理解一致，`+Z` 向上，单位是米；
- 障碍物几何中心、yaw、本体轴方向、完整 `size_xyz`、`center_offset_xyz` 和 `geometry_yaw_offset_rad` 已经通过实体四角核对；
- 单机路线或至少一架编队成员的平移路线确实穿过 `primary_obstacle`；否则任务会拒绝执行，而不会无意义地“绕障”；
- `workspace_*`、`planner.bounds_xy` 覆盖航路，但没有越出动捕有效区域；
- 已按本机桨叶/保护圈和现场误差复核规划裕量；当前三凳模板红色紧急框为 `0.07 + 0.03 = 0.10 m`，橙色规划框为 `0.07 + 0.10 = 0.17 m`，额外停止距离为 `0.10 m`，飞行中多机最小中心距为 `0.25 m`；这些是本场地参数，不是无条件安全值；
- 多机实际起飞点水平间距达到 `min_start_pair_distance_m`；实机模板为 `0.45 m`，它只用于初检和 `FLY` 后的起飞前复查，不替代飞行中的 `min_pair_distance_m`；
- `emergency_obstacle_clearance_m` 是飞行中实测 pose 的最后硬门槛，`obstacle_clearance_m` 是规划附加净空；`tracking_reserve_m` 强制后者至少比前者大指定数值。当前三凳模板保留 `0.07 m`，用来覆盖本次实测约 `0.035 m` 的横向偏差，不能靠降低紧急门槛让任务继续；
- 飞机在规划完成后没有被搬动；等待 `FLY` 期间 XY 漂移超过模板的 `max_start_drift_m: 0.08` 会在 Arm 前拒绝任务，此时应重新运行并重规划；
- 所有逐机起飞点、航路和最终垂直降落区均无人、无设备、无台阶；
- stop 任务将在障碍物前原地降落，avoid 任务将在 `goal_xyz` 附近原地降落；降落区和地面零高应使 `land_height_m + touchdown_tolerance_m` 的低高度判据有意义；
- `require_live_pose: true`、`require_status: true`、`arm_before_takeoff: true`、`allow_missing_arm_service: false`；
- `require_confirmation: true`，且独立 emergency 操作者和终端已经就绪；
- 电池、桨叶、保护圈、Marker 支架、电机和 CrazyRadio 均完成检查；当前 LOW_POWER 策略是首次出现时告警并继续，不会单独立即中止，因此操作者必须自行评估并尽快安全降落。

## 实机三终端完整流程

以下命令以 ROS 2 Humble、当前工作区和 NOKOV/VRPN 为例。不要同时运行两个任务入口。

### 终端 1：启动 Crazyswarm2 服务端

```bash
source /opt/ros/humble/setup.bash
source /home/nav/crazyswarm2/install/setup.bash
BI_APF_SHARE="$(ros2 pkg prefix crazyflie_bi_apf_rrt)/share/crazyflie_bi_apf_rrt"

ros2 launch crazyflie launch.py \
  backend:=cpp \
  mocap:=True \
  teleop:=False \
  rviz:=True \
  rviz_config_file:="$BI_APF_SHARE/config/bi_apf_rrt.rviz" \
  crazyflies_yaml_file:=/绝对路径/你的_crazyflies.yaml \
  motion_capture_yaml_file:=/绝对路径/你的_motion_capture.yaml
```

保持该终端可见，观察 `Motion capture rate off`、`Low broadcast receive rate`、`High latency`、连接中断、`No updated pose` 等告警。若使用仓库默认的 Crazyflie 和动捕 YAML，可省略最后两个路径参数，但实飞前仍必须检查它们的实际内容。

### 终端 2：准备全局紧急停桨

提前输入以下命令，**不要按回车**：

```bash
source /opt/ros/humble/setup.bash
source /home/nav/crazyswarm2/install/setup.bash

ros2 service call /all/emergency std_srvs/srv/Empty "{}"
```

`/all/emergency` 会立即切断所有选中与未选中飞机的电机，使空中飞机直接掉落。可控异常应优先让任务自动受控降落；只有出现直接危险时才执行 emergency。

### 终端 3：检查、dry-run、再执行任务

先检查服务、状态、位姿和动捕：

```bash
source /opt/ros/humble/setup.bash
source /home/nav/crazyswarm2/install/setup.bash

ros2 service list | rg '/(all|nokov[123])/(arm|land|emergency)'
ros2 topic echo /nokov1/status --once
ros2 topic echo /nokov1/pose --once
ros2 topic echo /poses --once --qos-reliability best_effort
ros2 run tf2_ros tf2_echo world obstacle1_mocap
```

停止 `tf2_echo` 后，先把实验 YAML 手动设为 `dry_run: true`，运行对应入口完成拆桨检查。例如三机 NOKOV 绕障：

```bash
ros2 run crazyflie_bi_apf_rrt avoid_multi --ros-args \
  -p config_file:=/绝对路径/你的_mission_mocap_multi.yaml
```

确认 dry-run 日志和 RViz 后，结束程序，把同一份已验证实验 YAML 的 `operation.dry_run` 改回 `false`，再次执行同一命令。程序会依次输出六阶段日志；前三阶段完成飞机/URI、实时 pose/status、障碍冻结、规划和逐机复检，然后提示：

```text
确认坐标、障碍尺寸、净空、落地区域、URI、急停终端均已检查；输入 FLY 一键执行 Arm、起飞、avoid/multi、降落：
```

只有现场和三个终端均准备好时才输入精确的大写 `FLY`。输入线程在后台等待，主线程每 0.05 秒继续 spin，因此阅读规划和等待确认期间不会主动停止 pose、status 或障碍刚体回调。任何其他输入都会取消任务且不 Arm。

收到 `FLY` 后，程序不会立刻盲目 Arm：先继续刷新 0.5 秒，再复查选中飞机的 URI、未 Arm status、实时飞机 pose、三个障碍健康、起点 XY 漂移和起飞前机间距。如果飞机相对规划起点移动超过 `max_start_drift_m`，或者任一实时门禁失败，任务会在 Arm 前中止；应排除原因后从头运行以重新冻结障碍并规划。二次门禁通过后才自动执行完整任务，中途不会再弹出确认。

典型阶段输出如下，具体 `kind/mode` 和高度随入口、配置变化：

```text
[1/6] 发现并核对任务中的 Crazyflie
[2/6] 等待最新飞机 pose/status
[3/6] 冻结静态障碍坐标、规划并逐机复核
... 输入 FLY 一键执行 Arm、起飞、avoid/multi、降落：
[4/6] FLY 已确认，执行最终状态检查和 Arm
[5/6] 一键起飞至 0.40 m 并执行任务；广播同步起降
[6/6] 任务航段完成，降落并 Disarm
```

若 `robot_names` 恰好等于服务端全部 enabled 飞机，第 5 阶段会显示“广播同步起降”；若服务端还有未选飞机，则显示“逐机快速下发起降（存在未选中的 enabled 飞机）”，以免广播误操作未选机。两种情况下，变化的绝对 `goTo` 航点都始终逐机下发，并为同一航段使用同一个时长。

当前三凳场景的四个入口如下；stop 和 avoid 都必须显式传入 mocap YAML，不能省略 `config_file`：

```bash
# 单机：障碍前悬停 5 秒、降落
ros2 run crazyflie_bi_apf_rrt stop_single --ros-args \
  -p config_file:=/绝对路径/你的_mission_mocap_single.yaml

# 多机：障碍前编队悬停 5 秒、降落
ros2 run crazyflie_bi_apf_rrt stop_multi --ros-args \
  -p config_file:=/绝对路径/你的_mission_mocap_multi.yaml

# 单机：绕障后到目标降落
ros2 run crazyflie_bi_apf_rrt avoid_single --ros-args \
  -p config_file:=/绝对路径/你的_mission_mocap_single.yaml

# 多机：绕障后到目标降落
ros2 run crazyflie_bi_apf_rrt avoid_multi --ros-args \
  -p config_file:=/绝对路径/你的_mission_mocap_multi.yaml
```

`stop_*` 与 `avoid_*` 也都可以配合 fixed 任务 YAML；上面的四条专用于当前三凳刚体。入口的 single/multi 必须与配置中的飞机数量一致。

飞行期间程序持续检查：

- `/<name>/status` 是否新鲜，是否 locked、tumbled 或意外 Disarm；`LOW_POWER` 首次出现时记录一次警告，但不会单独立即触发自动中止；
- `/<name>/pose` 是否新鲜、是否越出工作区；
- 多机实时距离是否低于 `min_pair_distance_m`；
- 飞机实测中心到障碍边界是否低于 `vehicle_radius_m + emergency_obstacle_clearance_m`；
- NOKOV 障碍刚体是否超时或相对冻结位置发生漂移。

正常完成时，stop 任务明确在障碍物前悬停 **5.0 秒**；该时长由任务代码固定，不会被仿真 YAML 中较短的 `approach_hover_s` 替代。随后程序垂直降落，并要求连续三个实时高度样本都不高于 `land_height_m + touchdown_tolerance_m`，才继续确认所选飞机 Disarm。这是基于动捕高度的低高度确认，不是实体接触传感器。

## RViz、Marker 与 TF

本包提供 `config/bi_apf_rrt.rviz`，Fixed Frame 已设为 `world`，并自动订阅稳定的绝对话题：

```text
/bi_apf_rrt/mission_markers
/bi_apf_rrt/centroid_path
/bi_apf_rrt/planned_paths/<name>
/bi_apf_rrt/actual_paths/<name>
```

`mission_markers` 一次显示实体障碍、质心线、逐机计划/实际彩色轨迹、START/PRE-OBSTACLE/GOAL 和编队快照；独立 Path 话题便于记录 rosbag 或在 RViz 中单独调整样式。stop 不发布 GOAL 语义，avoid 才发布绕障终点。

仿真 launch 默认使用这份 RViz 配置。实机启动 Crazyswarm2 时可显式指定：

```bash
BI_APF_SHARE="$(ros2 pkg prefix crazyflie_bi_apf_rrt)/share/crazyflie_bi_apf_rrt"

ros2 launch crazyflie launch.py \
  backend:=cpp mocap:=True teleop:=False rviz:=True \
  rviz_config_file:="$BI_APF_SHARE/config/bi_apf_rrt.rviz"
```

检查全部轨迹话题：

```bash
ros2 topic list | rg '/bi_apf_rrt/(mission_markers|centroid_path|planned_paths|actual_paths)'
```

程序发布的冻结几何中心 TF 为：

```text
world -> obstacle_obstacle1_fixed
world -> obstacle_obstacle2_fixed
world -> obstacle_obstacle3_fixed
```

NOKOV 原始刚体 TF 通常为：

```text
world -> obstacle1_mocap
world -> obstacle2_mocap
world -> obstacle3_mocap
```

两组 TF 可以不同：`obstacle*_mocap` 是厂商刚体原点和原始轴，`obstacle_obstacle*_fixed` 是应用 `center_offset_xyz`、`geometry_yaw_offset_rad` 并经过静止样本冻结后的障碍物几何中心与实体轴。RViz 轨迹是计划/实测中心线；真正的碰撞允许区域仍由起飞前逐段数值复检决定，不能只凭线条看起来没有相交就起飞。

## 论文式轨迹图

当前两份三凳 mocap 配置启用了自动导出，目录为：

```text
/home/nav/crazyswarm2/mission_figures
```

规划完成后立即生成带时间戳的 `*_planned.png` 和 `*_planned.svg`。真实任务完成或异常恢复结束后，如果已经采集到实际轨迹，还会生成 `*_actual.png` 和 `*_actual.svg`。绘图回调只接收通过位姿、工作区、障碍紧急距离和机间距检查的新动捕帧；绘图或 RViz 发布异常最多告警并关闭记录，不会更改航点、延时飞行控制或触发急停。

每张图上半部分包含实体 yaw-OBB、红色实时紧急轮廓、可选的橙色规划净空轮廓、质心路线、各机计划线、可选实际线、任务关键点和编队快照；下半部分包含沿质心累计路程的编队 scale 与最小机间距。它是离散安全航点的论文式结果图，不代表代码实现了三次 B 样条。

## 参数表

任务入口只声明一个主要 ROS 参数；其余任务参数统一来自 YAML，节点启动后不支持在线热改规划参数。

| ROS 参数 | 含义 |
|---|---|
| `config_file` | 任务 YAML 的绝对路径；省略时按入口模式使用安装目录中的 `mission_fixed_single.yaml` 或 `mission_fixed_multi.yaml`，它们默认 `dry_run: false`，因此仍会在飞行前等待 `FLY` |
| `use_sim_time` | 仿真 launch 自动设为 `true`；实机保持 `false` |

`simulation.launch.py` 的 launch 参数为：

| launch 参数 | 默认值 | 含义 |
|---|---|---|
| `executable` | `avoid_multi` | 四个入口之一：`stop_single`、`stop_multi`、`avoid_single`、`avoid_multi` |
| `crazyflies_yaml_file` | `crazyflies_sim_multi.yaml` | 仿真 fleet YAML；必须与 single/multi 入口匹配 |
| `mission_config_file` | `mission_sim_multi.yaml` | 传给任务节点的 YAML；必须与 fleet 和入口匹配 |
| `rviz` | `True` | 是否随 Crazyswarm2 仿真启动 RViz；无图形环境可设为 `False` |
| `rviz_config_file` | `bi_apf_rrt.rviz` | 自动显示障碍、质心、逐机计划/实际轨迹和关键点的本包 RViz 配置 |

### 顶层与路线

| YAML 参数 | 单位/类型 | 含义与约束 |
|---|---|---|
| `world_frame` | 字符串 | 默认 `world`；必须与无人机和 `/poses` 坐标系一致 |
| `robot_names` | 字符串列表 | 明确选择飞机；单机入口必须最终得到 1 架，多机入口至少 2 架；空列表回退只供 dry-run/仿真兼容，正式实机配置会拒绝空列表 |
| `expected_uris` | 映射 | `name: radio://...` 硬核对；正式实机配置必须覆盖全部 `robot_names`，缺失会在配置加载时拒绝 |
| `route.goal_xyz` | m，三元数组 | 绕障终点/路线方向参考；其 z 必须严格等于 `flight.height_m` |
| `primary_obstacle` | 字符串 | 必须对应 `obstacles` 中的名称，且至少一架编队成员的起点到目标平移路线必须与其膨胀区域相交 |
| `obstacles` | 列表 | 一个或多个静止箱形障碍；规划和逐机复检会考虑全部障碍 |

### 每个障碍物 `obstacles[]`

| YAML 参数 | 适用来源 | 单位/类型 | 含义 |
|---|---|---|---|
| `name` | 全部 | 字符串 | 任务内唯一名称 |
| `source` | 全部 | `fixed` / `mocap` | 坐标来源 |
| `center_xyz` | fixed | m，三元数组 | 固定测量原点；若本身就是几何中心则 offset 设零 |
| `yaw_rad` | fixed | rad | 障碍本体相对 world 绕 `+Z` 的 yaw |
| `rigid_body_name` | mocap | 字符串 | `/poses` 中厂商刚体名，例如 `obstacle1` |
| `size_xyz` | 全部 | m，正三元数组 | 沿障碍本体轴的完整长、宽、高，不能省略 |
| `center_offset_xyz` | 全部 | m，三元数组 | 从输入原点到实体几何中心的输入/刚体本体系偏移；按原始 yaw 旋转到 world |
| `geometry_yaw_offset_rad` | 全部 | rad | 输入/刚体 `+X` 到实体箱体 `+X` 的固定 yaw 标定；最终 yaw 为二者之和 |
| `sample_count` | mocap | 整数，至少 3 | 冻结位姿需要的连续有效样本数 |
| `sample_timeout_s` | mocap | s | 等待足够样本的墙钟时间上限 |
| `max_age_s` | mocap | s | 飞行中最后一帧刚体位姿允许的最大接收年龄 |
| `max_position_span_m` | mocap | m | 标定窗口内任意两个刚体原点样本的最大距离 |
| `max_yaw_span_rad` | mocap | rad | 标定窗口内允许的最大 yaw 跨度 |
| `max_live_drift_m` | mocap | m | 冻结后几何中心允许的最大平移漂移 |

### `flight`

| YAML 参数 | 单位 | 含义 |
|---|---:|---|
| `height_m` | m | 固定规划和巡航高度；当前三凳 mocap 配置为 0.40 |
| `takeoff_duration_s` | s | 起飞到 `height_m` 的指令时长 |
| `land_height_m` | m | Land 指令的目标高度，通常略高于地面零点 |
| `land_duration_s` | s | 垂直降落时长 |
| `cruise_speed_mps` | m/s | 近似峰值速度上限；每段按 `max(min_segment_duration_s, 2.2 * 最大逐机位移 / cruise_speed_mps)` 分配时长 |
| `min_segment_duration_s` | s | 任意 `goTo` 航段的最短时长 |
| `settle_time_s` | s | 每次异步动作后附加的稳定等待 |
| `approach_hover_s` | s | `avoid_*` 到达障碍前 staging 后、开始绕障前的停留；不控制 `stop_*` 的固定 5 秒悬停 |
| `goal_hover_s` | s | `avoid_*` 到达最终目标后的停留，然后降落 |

### `safety`

| YAML 参数 | 单位/类型 | 含义 |
|---|---|---|
| `vehicle_radius_m` | m | 单机水平包络半径，应包含机体和保护圈 |
| `obstacle_clearance_m` | m | 在机体半径之外增加的障碍安全裕量 |
| `stop_standoff_m` | m | 停止点相对已膨胀障碍边界的额外后退距离 |
| `emergency_obstacle_clearance_m` | m | 飞行中实测 pose 到障碍物的额外硬门槛；与规划 `obstacle_clearance_m` 分开，模板为 0.03 |
| `tracking_reserve_m` | m | 规划附加净空相对实时紧急附加净空必须保留的最小差值；配置加载时硬校验 |
| `min_pair_distance_m` | m | 多机在航点和线性扫掠过程中的最小中心距 |
| `min_start_pair_distance_m` | m | 只在初检和 `FLY` 后、Arm 前检查的起飞点最小水平中心距；实机模板为 0.45 |
| `max_start_drift_m` | m | 规划完成到收到 `FLY` 之间，任一飞机允许的最大 XY 起点漂移；超限时在 Arm 前中止并要求重新规划 |
| `touchdown_tolerance_m` | m | 落地确认高度容差；连续三个样本均不高于 `land_height_m + 此值` 后才允许正常 Disarm |
| `pose_wait_s` | s | 任务开始后等待 `/<name>/pose` 的时间 |
| `require_live_pose` | bool | `true` 时禁止用 `initial_position` 代替实时 pose；实机必须为 true |
| `require_status` | bool | 是否启用 `/status`、Arm、locked、tumbled 等门禁；LOW_POWER 采用首次一次性警告而非单独立即中止；正式实机配置必须为 true |
| `max_status_age_s` | s | `/status` 最大允许年龄 |
| `workspace_min_xyz` | m，三元数组 | 每架飞机允许工作区的闭区间下界 |
| `workspace_max_xyz` | m，三元数组 | 每架飞机允许工作区的闭区间上界 |

实时 `/<name>/pose` 的硬编码新鲜度门限当前为 0.25 秒；配置中的 `max_age_s` 是障碍刚体门限，不要混淆。

固定障碍实机模板当前使用 `vehicle_radius_m=0.07`、`obstacle_clearance_m=0.10`；三凳动捕模板同样使用 `vehicle_radius_m=0.07`、`obstacle_clearance_m=0.10`，即总规划膨胀 `0.17 m`。相关模板还使用 `stop_standoff_m=0.10`、`emergency_obstacle_clearance_m=0.03`、`tracking_reserve_m=0.07`、`max_start_drift_m=0.08` 和 `touchdown_tolerance_m=0.10`；因此图中的红色紧急轮廓仍是总计 `0.10 m`。多机模板另使用飞行中硬门槛 `min_pair_distance_m=0.25`、起飞前门槛 `min_start_pair_distance_m=0.45`。规划净空、飞行中紧急障碍门槛、跟踪储备、起飞前机距、飞行中机距和落地低高度判据用途不同，不能互相替换。这些都是待现场复核的模板起点，不是安全认证值；更换桨叶、保护圈、Marker、定位系统、速度或场地后应重新测量并调整。

### `formation`

| YAML 参数 | 单位/类型 | 含义 |
|---|---|---|
| `offsets_xyz` | `name: [x,y,z]` | 名义质心偏移；空映射时从起飞前实测位置自动建立；显式配置时键必须与选中飞机完全一致且 XY 均值接近零 |
| `adaptive` | bool | 只对 `avoid_*` 生效；近障碍时启用简化等比例压缩；质心 configuration space 会覆盖允许的缩放范围，最终仍以逐机航段复检为准 |
| `rotate_with_path` | bool | 是否让编队偏移几何随路径切线旋转；false 时使用按各机 offset 平移的障碍副本，true 时回退完整名义圆半径膨胀；不改变各机 `goTo` 的 yaw=0 |
| `min_scale` | `(0,1]` | 允许的最小等比例缩放，必须同时满足 `min_pair_distance_m` |
| `influence_distance_m` | m | 小于此净距时按距离逐渐压缩，远处恢复比例 1 |

所有飞机按同一 `flight.height_m` 飞行，配置或实测偏移的 z 分量在生成编队航点时会置零。

### `planner`

| YAML 参数 | 单位/类型 | 含义 |
|---|---|---|
| `bounds_xy` | m，`[xmin,xmax,ymin,ymax]` | RRT 采样边界，必须位于可信工作区内 |
| `step_size_m` | m | 每次树扩展的步长 |
| `connect_distance_m` | m | 两树节点足够接近且连线安全时的连接阈值 |
| `max_iterations` | 正整数 | 双向规划最大主循环次数 |
| `goal_bias` | `[0,1]` | 直接采样对侧树根的概率 |
| `attraction_gain` | 非负 | APF 目标吸引方向权重 |
| `repulsion_gain` | 非负 | APF 障碍排斥方向权重 |
| `repulsion_distance_m` | m | 障碍排斥影响距离；更远时排斥为零 |
| `random_force_gain` | 非负 | APF/普通方向不能扩展时随机和侧向后备方向的幅度 |
| `shortcut_iterations` | 非负整数 | 随机碰撞自由 shortcut 尝试次数；0 表示关闭 |
| `waypoint_spacing_m` | m | shortcut 后路径稠密化的最大航点间距 |
| `random_seed` | 整数 | 固定随机种子，便于相同几何下复现规划结果 |

### `figures`

| YAML 参数 | 类型 | 含义 |
|---|---|---|
| `enabled` | bool | 是否在规划后导出独立的 stop/avoid 论文式轨迹图；当前三凳 mocap 配置为 true |
| `output_directory` | 路径 | PNG/SVG 输出目录；不存在时自动创建 |
| `dpi` | 72–1200 整数 | PNG 分辨率；SVG 始终同时生成 |

### `operation`

| YAML 参数 | 类型 | 含义 |
|---|---|---|
| `dry_run` | bool | true 时完成发现、测量、规划、复检和可视化后退出，绝不 Arm；当前单机和多机 mocap 均为 true |
| `require_confirmation` | bool | 非 dry-run 时是否要求操作者输入唯一一次精确的 `FLY`；等待时后台持续 spin，实机必须为 true |
| `arm_before_takeoff` | bool | 是否逐机 Arm；实机必须为 true，当前仿真设为 false |
| `allow_missing_arm_service` | bool | 是否允许 Arm 服务不存在；仅供当前仿真兼容，实机必须为 false |
| `monitor_obstacle_in_flight` | bool | 是否在每个等待周期检查 NOKOV 障碍新鲜度和漂移 |

## 逐级验证顺序

建议严格按以下阶段推进；任何阶段发生碰撞、坠落、急停或无法解释的告警，都应退回更早阶段重新验证。

1. **静态配置检查**：核对 YAML、单位、坐标轴、URI、障碍尺寸和降落区。
2. **纯算法测试**：运行 `colcon test`，确认几何、障碍解析和规划测试通过。
3. **单机仿真 stop**：确认到障碍前、悬停完整 5 秒、垂直降落。
4. **单机仿真 avoid**：检查路径、膨胀边界和目标点。
5. **多机仿真，固定编队**：先把 `formation.adaptive` 设为 false，检查逐机轨迹和机间距。
6. **多机仿真，可选压缩**：最后才启用 `adaptive`，确认最小比例仍满足实体间距。
7. **实机拆桨 dry-run**：当前两份三凳源码配置已是 `dry_run: true`。连接 NOKOV、CrazyRadio 和全部目标飞机但不 Arm；核对日志、三个障碍 TF/Marker 和 Path。
8. **单机系留/保护场地低高度 stop**：使用更低速度和更大净空，验证 5 秒悬停与降落。
9. **单机低速 avoid**：使用简单单箱障碍和宽阔绕行空间。
10. **双机固定编队**：先关闭自适应变形，验证无线、实时机距和垂直降落区。
11. **三机固定编队**：只有三机广播接收率和延迟稳定达到门槛后才能进行。
12. **三机可选压缩**：作为最后阶段，并继续保持人工 emergency 覆盖。

## 当前仓库已知风险

### URI 历史记录冲突

当前 `crazyflie/config/crazyflies.yaml` 和本包的 fixed/mocap 实机模板使用：

```text
nokov1 -> ...E701
nokov2 -> ...E702
nokov3 -> ...E703
```

但仓库较早的实验记录和部分旧示例曾记录为：

```text
nokov1 -> ...E701
nokov2 -> ...E703
nokov3 -> ...E702
```

这两组不能同时为真，且历史成功记录不代表当前机身映射。四份实机模板只是跟随当前主 YAML 的启动模板，**不是物理机地址的最终证据**；单机模板只涉及 `nokov1`，多机模板仍受 `nokov2/nokov3` 冲突影响。每次实飞前必须读取/核对每架机的实际地址，更新 `crazyflies.yaml` 与任务 `expected_uris`，并让程序在初检和 `FLY` 后的二次 URI 硬门禁都通过。不要为了绕过冲突而把 `expected_uris` 留空。

### 三机广播接收率与延迟

仓库历史实验记录显示，三机时曾出现：

- `nokov3` 广播接收率约 0.60～0.66；
- 多次 10～21 ms 的高延迟；
- 三个外部位姿约 90 Hz 时，广播包量因单包容量限制接近约 180 包/秒。

这些问题当时没有闭环解决。即使变阵和绕障 `goTo` 逐机下发，Crazyswarm2 仍需要广播外部位姿，选中集合等于全部 enabled 飞机时起降也使用广播，因此不能忽略该风险。执行三机水平运动前，至少应拆桨保持连接 60 秒，确认每架机广播接收率持续高于 0.90、没有连续 `High latency`、没有 CrazyRadio 断连或 pose/status 超时。不能通过单纯调低告警阈值来“解决”丢包。

历史记录还曾出现 `nokov1` 带载电压明显下降。当前任务对每架飞机的 `LOW_POWER` 首次出现只输出一次警告并继续任务，不把它单独作为立即中止条件；这更不能替代电池、插头、焊点、电机和带载压降检查。看到告警时操作者应结合现场状态尽快安全降落，直接危险仍使用独立 emergency。

## 常见失败信息

| 现象 | 常见原因与处理 |
|---|---|
| `configuration file does not exist` | `config_file` 不是绝对路径，或新终端没有 source 安装空间 |
| `No module named 'cffirmware'` | 仿真终端没有把实际的 `crazyflie-firmware/build` 加入 `PYTHONPATH`，或固件尚未完成 SITL 构建 |
| `configured robots are not enabled` | `robot_names` 与服务端启用名称不一致 |
| `URI mismatch` | 历史映射或任务 YAML 已过期；核对实体机，不要关闭检查 |
| `no live /<name>/pose` | 实机估计器日志未启用、动捕未注入或 pose 尚未更新；仿真应使用 sim YAML |
| 找不到 `obstacle1/2/3` | XINGYING 未创建/发布同名刚体、VRPN 未开启或名称大小写不一致 |
| `is not stationary` | 标定窗口内障碍物或 Marker 在移动，或门限小于动捕实际抖动 |
| `direct start-to-goal route does not intersect primary obstacle` | 目标方向、障碍中心、yaw、尺寸或坐标系填写错误；本任务不会在无阻挡时伪造绕行 |
| `start_in_collision` / `goal_in_collision` | 起点或目标落入障碍物及其安全膨胀区 |
| `failed ... max_iterations` | 边界太小、净空不足、步长/迭代数不适合，或实际上没有可行通道 |
| `separation ... below` | 编队比例或起始队形不满足最小机距；增大通道或禁用/减小压缩 |
| `起飞前水平间距 ... 小于 ...` | 初始摆放没有达到 `min_start_pair_distance_m`；重新布置并从头规划，不要与较小的飞行中机距混淆 |
| `在等待 FLY 时移动了 ...` | 规划后的飞机起点 XY 漂移超过 `max_start_drift_m`；不要放宽门限掩盖搬动，重新运行并重规划 |
| `live pose is too close to ...` | 飞行中实测中心距越过 `vehicle_radius_m + emergency_obstacle_clearance_m` 硬门槛；程序进入异常恢复，检查实际障碍/定位和规划裕量 |
| `touchdown not confirmed ...` | 规定时间内没有取得三个连续低高度样本；检查地面零高、动捕和 `land_height_m`，不要在尚未确认落地时强制 Disarm |
| `Arm service is absent` | 用了实机模板启动 sim，或实机服务端未完整启动；不要在实机打开缺失服务豁免 |
| RViz 能看到障碍但飞机仍可穿过 | Marker 不是仿真物理碰撞体；检查规划日志和路径复检，不能依赖碰撞响应 |

## 停止与收尾

正常任务会降落并逐机确认 Disarm。任务异常时会尝试受控 Land，再做逐机 Disarm；原始故障若是动捕丢失，恢复等待期间无法保证闭环质量，因此独立 emergency 操作者仍然必需。

任务结束后：

1. 确认所有飞机已落地、停桨并 Disarm；
2. 再按 `Ctrl-C` 停止任务和 Crazyswarm2 服务端；
3. 断开电池后才能接近桨叶或移动 Marker；
4. 保存服务端日志、`/poses`、`/tf`、逐机 `/status` 和 `/pose`，记录实际障碍尺寸、配置版本和是否触发恢复/急停。
