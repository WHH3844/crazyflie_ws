# 历史 NOKOV 实验目录

这里保存已经执行过的悬停、编队、导航和旧吊载标定程序。当前 payload-PD
主入口不在这里，而在：

```text
../experiments/payload/three_drone_payload_transport_pd_nokov.py
```

## 分类

```text
hover_tests/
├── three_drone_payload_transport_calibration_nokov.py
│                     # 旧吊载标定命令的兼容入口
├── flight/          # 基础悬停、导航、编队、旧开环吊载入口
├── calibration/     # 带完整记录的无载/吊载标定入口
├── identification/  # Stage 2B reference、phase 与安全阻断入口
├── recording/       # 公共 CSV 记录器与 rosbag 启动器
├── analysis/        # Stage 2A/2B 离线分析和导航 CSV 绘图
├── tests/           # 历史分析工具测试
└── experiment_data/ # 已采集原始数据，保持原位置且不修改
```

### `flight/`

- `hover_single_nokov.py`：单机低高度悬停；
- `hover_two_nokov.py`：双机同步悬停；
- `hover_three_nokov.py`：三机同步悬停及旧脚本公共检查函数；
- `nokov1_navigation_homing_csv.py`：单机导航、归航并记录 CSV；
- `three_drone_formation_circle_nokov.py`：三机固定编队圆周；
- `three_drone_forward_return_nokov.py`：三机无载前移返回；
- `three_drone_payload_transport_nokov.py`：旧开环单程吊载。

### `calibration/`

- `three_drone_forward_return_calibration_nokov.py`：无载往返标定；
- `three_drone_payload_transport_calibration_nokov.py`：旧开环吊载标定。

### `recording/`

- `transport_experiment_recorder.py`：标定入口共用的异步 CSV 记录器；
- `record_transport_calibration_bag.py`：只启动 rosbag 和保存软件快照，不启动飞行。

### `analysis/`

- `analysis_transport_baseline.py`：分析标定 trial；
- `analysis_cmd_full_state_response.py`：Stage 2B FullState 外环响应辨识；
- `plot_navigation_homing_csv.py`：绘制单机导航/归航 CSV。

### Stage 2B `cmd_full_state`

- `identification/full_state_reference.py`：自洽 position/velocity/acceleration
  reference；
- `identification/low_level_landing.py`：ground-relative 连续低层下降、触地
  latch、acknowledged stop/disarm 与 ground-only cleanup 的纯状态机；
- `identification/cmd_full_state_identification.py`：默认无飞行 dry-run，当前
  `--execute` 由安全审计硬阻断；
- `recording/stage2b_recorder.py`：复用公共异步 recorder，增加生成/观察到的
  FullState CSV；
- `recording/record_cmd_full_state_identification_bag.py`：只负责 rosbag、
  manifest、进程 readiness 与完整性检查，不启动飞行。

## 常用命令

从 `crazyflie_transport` 目录运行：

```bash
# 三机基础悬停
python3 hover_tests/flight/hover_three_nokov.py

# 旧无载往返标定
python3 hover_tests/calibration/three_drone_forward_return_calibration_nokov.py \
  --experiment-id baseline_001 \
  --trial-id trial_001

# 旧吊载标定（仅历史接口示例；当前安全审计不批准继续采 Stage 2B）
python3 hover_tests/calibration/three_drone_payload_transport_calibration_nokov.py \
  --experiment-id payload_001 \
  --trial-id trial_010

# 离线分析既有 trial
python3 hover_tests/analysis/analysis_transport_baseline.py \
  hover_tests/experiment_data/transport_calibration/payload_001/trial_008

# Stage 2B 纯离线 dry-run（不读取 ROS graph、不 arm、不发布）
python3 hover_tests/cmd_full_state_identification.py \
  --dry-run --no-graph-check --robot nokov1 \
  --experiment-id stage2b_toolchain --trial-id dryrun_001

# Stage 2B rosbag 命令/manifest 自检（不启动 rosbag）
python3 hover_tests/recording/record_cmd_full_state_identification_bag.py \
  --dry-run --robot nokov1 \
  --experiment-id stage2b_toolchain --trial-id bag_dryrun_001
```

为了兼容原来的操作习惯，从 `hover_tests/` 目录运行下面的旧命令仍然有效：

```bash
python3 three_drone_payload_transport_calibration_nokov.py \
  --experiment-id payload_001 \
  --trial-id trial_008
```

这个顶层文件只负责转发；实际实现统一放在 `calibration/` 中。

旧 payload mission 的 broadcast high-level fallback 没有机载 planner
acknowledgement，当前也标为 `BLOCKED`。不要用上述旧命令采 B001，也不要覆盖
trial_009。

`experiment_data/` 没有移动、重命名或删除。脚本的默认输出和配置路径也仍指向
`hover_tests/experiment_data/` 与顶层 `config/`。

Stage 2B 当前不能实飞。原因和解除门禁条件见：

- `../docs/stage2b_full_state_interface_audit.md`
- `../docs/stage2b_cmd_full_state_runbook.md`
- `../docs/stage2b_cmd_full_state_report.md`
