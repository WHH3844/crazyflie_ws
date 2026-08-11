# crazyflie_transport

三台 Crazyflie 的 NOKOV 吊载实验目录。当前主线是一个普通 Python 程序，
不恢复已经删除的独立 ROS 2 包，也不依赖自定义 `crazyflie_transport_interfaces`。

## 目录

```text
crazyflie_transport/
├── config/
│   ├── payload_pd_transport.yaml       # 当前吊载闭环唯一参数源
│   ├── baseline_experiment.yaml        # 历史开环标定参数
│   └── crazyflies_sim_three.yaml       # 仅仿真，不用于本实机入口
├── experiments/
│   └── payload/
│       └── three_drone_payload_transport_pd_nokov.py
├── payload_transport/                  # 当前代码
│   ├── controller.py                   # 位置 PD + 倾角 PD + 三机分配
│   ├── estimation.py                   # 带时间戳的速度/角速度滤波估计
│   ├── math3d.py                       # 四元数与旋转
│   ├── mission.py                      # 自检、FLY、起飞、运输、降落
│   ├── mocap.py                        # nokov1/2/3/payload 统一监视
│   ├── recording.py                    # 非阻塞 CSV 记录
│   ├── safety.py                       # 硬故障与非致命告警
│   └── trajectory.py                   # 七次平滑参考
├── tests/                              # 当前控制器单元测试
├── docs/
│   ├── PAYLOAD_PD_TRANSPORT.md         # 当前运行与调参说明
│   └── history/                        # 旧阶段文档
├── hover_tests/                        # 历史实验（详见其 README）
│   ├── flight/                         # 悬停、导航、编队、旧开环吊载
│   ├── calibration/                    # 带记录的标定飞行
│   ├── recording/                      # CSV/rosbag 记录工具
│   ├── analysis/                       # 离线分析与绘图
│   └── experiment_data/                # 既有原始数据，保持原位
└── runs/                               # 新实验输出，已 gitignore
```

`hover_tests/experiment_data` 中的 `payload_001/trial_001`～`trial_009` 原始数据
均保留不动。旧脚本用于复现实验，不再作为新控制代码的公共模块。

## 当前吊载闭环

机载层继续使用现有 Kalman + PID。电脑端以 20 Hz 分别发送三机绝对
`cmdPosition`：

- 七次平滑轨迹提供三机公共前馈位移；
- `payload` 的 XYZ 位置/滤波速度进入公共位置 PD；
- `payload` 的四元数和滤波角速度进入倾角 PD；
- 倾角控制量分配为三机均值为零的差动 Z，默认最大仅 15 mm；
- 所有反馈都有幅值和变化率限制；名义 1.5 m 轨迹本身不被旧控制器的
  低速限幅拖慢。

悬停参考捕获后会先原地用 3 s 渐入闭环，待调平/阻尼反馈建立后才开始水平运输。

程序在起飞前用平放的 `payload` 自动识别“物理向上”在刚体系中的方向，因此
不要求原始四元数接近单位姿态，也不会把 marker 安装偏差当成真实倾角。

## 运行

先正常启动 Crazyswarm2、CrazyRadio 和 NOKOV，并确保真实配置中只启用了
`nokov1`、`nokov2`、`nokov3`。然后：

```bash
cd /home/nav/crazyswarm2
source /opt/ros/humble/setup.bash
source install/setup.bash
cd src/crazyswarm2/crazyflie_transport

python3 experiments/payload/three_drone_payload_transport_pd_nokov.py \
  --experiment-id payload_pd_001 \
  --trial-id trial_001
```

程序会自动检查三机名称/URI、机载 PID 模式、四个刚体、四元数、状态、起始间距和
数据新鲜度，打印计划后只要求输入一次 `FLY`。`FLY` 后会再查一次间距；起飞后还会
确认三机达到目标高度且 payload 确实离地。不传实验编号时会按日期建立 experiment，
并自动选择下一个未占用的 `trial_NNN`，不会覆盖已有记录。

第一次验证差动高度方向时，建议先缩短距离：

```bash
python3 experiments/payload/three_drone_payload_transport_pd_nokov.py \
  --experiment-id payload_pd_001 \
  --trial-id trial_001 \
  --distance 0.20 \
  --transport-duration 8.0
```

这仍然只有一次 `FLY` 输入。通过 0.20 m 后，再用 YAML 默认的 1.50 m / 15 s。

## 电池与异常策略

电池电压和 `pm_state` 始终记录；`LOW_POWER` 只告警。没有 3.7 V 或其他固定
电压硬门限，因此满电起飞后电压掉到 3.x V 不会被主机脚本直接中止。

硬中止只保留持续动捕丢失/冻结、意外 Disarm、supervisor locked/tumbled、实际机距
进入碰撞风险、控制循环长时间卡顿，以及运输阶段严重倾斜持续超过设定时间。短暂
0.25 s 动捕延迟、编队形变、跟踪误差和普通倾角先告警并依靠反馈限幅处理。降落阶段
绳索变松时不再用空中编队形变门限误中止。

结束运输闭环后不在空中切换 commander 优先级。程序继续以 20 Hz 发送低层
`cmdPosition`，关闭 payload 反馈、固定三机 XY，并用七次曲线把每台机降到各自地面
基准上方 3 cm。NOKOV 连续多帧确认低位和低垂直速度后才 Disarm；地面上的
`notifySetpointsStop` 只用于清理下次运行的优先级。2026-08-08 审计已确认旧的
high-level `land`→broadcast notify 路径没有 planner/逐机 ACK，不能再作为安全兜底；
异常时动捕不足以继续低层下降或落地无法确认时保持 Arm，要求独立 emergency
操作者处置，不会按固定等待时间在空中断电。

详细说明见 [docs/PAYLOAD_PD_TRANSPORT.md](docs/PAYLOAD_PD_TRANSPORT.md)。

## 本机验证

```bash
python3 -m pytest -q
python3 -m py_compile payload_transport/*.py \
  experiments/payload/three_drone_payload_transport_pd_nokov.py
```

当前 15 项软件测试通过，并完成 `trial_008` 离线抽样回放；这仍不能替代实机的
0.20 m 方向验证。
