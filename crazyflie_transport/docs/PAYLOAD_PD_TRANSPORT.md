# Payload PD 三机吊载运输

## 1. 目的与边界

该版本把原来的“三机执行相同开环多项式、payload 只记录”改为传统闭环：
保留 Crazyflie 机载 PID，在任务层使用 `payload` 的 NOKOV 位姿修正三机位置目标。
它不是 MPC，也不估计绳张力或液面状态。

旧的
`hover_tests/calibration/three_drone_payload_transport_calibration_nokov.py`
没有被覆盖，既有 trial 仍可复现。新算法请使用新的 `payload_pd_*` experiment
ID，避免把两种算法的数据混在同一组中。

## 2. 控制结构

期望负载位置由七次平滑函数给出：

```text
s(u) = 35u^4 - 84u^5 + 70u^6 - 20u^7
p_payload,d = p_payload,0 + s(u) * displacement
```

三机名义目标为悬停参考加相同位移。负载位置反馈为：

```text
common = Kp * (p_desired - p_actual)
       + Kd * (v_desired - v_actual)
```

`common` 同时加到三机。负载倾角使用起飞前地面姿态自动得到的盘面法向；四元数
仅用于把该法向变换到 world，不把原始 Roll/Pitch=0 当作水平。world 法向误差和
角速度经过 PD 后，按悬停时三机相对中心的方向分配成三个差动高度：

```text
mean(delta_z) = 0
abs(delta_z_i) <= 0.015 m
```

这里的法向叉乘是 `sin(theta)`；参数名中的 `per_rad` 表示小角度等效增益。到默认
35° 中止角附近，比例量比直接使用弧度约保守 6%，不会因此放大控制输出。

这是一层受限运动学外环。默认增益刻意较小，先确认方向和数据，再逐步增加。

## 3. 自动流程

一次运行的状态顺序为：

```text
连接 Crazyswarm API
  -> 自动检查 nokov1/2/3/payload、URI、状态、四元数、间距
  -> 确认未 Arm 后逐机设置并回读机载 PID(controller=1)
  -> 从平放的 payload 自动采集刚体系物理向上方向
  -> 唯一一次输入 FLY
  -> 再查动捕/状态/间距 -> Arm -> 高层慢速起飞
  -> 先到 0.50 m 预张紧高度，保持后再缓慢提载至 0.80 m
  -> 确认三机高度和 payload 已离地
  -> 3 s 滚动窗口确认摆幅、相对速度和倾角合格
  -> 自动捕获最近 2 s 悬停参考
  -> 原地渐入 payload-PD 5 s，并再次通过相同摆动验收
  -> 20 Hz payload-PD 运输
  -> 20 Hz payload-PD 终点稳定
  -> 关闭 payload 反馈、固定三机 XY，保持 20 Hz 低层七次平滑下降
  -> NOKOV 连续多帧确认低位/低垂直速度 -> Disarm 并回读状态
  -> 已在地面后 broadcast notify，清理下次任务的 commander 优先级
```

等待 `FLY` 时输入在独立线程中，主线程继续处理 ROS/NOKOV 回调。

## 4. 实机运行

运行前让负载平放在水平面上；marker 坐标轴可以有安装偏差，但平放状态必须可信。
如果刚重新编译过接口或 server，必须先停止旧的 `ros2 launch` 进程，再启动新的
Crazyswarm2/NOKOV；只在新终端重新 `source` 不会替换内存里的旧 server。随后运行：

```bash
cd /home/nav/crazyswarm2
source /opt/ros/humble/setup.bash
source install/setup.bash
cd src/crazyswarm2/crazyflie_transport

python3 experiments/payload/three_drone_payload_transport_pd_nokov.py \
  --experiment-id payload_pd_tune_001 \
  --trial-id trial_001 \
  --distance 0.00 \
  --transport-duration 8.0
```

建议验证顺序：

1. `0.00 m`、8 s，只验证原地闭环的摆幅是否逐周期衰减；
2. 重复 `0.00 m`，确认 common/differential 不再长时间碰到 rate limit；
3. `0.20 m`、10 s；
4. 数据确认稳定后才逐级增加到 `0.50 m`，不要直接恢复 1.50 m。

## 5. 输出数据

默认目录：

```text
runs/payload_pd/<experiment_id>/<trial_id>/
```

包含：

- `metadata.json`：完整 YAML、算法名和电池策略；
- `payload_pd_transport.yaml`：本次配置快照；
- `poses.csv`：四个刚体每帧 XYZ 和 XYZW；
- `control.csv`：期望/实际 payload、滤波速度/角速度、倾角、公共修正、三机差动 Z、
  实际位置和发送目标；
- `status.csv`：三机电压、PM、supervisor 和无线计数；
- `events.csv`：阶段、FLY、参考捕获、交接和异常事件；
- `recorder_summary.json`：队列丢弃数和写入错误。

## 6. 默认参数与调节顺序

主要参数位于 `config/payload_pd_transport.yaml`：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `control_rate_hz` | 20 Hz | 三机流式位置目标频率 |
| `center_kp` | `[0.030,0.030,0.10]` | payload 位置比例反馈 |
| `center_kd_s` | `[0.015,0.015,0.04]` | payload 速度阻尼 |
| `tilt_kp_m_per_rad` | 0.01125 | 倾角差动高度比例项 |
| `tilt_kd_m_s_per_rad` | 0.002 | 角速度阻尼项 |
| `maximum_common_xy_m` | 0.030 m | 公共水平修正上限 |
| `maximum_common_z_m` | 0.020 m | 公共高度修正上限 |
| `maximum_common_xy_rate_mps` | 0.120 m/s | 公共水平修正变化率 |
| `maximum_differential_z_m` | 0.015 m | 单机差动高度上限 |
| `maximum_differential_z_rate_mps` | 0.030 m/s | 差动变化率上限 |
| `payload_settle_window_s` | 3.0 s | 自动摆动验收窗口 |
| `landing_target_height_above_ground_m` | 0.030 m | 各机相对各自地面基准的下降目标 |
| `landing_confirmation_dwell_s` | 0.75 s | 允许 Disarm 前连续低位时间 |

该组是依据 `trial_002/003` 得到的第一阶原地悬停参数：XY/倾角增益降为旧值的
四分之一，同时把相关变化率上限提高一倍。目的不是输出更猛，而是避免限速器产生
约 60° 相位滞后、把 D 阻尼变成延迟 P。首轮不要单独增加 Kp/Kd；应先检查摆幅是否
逐周期衰减，再按记录联合调整增益和变化率。

## 7. 防御策略

以下是硬故障：

- 四个刚体持续超过 0.80 s 无有效位姿，或 `/poses` header 持续冻结；
- 机载控制器不是 PID(controller=1)，或 supervisor locked/tumbled/CAN_FLY 异常；
- 起飞后单机高度误差超过 0.25 m、高度差超过 0.15 m，或 payload 未离地 0.10 m；
- 起始三角形三边极差超过 0.08 m；
- 参考捕获前摆动窗口持续不合格，或 payload-PD 渐入后摆动验收失败；
- 三机水平间距低于 0.25 m；
- 20 Hz 控制循环单次停顿超过 0.25 s；
- 运输/终点阶段 payload 倾角超过 35° 且持续 0.10 s（三个 20 Hz 周期）；
- payload 相对三机质心偏移超过 0.12 m 且持续 0.10 s（三个 20 Hz 周期）。

以下只告警：

- 动捕年龄短暂超过 0.25 s；
- 机距低于 0.35 m 但仍高于硬下限；
- 编队误差、payload 跟踪误差；
- 倾角超过 20°；
- 电池 3.x V 或 PM `LOW_POWER`。

固定电压阈值没有参与 Arm 后的中止逻辑。电压仍完整写入 CSV，操作者可以依据电池
内阻、负载和历次曲线做实验后判断。

降落不使用 payload、编队或倾角门限，因为绳索变松会改变几何关系。正常路径不做
空中 `cmdPosition -> notify -> land` 交接，而是保持 20 Hz 低层指令，固定 XY 后让三机
各自平滑降到地面基准上方 0.03 m。只有至少 10 个递增动捕帧连续 0.75 s 同时满足
高度不超过 0.10 m、垂直速度不超过 0.15 m/s 且导数有效，才允许 Disarm。payload
落地时即使被遮挡，也不会妨碍已经落地的三机断电。

> **2026-08-08 安全审计更正：**下述旧高层兜底不能再声称“保证 planner 已启动”。
> ROS service 完成只证明主机入队；port 7 notify 还可能越过 port 8 land，且广播
> 没有机载 planner acknowledgement。因此当前 payload mission 的该 fallback
> 视为 `BLOCKED`，不得把它用于 Stage 2B 或新的实飞放行。

旧实现曾在三机动捕不足时先调用 broadcast `all/land`，短暂保留低层 setpoint，
再 broadcast `notifySetpointsStop`。这段仅作为历史实现记录；在增加机载确认或
改成经验证的低层下降/触地后 acknowledged stop-disarm 前，不是安全兜底。

## 8. Trial 002/003 调参依据

按两次记录中的真实误差、速度、倾角、角速度、控制周期和支撑几何逐帧重放。以下
限速率与相位统计均取最初 2 s activation ramp 完成后的样本：

- `trial_002` 的 common/differential 限速触发率由 `98.2%/97.8%` 降到
  `0.7%/2.9%`，主频附加滞后由约 `58°/59°` 降到 `0.2°/0.5°`；
- `trial_003` 的限速触发率由 `100%/100%` 降到 `17.8%/29.4%`，附加滞后
  由约 `58°/69°` 降到 `4.0°/2.6°`；
- 重放最大总反馈分别约 `13.4 mm` 和 `24.8 mm`，都低于 `45 mm` 上限。

重放只能证明指令整形不再严重滞后，不能代替新参数的实机闭环验证，所以默认运输
距离暂时设为 `0.00 m`。

## 9. 已做验证

- 当前 payload 控制、轨迹、估计、摆动窗口、配置、状态、动捕冻结、落地门控和
  交接顺序共 18 项测试通过；
- 新摆动门控离线检查会拒绝 `trial_002/003` 的 PRE_HOVER 和 CONTROL_SETTLE
  窗口；
- 新参数重放没有触及 common/differential/total 的硬幅值上限。

离线回放只能检查数值、方向定义和限幅，不能证明实际三绳系统的闭环符号正确。
因此下一次实机必须先做 `0.00 m` 原地闭环悬停。
