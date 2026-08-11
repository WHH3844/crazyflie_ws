# Stage 2B `cmd_full_state` 工具链阶段报告

日期：2026-08-08（Asia/Shanghai）
工作空间：`/home/nav/crazyswarm2`
实机判定：**`BLOCKED`（2026-08-09 props-off 事故后离线修复中）**

## 1. 本阶段结果

三架无刷机保持用户偏好的稳定版本，不升级、不重刷。直接 CRTP 读回已确认：

| Robot | Controller | Firmware | Modified |
|---|---|---|---:|
| nokov1 | PID (`1`) | `2025.09.1 / 6532d3876741` | 0 |
| nokov2 | PID (`1`) | `2025.09.1 / 6532d3876741` | 0 |
| nokov3 | PID (`1`) | `2025.09.1 / 6532d3876741` | 0 |

精确官方源码、三份原始读回、CPU UID、TOC 与 SHA-256 已归档到独立
`stage2b_preflight/firmware_readback_20260808_001`；未触碰 trial_009。

已完成的工具链：

- B001 quintic reference 与 p/v/a 一致性检查；
- `ReferenceSample`/landing setpoint 到真实 ROS `FullState` 的严格映射；
- 单机 topic、异步 CSV、rosbag readiness/complete manifest；
- selected-aircraft 10 Hz motor evidence、ROS-independent harness 与 live adapter；
- Stage 2B-only per-process CRTP firmware/CPU readback 与 graph identity gate；
- timing、三种 delay、两类模型、Status placeholder/bitfield 离线分析；
- ground-relative 连续低层下降和不可逆触地 latch；
- 主机 atomic gate、低层 backlog cancel、逐包 stop ACK、firmware disarm
  response、Status armed-clear 二次确认、ground-only single notify exact ACK；
- selected `send_full_state` 逐条 exact radio-link ACK 与 stream-sequence 回显；
  Stage 2B 的 `cmd_full_state` topic 改为 evidence-only，避免同一命令重复下发；
- 通用 server 参数恢复 Stage 2A 兼容默认；Stage 2B 专用 overlay 明确启用
  broadcast control 拒绝、stop-until-restart、notify-after-stop 和本次运行内
  confirmed-arm gate；
- Python backend fail-closed，不伪报 C++ 安全确认。

2026-08-09 nokov1 nominal props-off 已执行但失败：飞控报告
`../vendor/FreeRTOS/timers.c:822` 断言并重启，post-disarm Status/motor-zero 证据
缺失，10 条 FullState 也在 stop 时仍全部位于主机发送队列。props-off live
`--execute` 已重新硬锁；详见 `stage2b_props_off_incident_20260809.md`。

事故后已在 exact `6532d3876741` 独立固件工作树中准备 timer-queue 候选修复：删除
日志启动和 LED callback 的重复 timer START，检查剩余命令结果；本地 commit
`35c1a8a96b06` 的 clean `cf21bl` build 已通过。两次 bootloader 工具尝试均在
Flash page 写入前失败，操作者随后决定不修改固件；正常重启后的直接回读确认
nokov1 仍为 clean `6532d3876741`。候选仅保留为离线产物，未取得硬件证据。未完成
的是合格的 nominal props-off 硬件证据和真实 B001 flight executor。纯 core 的
`props_off_harness.py --execute` 仍硬拒绝，但经离线验证的 live 入口
`hover_tests/stage2b_props_off_validation.py` 保留 `--preflight-only`；在完成无 arm
分层诊断、broadcast 位姿分离和 host shutdown 生命周期修复后，其 `--execute` 仅为
一次 nokov1 单机拆桨固定复验重新开放。summary 永远写
`b001_released=false`。B001
`cmd_full_state_identification.py --execute` 仍在创建 Crazyswarm 前退出。

事故复盘还确认了一个独立 host 调度问题：事故 overlay 的 external pose 走 selected
unicast connection，而发送队列按 CRTP port 优先级排序；约 100 Hz 的 port 6 pose
在 ACK 恶化/retry 时能够持续压住 port 7 FullState。逐条 exact-ACK service 会将该
情况报告为失败并关流，但不会自动提供公平调度。现已新增不改固件、永不 arm 的
三层 logging stability 工具，把基础 pose/status、motor log block、broadcast Nokov
流量分别验证；PASS 只属于该诊断层，`props_off_released=false`、
`b001_released=false`。

首次 `baseline_no_mocap` 硬件观察没有出现 `timers.c:822` 或飞控 reboot，pose、
Status、queue/outstanding 连续且 queue/outstanding 全程为 0；但 55 个正式 link
窗口中有 2 个仅 87.5% ACK。该次采集采用的 90% 规则下，aggregate 为
97.356% 不能掩盖单窗口退化，因此 corrected verdict 为 `FAILED`，
motor/no-mocap 层未启动。操作者随后将**仅限拆桨、未解锁日志隔离层**的门槛
调整为 80%；随后又明确将 Props-off/B001 的持续链路比率判据同步为 80%。这会使
87.5% 的 ACK 数值通过比率项，但不会追认缺少扩展 radio 字段的旧采集，也不会
放宽逐条 FullState/stop/notify exact-ACK 要求或自动解除 B001 的其他阻断。

第二次 `baseline_no_mocap` 使用扩展 radio 字段与 80% 配置重新采集 60.020 秒，
正式窗口为 pose 549、Status 55、link 55、queue 1100；最低单窗口 ACK 95.56%，
aggregate 99.294%，queue/outstanding 全程 0，最低电压 3.995 V。该次即使按原
90% 比率也会通过。server 日志仅有 1 次启动、0 次 `timers.c:822`、0 次 ACK
warning，并在 no-mocap 条件下记录 2 次 Kalman state-out-of-bounds reset；因此层 1
结论为 PASS，但仍不释放 Props-off/B001，下一层必须 fresh restart 验证 motor log。

首次 `motor_no_mocap` 的 60.001 秒数据窗口本身通过：550 个正式 motor 样本均为
8 值，actual `m1..m4` 全零，firmware timestamp 无重复/回退，最低窗口 ACK
91.30%、aggregate 97.17%，无 timer assert/reboot。但 Ctrl-C 后 server 以
`SIGSEGV (-11)` 退出，所以完整运行结论更正为 FAILED。静态定位为 custom log
callback 保存 publisher 列表元素裸地址，publisher 先析构后 stop/wait 仍可能处理
末尾日志包。主机补丁改为 callback 持有 publisher `shared_ptr`，并在
`CrazyflieROS` 析构中先停 timers、显式销毁 log blocks；离线 C++ 6/6、Python
264/264 已通过。随后对相同 motor-log 配置完成拆桨 shutdown smoke：精确固件
`6532d3876741`、motor/pose/Status 日志均成功启动，Ctrl-C 后 server 退出码为 0，
日志明确为 `process has finished cleanly`，没有再出现 SIGSEGV。该 smoke 只确认
析构修复，不代替完整 60 秒 motor 数据复采。随后完成的 fresh 60.000 秒复采确认
550 个正式 motor 样本连续、raw 600 个样本均为 8 值且 actual `m1..m4` 全零，
timestamp 严格递增，queue/outstanding 全程为 0，server 仍 clean exit；但 55 个
正式 link 窗口中有 1 个 ACK 仅 78.846%，低于已批准的 80% 门槛（aggregate
92.254%），所以该次完整结论仍为 FAILED，不进入 broadcast-mocap 层。

将同一只 Crazyradio 2.0（serial `60DDFD49D2F870BC`）从下级 USB Hub 移到主机
USB 根端口后，第三次 fresh 复采通过：60.009 秒内正式 motor/pose/Status/link/
queue 样本分别为 550/549/55/55/1100，raw 600 个 motor 样本仍全部为 8 值、
actual `m1..m4` 全零且 timestamp 严格递增；最低单窗口 ACK 85.567%、aggregate
93.730%，0 个窗口低于 80%，queue/outstanding 全程为 0，server clean exit，
无 timer assert/reboot。由此 motor/no-mocap 日志隔离层最终为 PASS；只允许继续
broadcast-mocap 日志隔离验证，不等于 Props-off 解锁或 B001 放行。

首次层 3 启动没有进入正式 60 秒窗口：live graph 中 `/poses` 的实际 provider 是
launch 明确命名的 `/motion_capture_tracking`，而观察器误写成可执行文件默认名
`/motion_capture_tracking_node`，因此立即 fail-closed；server clean exit，但当时运行
的 7 月旧 mocap binary 在 SIGINT 时 exit `-6`。观察器节点名合同已更正并补 exact
反例；工作区已有的 SIGINT 后 context guard 已重新编入同一隔离 overlay，mock
shutdown exit 0。层 3 同时新增 raw Nokov ≥80 Hz/≤50 ms gap、逐 Status broadcast
接收率 ≥80%、raw/onboard position 误差 ≤0.10 m 三项硬门禁。全套离线回归
265/265 通过；该次短运行仍保留为 FAILED，必须断电 fresh restart 后重采。

第二次层 3 尝试在 8.58 秒时由操作者提前终止：`/poses` publisher 使用
sensor-data/best-effort QoS，而新增 raw observer 初版使用 reliable QoS，双方明确
报告 incompatible，因此 raw 样本为 0。该次 server 与新版 mocap 节点均 clean exit；
观察器已改用 `qos_profile_sensor_data`，专项 21/21 通过。这仍是独立 FAILED 证据，
需再次断电 fresh restart。

第三次层 3 完成了 60.003 秒正式窗口，证明日志和 broadcast Nokov 数据路径本身
连续：正式 mocap/motor/pose/Status/link/queue 样本分别为
4951/550/549/55/55/1100；601 个 raw motor 样本均为 8 值，actual `m1..m4`
全零，firmware timestamp 严格递增。raw Nokov 最大 gap 为 21.88 ms，最低
broadcast 接收率 96.77%，raw/onboard 最大位置误差 1.62 mm，均通过门禁；
queue 最大 1、outstanding 最大 0，两个进程均 clean exit，且无 timer assert/reboot。
但单播链路 55 个正式窗口中有 4 个低于 80%，最低 75.229%，即使 aggregate
为 88.939% 也不能稀释短窗口失败。因此层 3 完整结论仍为 **FAILED**，当前阻断已
收敛为“broadcast Mocap 负载下的单播短窗口 ACK 退化”，不再归因于 motor log 或
raw Mocap 采集；不得进入 Props-off 控制验证，更不得解除 B001。完整证据和哈希在
`stage2b_log_stability_001/motor_broadcast_mocap_nokov1_20260809_003`。

随后用隔离 build 验证了“仅把空闲单播 ping 从 100 Hz 降为 50 Hz”的候选。启动前
两段窗口均为 47/47 ACK，但日志块和 broadcast Mocap 开始后，ACK warning 立即降到
58.3%–78.9%，最低逐窗口 receive 比率为 60.56%，因此没有启动正式观察器便主动
终止。停止时 server 又以 `SIGSEGV (-11)` 退出，说明降低 downlink poll 还会加重
日志排空/清理压力。该候选已从源码撤销，不能作为修复继续复测；失败证据保存在
`motor_broadcast_mocap_nokov1_20260809_004_aborted_idle_ping_50hz`。当前应停止硬件
试错，离线审计 radio scheduler 与 log shutdown 生命周期。

撤销 50 Hz 候选并恢复原 100 Hz idle-ping 后，又执行了一次操作者明确要求的
fresh 复测。`motor_broadcast_mocap_nokov1_20260809_005` 完成 60.002 秒：601 个
raw motor 样本全部为 8 值，actual `m1..m4` 全零且 timestamp 严格递增；raw Nokov
最大 gap 22.45 ms、最低 broadcast 接收率 97.80%、raw/onboard 最大位置误差
2.56 mm，queue 最大 1、outstanding 最大 0。链路门禁仍失败：55 个正式窗口中
4 个低于 80%，最低 66.667%，aggregate 87.712%。操作者 SIGINT 后 mocap 正常退出，
但 server 再次 `SIGSEGV (-11)`；因此 100 Hz baseline 也不能放行 Props-off/B001。

本次复现进一步定位了 shutdown 的确定性生命周期缺陷：`CrazyflieServer` 成员按
逆声明顺序销毁时，`broadcaster_` 先于 `crazyflies_` 销毁；后者停止 Status log
block 时仍可能处理末尾包并访问悬空的 `cfbc_`。host 修复现显式先销毁所有
`CrazyflieROS`/log callbacks、后销毁 broadcaster，并在每个日志回调前增加 atomic
shutdown latch，避免 ROS context 已关闭后继续发布。隔离 C++ build、native CTest
6/6、完整 hover tests 266/266 和 diff check 均通过；该修复尚需一次拆桨硬件正常
退出验证，不能仅凭离线测试宣称 Props-off 已通过。

正式 Stage 2B safety overlay 也已从事故时的
`safety.use_unicast_external_pose=true` 改为 `false`：高率 external pose 走独立
broadcast connection，并继续用 Status broadcast counters 与 raw/onboard 位姿误差
证明实际到达；selected unicast 只承载逐条 exact-ACK FullState/stop/disarm。该修改
消除了 port 6 pose 对 port 7 FullState 的同队列优先级饥饿，但不放宽 80% 持续链路
门槛，也不把层 3 的 FAILED 改写成 PASS。

## 2. 007、008、009 复核

trial_007 和 trial_008 都是完整的 Stage 2A 单程数据；trial_009 也是完整记录，
但有 Status 全零占位突发。三者均使用 high-level trajectory，不包含连续
`cmd_full_state` reference，所以都不能代替 B001，也不能给出 Stage 3B 所需的
FullState delay。

三份历史目录均未修改。trial_009 只读重分析结果：

```text
Status raw      = 1593
Status valid    = 633
zero placeholder= 960（每机 320）
queue drop      = 0
```

过滤仅作用于派生统计，原 CSV 保留。有效最低电压为 nokov1 3.146 V、nokov2
3.209 V、nokov3 2.998 V，不再被 0 V placeholder 污染。

## 3. 精确固件审计结论

实装 revision 的完整 commit 是
`6532d3876741c3e14fb3fd2626d506d06bb1d147`，tree
`df0077b5a49cca026179165dfb75c2b2a214d8cb`，CRTP protocol 10。

FullState 走 port 7/channel 0/type 6。PID 真正消费 position x/y/z 与
quaternion yaw；position mode 会覆盖 velocity target，acceleration 和 body
rates 也不是当前 PID 的最终前馈。因此 B001 的速度输入通过积分生成连续
position reference，结论属于等效外环响应，不是 firmware 内部 PID 参数。

FullState 会停止原 high-level planner；notify 只降低 priority，不创建 land；
host port priority 又允许 port 7 越过 port 8。故空中
`notify→land` 和未经机载确认的 `land→notify` 都被淘汰。新正常路径完全使用
低层 z reference 下降，触地后才 stop/disarm/notify。

exact firmware 的 Status known mask 为 `0x07ff`：在 ROS 文档 `0x007f`
之外，`0x0080/0x0100/0x0200/0x0400` 分别表示 crashed、HL active、trajectory
finished、HL disabled。旧数据 513/522/538/794 因此不再是 unknown；`0x0800`
及以上未审计位仍 fail-closed 报告。

配置校验与分析器现都将上述 mask 严格绑定到 `2025.09.1 / 6532d3876741`，
不再接受“格式合法但身份不同”的 release/revision。landing ground verify 也按
configured `0x07ff` fail-closed：`0x0800` 等 unknown 位不能计入 armed-clear。

静态 `props_off_param_audit.json` 与原始 `listParams` 仍是批准的
URI/CPU UID/firmware 映射锚，但不冒充未来某次连接。通用 `server.yaml` 保持
`query_all_values_on_connect=false`、`lock_runtime_updates_on_connect=false`；
Stage 2B safety overlay 强制二者为 true。server 因而执行
`requestParamToc(forceNoCache=true, requestValues=true)`，将本次 onboard values 以
read-only ROS parameters 发布，并在声明时忽略同名 launch/YAML override；锁定模式
也不声明 `all.params.*` broadcast-write namespace。
graph gate 同时调用 GetParameters 与 DescribeParameters，随后精确要求
controller=1、revision0/1=`1697829767/26433`、modified=0，以及 CPU tuple：nokov1
`(2359360,875841297,859255350)`、nokov2
`(2555957,875841297,859255350)`、nokov3 `(2293826,875841297,859255350)`。缺值、
类型不符、与批准映射不一致，或 DescribeParameters 未证明全部 12 项 Stage 2B
startup/server parameter、selected URI 与 7 项 selected firmware/CPU value 全部
`read_only=true` 都 fail-closed；只读到 ROS 参数名或静态 manifest 不能代替本次
server-start readback。execute 的第一次人工确认可能持续较久，
adapter 会在确认后、创建任何 flight interface 前再次核对同一 server 的 graph、
URI 和 immutable firmware/CPU snapshot。

## 4. 低层下降与触地合同

下降 reference 为 C2 quintic，固定最后安全 x/y/yaw，单调降低 z。安全设计把：

- 本场起飞前 distinct mocap 中值 `ground_z`；
- 小幅 `ground_z - delta` 的 position reference；

严格分开。实际机体只需稳定在真实 ground_z；reference 必须已进入受限
below-ground 区域，防止在高空或障碍物上误判。触地还要求 distinct 帧、dwell、
垂直/水平速度和 XY error 同时合格。

状态顺序：

```text
LOW_LEVEL_DESCENT
→ TOUCHDOWN_VERIFY
→ STOP_DISARM
→ GROUND_VERIFY
→ PRIORITY_CLEANUP
→ FINISHED
```

这是全局 Stage 2B 命名；纯 landing controller/dry-run summary 将前两项记作
`DESCENDING`/`TOUCHDOWN_CONFIRM`，分别对应 `LOW_LEVEL_DESCENT`/
`TOUCHDOWN_VERIFY`，其余正常 phase 同名。

触地 latch 后，任何 stale、service timeout 或 notify failure 都不能恢复
FullState，只能进入 `GROUND_STOP_UNCONFIRMED` 并要求人工处置。触地前故障则
保持最后安全 reference 并报告 airborne operator intervention，绝不自动空中
disarm。

## 5. 主机安全链路

原实现用 `enqueued_count==0` 推断 stop ACK，这是错误的：safelink worker 会
先 pop/decrement，再真正发 radio。现实现为需要确认的 packet 预登记 ticket；
radio worker 只有对该 exact stop 收到 ACK 后才完成 ticket。

单机 `arm(false)` 的实际顺序为：

```text
lock global broadcast control
→ latch all broadcast control disabled
→ lock target low-level callbacks
→ latch target stream disabled until restart
→ cancel queued CRTP port 3/7/8/13 control packets
→ supersede retry-at-rest, or install a no-ACK replacement for an in-flight old packet
→ cancel/barrier broadcast ports 7/8/13
→ send a fresh normal stop and wait that exact packet's ACK
→ send protocol-v10 port-13 disarm
→ wait firmware command+success response
→ return independent response flags
```

retry-at-rest 的旧控制包会被同一 SafeLink uplink bit 的 normal-stop replacement
取代。已进入 radio call 的旧包无法撤回：old ACK 时丢弃待用 replacement，old
no-ACK 时 replacement 接管该 bit 并先重试。无论哪条分支，随后都发送独立的
fresh normal-stop；replacement 的 ACK 不会误完成 fresh ticket，只有 fresh
stop 自身 ACK 才能置 `stop_link_acked=true`。这能保证 stop 跟随，但不能声称
已经上空的旧包从未执行，因此仍必须做拆桨 nominal 验证并保留人工断电能力；
这不要求在首轮硬件 run 中人为制造 retry 分支。

firmware protocol v10 response没有 transaction ID，且实装 `p->size=2` 只可靠
返回 command+success，因此它不能独自证明最终 disarmed。状态机另外要求至少
两个请求后的 distinct、非占位 Status 清 `IS_ARMED`。
纯状态机的 stop/disarm result 保留 `firmware_response_received`、`accepted`、
`low_level_quiesced` 和 `stop_link_acked` 四个独立布尔证据；缺少任一项都不能
进入 priority cleanup。

priority cleanup 的单机 `NotifySetpointsStop` response 另行报告 `accepted`、
`link_acked`、`message`。状态机只有在 request 被接受且该 exact notify packet
收到 link ACK 时才进入 `FINISHED`。broadcast notify 没有逐机 ACK；Python 与
simulation backend 也没有审计后的 exact ticket，因此都不能伪造此证据。
Arm 与 Notify response 都已有 ROS-independent fail-closed adapter：旧空 response
会映射为所有确认 false。single-aircraft props-off live sender 已受限开放；B001
landing 的真实 request sender 仍随 flight executor 保持关闭。

新增 outstanding gauge 覆盖 queued/in-flight/retry；queue/outstanding 仍只是
诊断，不能替代 ticket。link exception 在本阶段使用的低层 callback、退出
service、单机 high-level callback、connection timer 和 mocap/broadcast send 中
被捕获，gate 保持关闭且该 callback 不会令 server 退出；未使用的 parameter
service 不在此保证内。broadcast emergency 不受 control latch 影响。

selected aircraft 另有 `/<selected>/motor_outputs`，以 10 Hz
`crazyflie_interfaces/msg/LogDataGeneric` 固定记录
`motor.m1..m4,motor.m1req..m4req`，共 8 值、24 B。disarm 的
`motorsStop()` 更新的是 actual driver ratios；因此安全门禁只接受 stop request
guard 之后连续 5 个 fresh 样本中 `motor.m1..m4` 全部严格为 0。
`motor.m1req..m4req` 是诊断值，允许保留 disarm 前的旧非零 controller request，
不参与 zero gate。

即使 actual ratios 为 0，也只证明固件向 motor driver 写入了零 command，不是
物理 RPM、电流或推力测量。nominal props-off 必须由操作者目视并听感确认
电机实际停止；该人工证据不能由 ROS log 替代。

## 6. Reference、记录与分析

B001 默认 reference：nokov1、X、`+0.05 m/s`、50 Hz，3 s hold、0.5 s ramp、
2 s constant、0.5 s ramp-down、3 s hold；总计 451 点。50 Hz 一致性基准：

```text
max |dp/dt - v| = 1.920576e-05 m/s
max |dv/dt - a| = 3.530560e-04 m/s²
```

dry-run 对 B001 reference 和 landing decision 都逐条构造实际 ROS message，
检查 finite、unit quaternion 与 CRTP int16 范围；observed topic CSV 仅表头，
明确证明没有 publish。nominal landing summary 还固定核对 phase tuple 以及恰好
一次 stop/disarm、一次 notify，避免只因偶然到达 `FINISHED` 就报告 passed。

新增的纯离线 props-off dry-run 命令为：

```bash
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/identification/props_off_harness.py \
  --dry-run \
  --robot nokov1 \
  --experiment-id stage2b_props_off \
  --trial-id dryrun_nokov1_001 \
  --output-dir /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/experiment_data/cmd_full_state_identification/stage2b_preflight/props_off_dryrun_nokov1_001
```

它仅用合成 evidence 演练
`PRECHECK → ARM_REQUEST → ARM_VERIFY → FINITE_FULLSTATE → STOP_DISARM →
GROUND_VERIFY → PRIORITY_CLEANUP → POST_NOTIFY_VERIFY → FINISHED`；exact notify ACK
之后还必须出现 fresh Status armed-clear、actual motor zero 和 queue/outstanding
zero。脚本不初始化 ROS、不连接 radio、不 arm/disarm/notify、不发布 FullState；
输出目录拒绝覆盖，core 自己的 `--execute` 在任何 I/O 前硬阻断。live 实装入口是
`/home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/stage2b_props_off_validation.py`。

rosbag recorder 使用独占 lock，不覆盖既有 artifact。只有 rc=0、metadata 可
解析、全部 required topic 存在且 count>0 才标 `finished`。recorder 对其余 topic
仍 opportunistically 请求已配置项，但 motor topic 只请求 selected robot。单机
props-off 的 required 集合严格为 10 项：全局 poses、events、commands，加
selected robot 的 individual pose、Status、motor outputs、connection statistics、
queue depth、outstanding count 和 command topic。selected motor topic 还必须具有
精确的 `crazyflie_interfaces/msg/LogDataGeneric` 类型；断电两机的非 motor topic 与
当前没有 publisher 合同的 timing/diagnostics 为 optional。manifest 快照 selected
单机 YAML 并记录复制后文件的 SHA256。Stage 2B recorder 禁止再复制通用三机
`crazyflies.yaml`；主 config/selected YAML snapshot 只首次写入，内容不同即拒绝，
bag 与 adapter 都不能覆盖旧证据。execute 在 arm 前要求 events/commands 两个
publisher 都已匹配 rosbag subscriber，并各发布一条 evidence；最终 10 个 required
topic（包括 events、commands、selected command/motor）必须全部 count>0。

live adapter 还保留 provider 身份而非只看合并后的 name/type：graph 中只能有一个
`/crazyflie_server` 和一个 selected adapter；selected Arm/Notify service 与六项
selected telemetry 必须只由该 server 提供，全局 poses 必须只有一个 mocap
publisher，events/commands 必须只由 adapter 发布；selected `cmd_full_state` 的
subscriber 在只读 preflight 必须恰好为该 server 与本 adapter recorder；execute
创建唯一 publisher 后才必须再精确包含 `/rosbag2_recorder`，且不得有其他订阅者。这组
ownership gate 在 preflight、Arm 紧前、每个 execute tick、物理停机/ground window
和最终边界持续复核，任一 TOCTOU 变化均 fail-closed。

`--preflight-only` 通过后现在也会发布各一条 no-control event 与 frozen-command
marker；两条都是证据，不创建 FullState publisher 或 Arm/Notify client，也不发送
Crazyflie control packet。因此 preflight bag 的 events/commands 不再天然为 0，
但 selected command topic 仍会缺失或为 0，最终 `state=incomplete` 是这次只读 run
的预期边界，不能把 preflight trial 当成 execute 的完整 10-topic evidence。
nominal execute 只有在 adapter `FINISHED` 后先干净停止 recorder，
再由最终 manifest 同时证明 `state=finished`、`complete=true` 与 10 项全部非零，
才算 rosbag 证据闭环。

离线分析器输出 stream/mocap timing、reference consistency、generated/topic
严格等价、threshold/cross-correlation/model-selected delay、first-order 与
equivalent outer-loop models、train/validation 和 Status 异常。缺字段或不同
时间域必须 `available=false`，不拿 Stage 2A 数字填空。

## 7. 变更范围

Stage 2B 主要文件位于：

```text
crazyflie_transport/config/cmd_full_state_identification.yaml
crazyflie_transport/hover_tests/stage2b_props_off_validation.py
crazyflie_transport/hover_tests/identification/
crazyflie_transport/hover_tests/recording/
crazyflie_transport/hover_tests/analysis/
crazyflie_transport/hover_tests/tests/
crazyflie_transport/docs/
```

主机传输安全修改位于：

```text
crazyflie_interfaces/srv/Arm.srv
crazyflie_interfaces/srv/NotifySetpointsStop.srv
crazyflie/src/crazyflie_server.cpp
crazyflie/config/server.yaml
crazyflie/launch/launch.py
crazyflie_transport/config/stage2b_server_safety.yaml
crazyflie_transport/config/stage2b_nokov1_crazyflies.yaml
crazyflie_transport/config/stage2b_nokov2_crazyflies.yaml
crazyflie_transport/config/stage2b_nokov3_crazyflies.yaml
crazyflie_py/crazyflie_py/crazyflie.py
crazyflie_server_py/crazyflie_server_py/crazyflie_server.py
crazyflie/deps/crazyflie_tools/crazyflie_cpp/
```

用户原有的 `crazyflies.yaml`、motion_capture、RViz 和历史试验修改均未被本次
安全补丁覆盖。

## 8. 验证与当前边界

已完成：

- landing 定向测试全部通过，覆盖 exact Status mask 和独立 firmware response；
- props-off live adapter 纯 DI/state-machine/manifest/TOCTOU failure tests 已通过；
- host safety source-contract 与 native outgoing-state CTest 均通过；
- 四个相关 ROS package 的隔离 colcon build 已通过；
- 未启动节点、未连接 radio、未 arm、未 publish。

最终全套测试数字以本次收尾命令重新生成，不在此手写固定值。

下一门禁是按运行手册三终端流程，首轮只给 nokov1 上电：先用 fresh server/bag/
trial 做 `--preflight-only`，结束所有进程后再用第二组 fresh server/bag/trial 做
nominal `--execute`；nokov2/nokov3 全程断电。两次都必须 source 同一轮 fresh
isolated install、显式选中 nokov1-only YAML 和 safety overlay，绝不复用 preflight
trial 或 trial_009。

execute 有两个不可绕过的 exact phrase：
`PROPS REMOVED; AIRFRAME SECURED; ONLY SELECTED AIRCRAFT POWERED; POWER CUT READY`
与 `MOTORS VISUALLY AND AUDIBLY STOPPED`。第一次确认后还会重新采 fresh preflight
并重核 graph/firmware；第二次确认不能由 actual motor ratio=0 代替。完整绝对路径
和命令见运行手册第 7 节。

首轮 nominal props-off 不制造 queue flood、不拔 radio、不注入迟到 response，
也不在硬件上强造 retry-at-rest / in-flight old ACK / in-flight old no-ACK；三条
SafeLink retry 分支由 deterministic native CTest 覆盖。当前也没有足够可靠的 host
rejection 证据把 post-stop 再发布命令列为必测项，因此不把它写入 nominal gate。

radio loss 只能以后作为独立、明确的破坏性 run。物理拔出 radio 后 server 会
latch runtime error，无法在同一进程热恢复，且 motor telemetry、stop ACK 与 disarm
response 都会中断；状态只能进入 `STOP_UNCONFIRMED`，由操作者立即切断电池并重启
server。该 run 不与 nominal props-off 共用 trial。
即使 nokov1 props-off 得到 `FINISHED` 且 rosbag 10 个 required topic 全部非零，
也只说明这一架的拆桨门禁通过，不释放 B001；仍需 nokov2/nokov3 nominal props-off
及 nokov1 低高度系留。
当前 YAML 中 100 帧 ground median/3 mm std 与 notify remain-valid ROS request
发送器仍以 `runtime_executor_implemented=false` 明确标记为无真实 executor
消费者；notify response adapter 已按 `accepted && link_acked` fail-closed，
dry-run 的 nominal ground 值不构成实场标定证据。
在这些证据复核前，`ready_for_b001=false`，不得使用原
`three_drone_payload_transport_calibration_nokov.py` 采 Stage 2B，也不得复用
或覆盖 trial_009。详细操作见
[`stage2b_cmd_full_state_runbook.md`](stage2b_cmd_full_state_runbook.md)，源码证据见
[`stage2b_full_state_interface_audit.md`](stage2b_full_state_interface_audit.md)。
