# Stage 2B nokov1 props-off incident（2026-08-09）

## 结论

本次结果为 `STOP_UNCONFIRMED`，不是通过。nokov1 已由操作者断电，ROS server、
rosbag 与 live adapter 均已停止。不得基于本次结果重试、进入系留或解除 B001。

本次正向证据只有：拆桨固定、单机隔离门禁通过；firmware 接受 arm 请求；atomic
stop/disarm 返回 `stop_link_acked=true`、`firmware_response_received=true`、
`accepted=true`，且主机 queue/outstanding 在服务返回时为 0。

阻断证据如下：

- 飞控在 `arm(0)` 后启动日志中报告
  `Assert failed at ../vendor/FreeRTOS/timers.c:822`，随后完整重启。该行是
  FreeRTOS 自动重载 timer 重新入队时 `xTimerGenericCommand()` 失败的断言；本场
  配置的 timer command queue 长度为 20。它证明机载执行环境失效，不能当作普通
  ROS 日志漏采。
- 最后一个有效 Status 为 `supervisor_info=522`，随后 Status 过期；因此没有获得
  请求后的两条 distinct `IS_ARMED=0` 证据。
- 最后的 motor log 为 `m1..m4=7000`（armed idle），没有取得 stop marker 后的
  5 条 distinct actual-zero 样本。飞控重启通常会清电机输出，但重启不是 nominal
  stop/disarm 的独立 motor-zero 证明。
- live adapter 发布了 10 条 ROS FullState，但 atomic stop 报告
  `cancelled_queued_low_level_packets=10`。这与发布数完全相同，说明这 10 条命令在
  stop 时仍在主机低层队列，不能声称飞控已收到或消费 FullState。
- rosbag 虽包含 `/nokov1/cmd_full_state` 10 条及其它遥测，但 manifest 为 failed；
  不得人工改写为 finished/passed。

## 权威证据

- trial：`hover_tests/experiment_data/cmd_full_state_identification/`
  `stage2b_props_off_001/props_off_nokov1_20260809_001`
- live summary：上述 trial 的 `props_off_live_summary.json`
- action ledger：上述 trial 的 `props_off_live_actions.csv`
- server log：`/home/nav/.ros/log/crazyflie_server_227137_1786251767138.log`
  （关键行 298–335）
- 实装固件：`2025.09.1`，revision `6532d3876741`，clean
- 本地精确 commit 对象及 FreeRTOS submodule 可重现断言位置；当前本地工作树 HEAD
  `16c5630707e9` 不是实装固件 revision，不可混用行号审计。

trial 是失败实验的原始证据，保持原样；本报告不修改 trial 内容，也不触碰
`payload_001/trial_009`。

## 复验前必须关闭的门禁

1. 定位并修复/规避 `timers.c:822`。至少记录 timer queue 水位、timer daemon/task
   负载和触发 timer；不得仅增大 timeout 或忽略 motor/status stale。
2. 修复 host 调度，使 port 6 外部位姿不能饿死 port 7，并为每一条有限 FullState
   建立“从 ROS 到 exact radio ACK”的逐条证据；仅统计 ROS publish 不够。
3. 在 arm 后立即建立有界控制流，同时仍需请求后的 armed Status；不得让飞机在
   armed-idle 中等待约一整个 1 Hz Status 周期后才开始流。
4. 复验仍须获得 atomic stop ACK、firmware disarm response、两条 distinct
   armed-clear Status、stop marker 后 5 条 actual motor-zero 样本、人工目视/听感
   停机确认，以及完成的 10-topic rosbag manifest。
5. 若选择修改或升级飞控固件，必须先取得明确操作者授权，再重新做三机 revision、
   protocol、FullState/priority/watchdog 审计；不能把 2025.09.1 的审计结论直接套到
   新固件。

在上述门禁关闭前：props-off `--execute=BLOCKED`，B001 `--execute=BLOCKED`。

## 不更换固件条件下的进一步定位

复盘已经把两个因素分开，不能再把事故简化成“motor 日志坏了”：

- exact `6532d3876741` 的 `logStartBlock()` 对每个 log block 先调用
  `xTimerChangePeriod()`，随后又调用等价的 `xTimerStart()`；LED sequence callback
  也有同类重复 timer command。新增 motor block 会增加一个 auto-reload timer 和
  radio 下行量，因此是可疑的压力增量，但现有证据不能证明它单独导致 line 822。
- Stage 2B 事故配置把约 100 Hz 的 external pose 放到 selected unicast connection。
  host priority queue 按 `(CRTP port, sequence)` 排序，所以 port 6 external pose
  持续优先于 port 7 FullState。事故窗口内 unicast ACK 已降到约 9%，10 条
  FullState 又在 stop 时全部仍被取消，符合“port 6 + retry 压住 port 7”的链路
  饥饿，而不是 ROS publish 成功即机载收到。
- 因此 exact FullState ACK service 只能让失败可见并 fail-closed，不能凭自身修复
  port 调度；timer queue 与 host radio queue 也必须分别验证。

当前采用不刷固件的三层无 arm 隔离矩阵：

1. `baseline_no_mocap`：只有 10 Hz pose + 1 Hz Status；
2. `motor_no_mocap`：增加 10 Hz motor log block；
3. `motor_broadcast_mocap`：在第 2 层上增加独立 broadcast connection 的 Nokov
   external pose，明确不使用事故中的 unicast pose 路径。

每层持续 60 秒，检查 stream gap、Status 始终 disarmed、battery、link ACK、host
queue/outstanding 和（后两层）motor firmware timestamp 是否回退。检查器没有
publisher、Arm/Notify client 或控制路径。任何 PASS 只说明该层的 disarmed logging
稳定，绝不解除 props-off 或 B001；三层失败点可用于区分基础 log timer、motor
block 和外部位姿流量。

首次 `baseline_no_mocap` 实装取得连续 pose/Status/queue 数据且没有 timer assert，
但 55 个正式 1 秒 link 窗口中有 2 个低于当时采用的 90%，最低 87.5%；aggregate
仍为 97.356%。原始分析器只检查 aggregate 而一度输出 PASS，该判定已明确作废，
原始 summary/CSV 保留，并另存 corrected reanalysis。门禁已修为“aggregate 与
每窗口均通过”，因此本轮 baseline 最终结论为 FAILED，未继续 motor 层。操作者
随后先把拆桨、未解锁日志隔离的诊断门槛降为 80%，再明确把 Props-off/B001 的
持续链路比率判据同步为 80%。逐条 FullState/stop/notify exact-ACK 仍是硬条件，
B001 的其他阻断仍保持；这份旧采集因没有新增的 ping/receive/RSSI/latency
字段，也不作追认。

随后第二次独立 `baseline_no_mocap` 采集加入上述扩展字段并通过：60.020 秒正式
窗口最低 ACK 95.56%、aggregate 99.294%，queue/outstanding 全程 0，最低电压
3.995 V；4816 次 unicast 中 4727 次为 idle ping、89 次为非 ping 请求。server
日志只有 1 次 boot banner、0 次 `timers.c:822`、0 次 ACK warning；无 Nokov 输入
时有 2 次 Kalman 越界重置，Status latency 为 24–30 ms。本结果只通过日志隔离层 1，
不替代 motor log 或 external-pose 层。

首次 `motor_no_mocap` 的 60 秒数据窗口同样完整，550 个正式 motor 样本的 actual
`m1..m4` 全零且 timestamp 严格递增，最低窗口 ACK 91.30%；但 Ctrl-C 清理时
`crazyflie_server` 以 `SIGSEGV (-11)` 退出，因此整体判 FAILED。根因指向 custom
log publisher 的析构顺序/悬空 user-data 指针；现已让 callback 自持 publisher
`shared_ptr` 并在 `CrazyflieROS` 析构体中先销毁 log block。离线回归通过后，已用
同一 motor-log 配置完成拆桨 hardware shutdown smoke：精确固件
`6532d3876741`、日志块正常启动，Ctrl-C 后进程 clean exit（exit code 0），未再
出现 SIGSEGV。该结果解除的是“关机析构崩溃”阻断；首次 60 秒 motor run 的整体
FAILED 记录不改写。其后 fresh restart 的完整 60.000 秒 motor 复采取得 550 个
正式 motor 样本（raw 600，全部 8 值、actual `m1..m4` 全零、timestamp 严格递增），
queue/outstanding 全程为 0，进程也 clean exit；但最低单窗口 ACK 为 78.846%，低于
已批准的 80% 门槛，虽 aggregate 为 92.254%，仍须判 FAILED。因此 motor 日志与
shutdown 本身已证明可持续工作，但链路稳定性门禁没有通过，不进入
broadcast-mocap 层。

随后将同一只 Crazyradio 2.0 从下级 USB Hub 移至主机 USB 根端口，第三次 fresh
`motor_no_mocap` 完整复采通过：60.009 秒，550 个正式/600 个 raw motor 样本，
8 值完整，actual `m1..m4` 全零，timestamp 严格递增；最低单窗口 ACK 85.567%、
aggregate 93.730%，无低于 80% 的窗口，queue/outstanding 全程为 0，进程 clean
exit，且无 timer assert/reboot。因此 motor/no-mocap 层最终 PASS，可以进入下一
个 broadcast-mocap **只读日志隔离层**；这不放行 Props-off 解锁或 B001。

层 3 首次尝试在正式窗口前由 graph gate 停止：launch 后真实节点名为
`/motion_capture_tracking`，观察器却按 executable 默认名
`/motion_capture_tracking_node` 验证。该合同已修正；同时将当时未包含源码 shutdown
guard 的旧 mocap binary 替换为同一隔离 overlay 的新构建，mock SIGINT exit 0。
层 3 判据也收紧为 raw Nokov ≥80 Hz、gap ≤50 ms、每个 Status broadcast 接收率
≥80%，且 raw/onboard position 最大误差 ≤0.10 m；仅有 publisher 不再足够。
全套离线测试 265 passed，需 fresh restart 重做层 3。

下一次短尝试又暴露 raw `/poses` QoS 合同错误：publisher 是
sensor-data/best-effort，observer 初版为 reliable，故 8.58 秒内 raw 样本为 0 并被
主动终止。server 与新版 mocap 节点均 clean exit；订阅现已切换到
`qos_profile_sensor_data`，专项测试 21 passed，仍须 fresh restart。

第三次 `motor_broadcast_mocap` fresh run 已覆盖完整 60.003 秒。raw Nokov 最大
gap 21.88 ms、最低 broadcast 接收率 96.77%、raw/onboard 最大位置误差 1.62 mm；
601 个 raw motor 样本均为 8 值、actual `m1..m4` 全零且 timestamp 严格递增。
queue 最大 1、outstanding 最大 0，server 与 mocap 均 clean exit，无 timer
assert/reboot。这排除了“motor 日志不能持续采集”和“raw Mocap 没有真正到达”两种
假设。但 55 个单播窗口中有 4 个低于 80%，最低 75.229%（aggregate 88.939%），
所以层 3 仍严格判 FAILED。下一步是离线定位 broadcast Mocap/radio 调度负载，
不是继续反复上电重采；在该阻断闭合前不进入 Props-off Arm/FullState，也不放行
B001。完整 evidence ID 为
`motor_broadcast_mocap_nokov1_20260809_003`。

对“空闲 ping 100 Hz→50 Hz”的单变量候选做了短启动验证：radio stabilization
为连续两次 47/47，但 periodic logs 与 broadcast Mocap 开始后 ACK 立即落至
58.3%–78.9%，最低逐窗口 receive 比率 60.56%。正式 60 秒 observer 尚未创建即
fail-closed 停止；server 在 shutdown 时再次 `SIGSEGV (-11)`。候选已撤销，不得
据此继续上电重试。该结果说明需要同时处理 broadcast/unicast scheduler 和 custom
log shutdown 生命周期，不能把问题简化为“减少 ping 数量”。证据目录为
`motor_broadcast_mocap_nokov1_20260809_004_aborted_idle_ping_50hz`。

恢复原 100 Hz 后的 fresh 重复
`motor_broadcast_mocap_nokov1_20260809_005` 完成 60.002 秒正式观察。电机日志、
raw Nokov、broadcast 接收率、raw/onboard 位姿一致性和 host queue 均通过：601 个
raw motor 样本全部为 8 值且 actual `m1..m4` 全零，raw Nokov 最大 gap 22.45 ms，
最低 broadcast receive 97.80%，最大位置误差 2.56 mm，queue/outstanding 最大
1/0。单播仍有 4/55 个窗口低于 80%，最低 66.667%（aggregate 87.712%），且
Ctrl-C 后 server 再次 `SIGSEGV (-11)`。这证明失败不是 50 Hz 候选独有，也不能用
aggregate 覆盖短窗口失败；继续上电重复同一矩阵没有新增安全价值。

第二次 shutdown 崩溃已离线定位到父对象析构顺序：`broadcaster_` 默认先于
`crazyflies_` 销毁，而后者停止 Status log block 时可能处理末尾包并读取悬空
`cfbc_`。修复显式先清除所有单机对象/log block，再清 broadcaster；同时日志回调
增加 atomic shutdown latch，避免 shutdown 后发布。隔离 C++ build、native CTest
6/6、完整 hover tests 266/266 与 diff check 已通过。该补丁仍需一次拆桨硬件 clean
exit 复核；此前任何 FAILED 记录均不改写。

复验专用 Stage 2B overlay 已同步弃用事故中的 selected-unicast external pose：
`safety.use_unicast_external_pose=false`，位姿走独立 broadcast，Status broadcast
计数与 raw/onboard 一致性继续作为接收证据；FullState/stop/disarm 保持 selected
unicast exact-ACK。基于这些隔离和 fail-closed 门禁，当前只重新开放 nokov1
拆桨固定 Props-off 复验，B001 仍独立硬锁。

## 事故后的离线修复进展

- 新增单机 `/<robot>/send_full_state` service。请求同时携带 ROS `FullState` 与
  `stream_sequence`；响应独立给出 `accepted`、该 exact CRTP packet 的
  `link_acked`、序号回显和 host queue/outstanding。Stage 2B overlay 下原
  `cmd_full_state` topic 只保留 rosbag 证据，不再产生第二份机载命令。
- live adapter 逐条要求 `accepted=true`、`link_acked=true` 且序号精确回显；任一
  timeout/false/mismatch 都关流并进入唯一一次 atomic stop/disarm。这里的 ACK 只
  证明 unicast radio link 收到包，不证明 STM32 estimator/controller 已消费。
- ROS interface 与 C++ server 已完成隔离编译，timeout/no-ACK/wrong-sequence 的
  fail-closed 反例已加入离线测试。
- 已从 exact `6532d3876741` 建立独立固件工作树
  `/home/nav/crazyswarm2/firmware_stage2b_6532d387`。候选补丁去掉 `logStartBlock()`
  与 LED timer callback 中 `xTimerChangePeriod()` 后的重复 `xTimerStart()`，检查保留
  命令的返回值并保留 debugger-visible failure counter；没有修改 queue length，
  也尚未刷入任何飞控。补丁已固化在本地分支
  `stage2b-timer-queue-6532d387`、commit
  `35c1a8a96b06601ca0bfe4e6905951c7f8fd85e9`。
- Bitcraze builder 的 clean `cf21bl` 交叉编译通过，构建身份为
  `2025.09.1 +1 / 35c1a8a96b06 CLEAN`；`cf21bl.bin` 为 270068 bytes，SHA-256
  `71c89aa76158fb9f63124d9b73560eec34da43ad428bcb84b445122e67f8f77f`。
  静态 timer contract 通过。全量 host unit 测试受项目文档列出的
 AddressSanitizer/host entropy `DEADLYSIGNAL` 环境问题阻断，已明确终止，不能记为
  通过；ARM firmware clean build 本身成功。

## 候选固件未写入及原固件回读

操作者曾明确授权仅向 nokov1 刷入候选 `35c1a8a96b06`，但随后基于风险选择保留
原固件，后续不得继续刷写。两次 Bitcraze `cfloader` 尝试均未进入 Flash page
写入阶段：warm-boot 在连接 bootloader 前失败；manual cold-boot 在读取 bootloader
target inventory 时以 `254` 退出。两次输出均没有 `Flashing`、page write 或完成
记录，不能记作刷写成功。

nokov1 完全断电并正常重启后，通过其固定 URI
`radio://0/80/2M/E7E7E7E701` 重新读取全部参数成功；回读结果为：

- CPU UID：`2359360 / 875841297 / 859255350`，与 nokov1 原库存一致；
- `stabilizer.controller=1`；
- `firmware.revision0=1697829767`、`revision1=26433`，定宽重建仍为
  `6532d3876741`；
- `firmware.modified=0`；Param TOC 仍为 302 项、CRC `1636237614`。

因此候选固件没有改变 nokov1；当前批准状态是继续使用原始 clean
`2025.09.1 / 6532d3876741`。候选 binary 仅保留为离线研究产物，不得用于后续
硬件操作，除非操作者另行给出新的明确授权。

这些是离线闭环，不是复验通过。当前选择是不刷写；下一步先执行上述无 arm、
分层 logging stability 检查，再单独决定是否值得继续 props-off 工具链。无论结果
如何，B001 都保持独立硬锁。
