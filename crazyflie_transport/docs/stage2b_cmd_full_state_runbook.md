# Stage 2B `cmd_full_state` 运行与分级验证手册

更新时间：2026-08-08（Asia/Shanghai）
当前状态：**仅 nokov1 拆桨 Props-off 复验已重新开放；B001 仍 `BLOCKED`**

> 2026-08-09 incident：nokov1 在拆桨固定实验中接受 arm，随后飞控因
> `../vendor/FreeRTOS/timers.c:822` 断言而重启。10 条 ROS FullState 在 atomic
> stop 时仍全部位于主机队列并被取消，未形成机载消费证据；重启又中断了
> post-disarm Status 与 motor-zero 窗口。事故后完成了无 arm 分层日志矩阵、逐条
> FullState exact-ACK、broadcast 位姿分离和 host shutdown 生命周期修复；因此
> `props_off_validation.execute_enabled: true` 现只重新开放一次 single-aircraft、
> propellers-removed 复验。它不开放 B001，仍须严格按第 7 节 fresh build、fresh
> server/bag/trial 与两次人工短语执行。完整事故证据见
> `stage2b_props_off_incident_20260809.md`。

## 1. 已经解决与尚未解决的边界

已经解决：

- 三架机实装值已直读：PID、未修改的 `2025.09.1 / 6532d3876741`；
- Stage 2B safety overlay 强制每次 selected server 启动时从 CRTP 读取全部 firmware
  parameter value，graph gate 再把 controller、revision、modified 与完整 CPU UID
  精确对照批准库存；
- dry-run 配置校验和离线分析均将 Status 解释严格绑定到该 release/revision、
  `0x007f` documented mask 与 `0x07ff` audited known mask；
- 精确官方源码已留档并重审；
- Status `0x0080..0x0400` 扩展位已按该固件解释；
- FullState reference、ROS message 映射、记录器、rosbag manifest、离线分析、
  ground-relative 低层下降状态机已实现；
- 单机 motor log 合同、纯状态机与 ROS/radio live adapter 已实现；harness 已将有限
  FullState、atomic stop/disarm、地面证据、单机 notify ACK 和 notify 后复核串成
  可测试的 fail-closed 状态机，live 入口只开放 single-aircraft props-off；
- 主机已有单机 atomic gate → backlog cancel/two-stop retry supersede → broadcast
  barrier → fresh exact stop packet ACK → firmware disarm response，并在地面继续
  要求 fresh Status 清 armed 位；
- 主机已新增逐条 `send_full_state` exact-ACK service；Stage 2B 中 evidence topic
  不再重复下发，adapter 对每个 stream sequence 要求 accepted、link ACK 与回显
  同时成立，任一失败立即关流并收口；
- 通用 `server.yaml` 保留 Stage 2A 兼容默认；Stage 2B 必须显式加载专用 safety
  overlay，禁用 broadcast control、要求本次 server 运行内确认 arm，并保留
  broadcast emergency；高率 external pose 走独立 broadcast connection，selected
  unicast 只承载 exact-ACK FullState/stop/disarm；
- 单机 ground-only notify 的 response 分开报告 request accepted、exact packet
  link ACK 和 message；只有前两项都为真才能结束 landing；
- 所有变更已在隔离 overlay 编译并完成离线测试，不连接硬件。

尚未解决：逐条 ACK 路径尚未取得硬件证据，`6532d3876741` 的 timer-queue 候选修复
虽已形成 clean brushless build `35c1a8a96b06`，但两次 bootloader 工具尝试均在
Flash page 写入前失败；操作者随后决定保留原固件。正常重启后的直接参数回读确认
nokov1 仍为 clean `6532d3876741`。没有形成任何合格 nominal props-off 或低高度
系留证据。
第 7 节现在只对 nokov1 拆桨固定复验开放；未完成本节 fresh isolated build、未取得
操作者当次明确确认或任何门禁失败时，仍不得插 radio/接电/arm。

## 2. 证据留档

三机参数、CPU UID、TOC、精确源码 archive、manifest 和校验和位于：

```text
hover_tests/experiment_data/cmd_full_state_identification/
  stage2b_preflight/firmware_readback_20260808_001/
```

校验：

```bash
cd /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/experiment_data/cmd_full_state_identification/stage2b_preflight/firmware_readback_20260808_001
sha256sum --check SHA256SUMS
sha256sum --check MANIFEST.sha256
```

此目录与 `payload_001/trial_009` 独立。禁止把后续 B001 或 props-off 输出写入
trial_009。

其中 `props_off_param_audit.json` 和三份原始 `listParams` 是“URI/CPU UID/固件”
批准映射的静态锚，不是未来某次连接的在场证明。每次 selected server 新进程仍须
通过下一节所述 CRTP fresh readback；静态 manifest 正确但 live readback 缺失或
不匹配时，必须 fail-closed。

## 3. 离线测试与 dry-run

从源码 workspace 运行：

```bash
cd /home/nav/crazyswarm2/src/crazyswarm2
python3 -m pytest -q crazyflie_transport/hover_tests/tests
```

无 ROS graph dry-run：

```bash
cd /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/cmd_full_state_identification.py \
  --dry-run \
  --no-graph-check \
  --robot nokov1 \
  --experiment-id stage2b_toolchain \
  --trial-id dryrun_001 \
  --output-dir /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/experiment_data/cmd_full_state_identification/stage2b_preflight/dryrun_nokov1_001
```

它生成 B001 reference，逐条构造真实 ROS `FullState` 消息，检查 CRTP int16
范围和 quaternion；landing decision 也逐条经过相同的真实 ROS message mapper，
再完整模拟：

```text
DESCENDING → TOUCHDOWN_CONFIRM → STOP_DISARM → GROUND_VERIFY
→ PRIORITY_CLEANUP → FINISHED
```

这是纯 landing controller 的名称；全局 Stage 2B phase 中前两项分别称为
`LOW_LEVEL_DESCENT` 和 `TOUCHDOWN_VERIFY`，顺序与语义相同。

同时测试 CSV writer shutdown drain。它不会创建 publisher/client，不会 arm、
takeoff、land 或连接 radio。结果始终为 `ready_for_b001=false`。

### 3.1 当前下一步：不刷固件、无 arm 的分层日志稳定性

先做离线合同回归；这条命令不导入 ROS、不连接 radio：

```bash
cd /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport
python3 hover_tests/stage2b_disarmed_log_stability.py \
  --dry-run \
  --profile baseline_no_mocap
```

硬件观察必须严格按下列顺序，每层使用新的 output 目录，且 server 之间完全停止并
重新启动。三层都只订阅遥测，永不创建 control publisher、Arm/Notify client，飞机
必须始终 disarmed。当前先由操作者单独确认后再执行，不要把下列命令与 props-off
第 7 节混用。

层 1（基础 log timer，不启动 Nokov node，不创建 motor block）的 server：

```bash
source /opt/ros/humble/setup.bash
export STAGE2B_BUILD_ROOT=/tmp/stage2b_colcon_build_XXXXXX
source "${STAGE2B_BUILD_ROOT}/install/setup.bash"
ros2 launch crazyflie launch.py \
  backend:=cpp teleop:=False rviz:=False mocap:=False \
  crazyflies_yaml_file:=/home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/config/stage2b_nokov1_logging_baseline_crazyflies.yaml \
  server_safety_yaml_file:=/home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/config/stage2b_logging_stability_server.yaml
```

另一个同样 source 的终端运行：

```bash
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/stage2b_disarmed_log_stability.py \
  --observe \
  --robot nokov1 \
  --profile baseline_no_mocap \
  --output-dir /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/experiment_data/cmd_full_state_identification/stage2b_log_stability_001/baseline_nokov1_001
```

层 1 PASS 后完全停止 server 并给飞机断电。层 2 把 crazyflies 文件换成
`stage2b_nokov1_logging_motor_crazyflies.yaml`，仍用 `mocap:=False`，observer profile
换成 `motor_no_mocap`、使用新的 output 目录。层 3 再 fresh restart，将 launch 改为
`mocap:=True`，仍使用 motor crazyflies 文件，observer profile 换成
`motor_broadcast_mocap`。专用 overlay 明确
`safety.use_unicast_external_pose=false`，所以层 3 的 Nokov 更新走独立 broadcast
connection，不复现事故中的 port 6 unicast 饥饿路径。

层 3 还必须订阅由精确节点 `/motion_capture_tracking` 发布的 `/poses`，并对选中的
`nokov1` 强制检查：raw Nokov 频率至少 80 Hz、最大 gap 50 ms、每个正式 Status
窗口的 `num_rx_broadcast/num_tx_broadcast` 不低于 80%，以及时间最近邻的 onboard
position 与 raw Nokov position 最大误差不超过 0.10 m。仅看到 `/poses` publisher
存在不算通过；缺 body、重复 body、非有限值、广播计数缺失或位置不一致均
fail-closed。

每层要求 60 秒，检查 10 Hz pose、1 Hz Status、link stats、20 Hz queue/outstanding；
层 2/3 还要求 10 Hz、8-value motor block 连续且 firmware timestamp 不重复/回退。
日志隔离层的 link 门禁既检查全程 aggregate ACK，也要求每一个有发送量的 1 秒
窗口都不低于 80%；不得用大量高 ACK 窗口稀释偶发的低 ACK 窗口。Props-off
执行链的 `min_unicast_ack_rate` 也由操作者明确调整为 80%，server 启动日志前的
连续健康窗口使用同一配置值。每一条 FullState/stop/notify 的 exact ACK 仍必须为
真；B001 也没有因比率门槛调整而放行。
actual `motor.m1..m4=0` 只证明固件给 driver 的命令为零，不是 RPM/电流测量。层 1
没有 onboard timestamp，因此其 summary 会明确
`firmware_reset_detection_available=false`；它只能排除明显 gap/server loss，不能
单独证明飞控从未复位。

判读矩阵：

- 层 1 失败：基础 firmware logging/timer 或 link 已不稳定，停止 Stage 2B 硬件工作；
- 层 1 PASS、层 2 失败：motor log block/新增 timer 或下行量是主要增量；motor
  evidence 不得静默删除后继续 props-off；
- 层 2 PASS、层 3 失败：Nokov broadcast/radio 切换负载仍不稳定；
- 三层 PASS：只允许进入下一项“控制 transport 的拆桨验证设计复核”，仍不允许
  arm、props-off execute 或 B001。

任一 summary 都固定写 `props_off_released=false`、`b001_released=false`，并与
`payload_001/trial_009` 完全分开。

纯离线 props-off harness dry-run：

```bash
cd /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/identification/props_off_harness.py \
  --dry-run \
  --robot nokov1 \
  --experiment-id stage2b_props_off \
  --trial-id dryrun_nokov1_001 \
  --output-dir /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/experiment_data/cmd_full_state_identification/stage2b_preflight/props_off_dryrun_nokov1_001
```

`--output-dir` 必须是尚不存在的新目录。该命令只用合成证据演练：

```text
PRECHECK → ARM_REQUEST → ARM_VERIFY → FINITE_FULLSTATE
→ STOP_DISARM → GROUND_VERIFY → PRIORITY_CLEANUP
→ POST_NOTIFY_VERIFY → FINISHED
```

故障终态是 `SAFE_ABORTED` 或 `STOP_UNCONFIRMED`；arm request 之后的任何异常都会
永久关流，并最多发起一次 atomic stop/disarm，不能恢复 FullState。nominal
dry-run 固定检查一次 arm、有限条 FullState、一次 stop/disarm、一次单机 notify，
并在 exact notify ACK 后再次要求 fresh Status armed-clear、actual motor zero 和
queue/outstanding zero，才进入 `FINISHED`。输出
`props_off_events.csv`、`props_off_actions.csv`、`props_off_summary.json` 和
`SHA256SUMS`，且拒绝覆盖已有目录。

这个纯 core 脚本不初始化 ROS、不连接 radio、不调用 arm/disarm/notify service，
也不发布 FullState；它自己的 `--execute` 仍在任何 I/O 前硬拒绝。真实 props-off
入口是第 7 节的绝对路径
`hover_tests/stage2b_props_off_validation.py`，不要把两个入口混用。

## 4. 隔离构建（已验证的方式）

以下只构建到一个新建的 `/tmp` 空目录，不会替换当前 install。每轮必须重新执行
`mktemp` 并保留其输出，禁止复用旧 build/install：

```bash
source /opt/ros/humble/setup.bash
source /home/nav/crazyswarm2/install/setup.bash
export STAGE2B_BUILD_ROOT="$(mktemp -d /tmp/stage2b_colcon_build_XXXXXX)"
echo "STAGE2B_BUILD_ROOT=${STAGE2B_BUILD_ROOT}"
cd /home/nav/crazyswarm2
colcon --log-base "${STAGE2B_BUILD_ROOT}/log" build \
  --packages-select \
    crazyflie_interfaces crazyflie_py crazyflie_server_py crazyflie \
  --build-base "${STAGE2B_BUILD_ROOT}/build" \
  --install-base "${STAGE2B_BUILD_ROOT}/install"
source "${STAGE2B_BUILD_ROOT}/install/setup.bash"
ros2 pkg prefix crazyflie_interfaces
ros2 pkg prefix crazyflie
```

该构建流程已离线验证；现场仍必须保存本轮成功日志，不引用旧的固定测试数字。
`Arm.srv`、`NotifySetpointsStop.srv` 和 C++ ABI 都有变化，
因此不能只替换一个可执行文件；正式 props-off 前必须 clean rebuild 所有四包、
重新 source 并重启 server。两条 `ros2 pkg prefix` 输出都必须位于本轮
`${STAGE2B_BUILD_ROOT}/install` 下；否则禁止继续。保存 build-root 路径、完整
build log 和 prefix 输出。不要在旧 server 仍运行时混用新旧 interface，也不要
在未重新 source 该 overlay 的新终端直接执行下一节。

## 5. ROS graph 只读检查

通用 `crazyflie/config/server.yaml` 保持 Stage 2A 兼容默认参数和 arm 的 legacy
fire-and-forget 门：broadcast control 开启、stop/notify/confirmed-arm latch 关闭、
额外 connection/queue diagnostics 关闭；generic arm timeout 的 response 会如实
报告 `accepted=false`，但不会关闭 host control gate。这不表示所有内部路径与旧版
完全相同：单机 disarm 现在会建立一次短暂的全局 broadcast barrier，并取消已排队
的共享 broadcast control 包；其他飞机仍依赖 broadcast 飞行时不得混用该操作。
通用配置本身**不满足 Stage 2B**，其兼容行为也不能作为 Stage 2B arm 证据。
通用配置的 `firmware_params.query_all_values_on_connect=false` 与
`firmware_params.lock_runtime_updates_on_connect=false` 保持不变；只有 Stage 2B
专用 safety overlay 将二者都强制为 `true`。锁定模式调用
`requestParamToc(forceNoCache=true, requestValues=true)`：不使用 TOC cache，并在
本次连接读取机载 value。随后 `<selected>.params.*` 以 read-only descriptor 发布，
声明时 `ignore_override=true`，所以 launch/YAML 中同名 ROS override 不能伪造读值；
`all.params.*` broadcast-write namespace 在此模式下保持 undeclared。
拆桨准备完成后，操作者必须把专用文件作为
最后一个 server 参数 overlay 显式传入：

```bash
ros2 launch crazyflie launch.py \
  teleop:=False \
  backend:=cpp \
  crazyflies_yaml_file:=/home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/config/stage2b_nokov1_crazyflies.yaml \
  server_safety_yaml_file:=/home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/config/stage2b_server_safety.yaml
```

`server_safety_yaml_file` 默认空，因此漏写不会改变 Stage 2A；但 Stage 2B dry-run
graph gate 会明确失败。不得在 server 已运行后用 `ros2 param load` 替代启动时
overlay，因为 server 在构造时缓存这些安全参数。

`crazyflies_yaml_file` 也必须显式指向与本次目标相同的单机隔离文件；不得改写或
复用通用 `crazyflie/config/crazyflies.yaml`：

| `--robot` | 必须传给 launch 的单机文件 |
|---|---|
| `nokov1` | `crazyflie_transport/config/stage2b_nokov1_crazyflies.yaml` |
| `nokov2` | `crazyflie_transport/config/stage2b_nokov2_crazyflies.yaml` |
| `nokov3` | `crazyflie_transport/config/stage2b_nokov3_crazyflies.yaml` |

三份文件都只列出并启用目标机，且固定 URI、vendor mocap、Kalman estimator=2、
PID controller=1、pose=10 Hz 和 Status=1 Hz。逐机切换时必须先停掉并重启 server，
同时切换 launch 文件、`--robot` 和 rosbag `--robot`；不得在同一 server run 中
热切换。将实际使用的单机 YAML、SHA256 和 launch 命令一起留档。

仓库 `teleop.cpp` 仍是 legacy 演示客户端：它不消费 Arm/Notify 的新确认字段，
并保留旧的 notify→high-level land 交接。它只保证接口编译兼容，不是 Stage 2B
执行器；因此上面的 `teleop:=False` 是硬要求，不能省略。

操作者启动并确认使用重建后的 C++ backend 后，运行：

```bash
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/cmd_full_state_identification.py \
  --dry-run \
  --robot nokov1 \
  --experiment-id stage2b_toolchain \
  --trial-id graph_check_001 \
  --output-dir /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/experiment_data/cmd_full_state_identification/stage2b_preflight/graph_check_nokov1_001
```

以上 launch 和 graph dry-run 必须在上一节已 source 本轮隔离 install 的同一终端
环境中执行；若换终端，先按留档的 build-root 路径重新 source 并复核两个 package
prefix。`--output-dir` 必须是本轮尚不存在的新目录；工具拒绝覆盖。不得依赖默认
`/tmp/stage2b_dry_run_*` 作为 props-off 证据。

dry-run 会同时调用 `/crazyflie_server/get_parameters` 和
`/crazyflie_server/describe_parameters`；只有 value 与 descriptor 两份响应都完整
才继续。它自动核对
`firmware_params.query_all_values_on_connect=true`、
`firmware_params.lock_runtime_updates_on_connect=true`、所有 timeout/diagnostics 和
四个 safety gate，同时读取三架 `robots.<name>.uri`：
必须恰好只有 selected robot 被声明且 URI 精确匹配，另外两项必须 NOT_SET。
因此用通用三机 YAML 启动时，即使 selected FullState topic 存在，graph gate 也
会失败。FullState topic 检查只要求本次 selected robot；未来三机执行必须另加
明确的三机门禁，不能借用本单机判定。

同一次 graph gate 还读取 selected server 本次启动时形成的：

```text
<selected>.params.stabilizer.controller = 1
<selected>.params.firmware.revision0 = 1697829767  # 6532d387
<selected>.params.firmware.revision1 = 26433       # 6741
<selected>.params.firmware.modified  = 0
<selected>.params.cpu.id0/id1/id2    = approved inventory tuple
```

批准 CPU tuple 分别是 nokov1 `(2359360,875841297,859255350)`、nokov2
`(2555957,875841297,859255350)`、nokov3 `(2293826,875841297,859255350)`。
这些值缺失、ROS parameter 类型不是 integer、任一值不匹配，或全部 12 项
Stage 2B startup/server parameter、selected URI、7 项 selected firmware/CPU value
中任一已声明 descriptor 不是 `read_only=true` 时
`runtime_graph_ready=false`；不能拿静态 audit manifest 或 ROS 参数名“存在”代替
本次 CRTP 读值。另可人工复核关键 safety 值：

```bash
ros2 param get /crazyflie_server safety.enable_broadcast_control
ros2 param get /crazyflie_server safety.latch_low_level_stop_until_restart
ros2 param get /crazyflie_server safety.require_stop_latch_before_notify
ros2 param get /crazyflie_server safety.require_confirmed_arm_before_control
ros2 param get /crazyflie_server firmware_params.query_all_values_on_connect
ros2 param get /crazyflie_server firmware_params.lock_runtime_updates_on_connect
```

期望依次为 `False`、`True`、`True`、`True`、`True`、`True`。任一参数缺失或不匹配时
`runtime_graph_ready=false`。出现 `/all/cmd_full_state` 或 `/all/arm` publisher
并不等于包已发出，但 Stage 2B 验证期间仍应将这类 publisher 全部停掉，形成
“配置拒绝 + graph 无发布者”双门禁。

## 6. rosbag 配套

仅 dry-run：

```bash
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/recording/record_cmd_full_state_identification_bag.py \
  --dry-run \
  --robot nokov1 \
  --experiment-id stage2b_toolchain \
  --trial-id bag_dryrun_001
```

真实 recorder 必须先进入 `state=recording`、`ready_for_flight=true`，且 storage
已创建。结束后只有 metadata 可解析、必需 topic 存在且 count>0、进程 rc=0
才标 `finished`。队列与 outstanding topic分别记录；二者均是诊断，不能替代
exact stop ticket ACK。

recorder 仍 opportunistically 请求其余已配置 topic，以便意外上电的 peer 也留下
证据；但 motor topic 只请求 selected robot 的
`/<selected>/motor_outputs`，不会请求两架断电 peer 的 motor topic。完成判定要求
10 项：全局 `/poses`、events、commands，加 selected robot 的 individual pose、
Status、motor outputs、connection statistics、queue depth、outstanding count 和
`cmd_full_state`。selected motor topic 的消息类型必须为
`crazyflie_interfaces/msg/LogDataGeneric`，缺失、类型不符或 count=0 都会失败。
断电两机的非 motor topic，以及当前没有明确 publisher 合同的 timing/diagnostics，
只作为 optional，缺失或 count=0 不会让单机 manifest 失败。manifest 会快照与
selected robot 对应的单机 YAML 并记录其 SHA256；若同名快照已有不同内容则拒绝
复用 trial。Stage 2B recorder 明确禁止复制通用三机 `crazyflies.yaml`，避免产生
与 selected-only YAML 相冲突的身份快照；主 config 与 selected-only YAML 都只允许
首次写入，已存在且内容不同必须报错，bag/adapter 均不得覆盖证据。

## 7. Props-off 三终端实装流程（首轮仅 nokov1）

唯一 live 入口是：

```text
/home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/stage2b_props_off_validation.py
```

它只开放 single-aircraft、propellers-off 的 `--preflight-only` 和 `--execute`，不是
B001，不会 takeoff/land，不使用 `/all/*` control，也没有 radio-loss 路径。首轮只
允许 nokov1：拆除全部桨叶、机械固定机体、nokov2/nokov3 断电，操作者一只手可随时
切断 nokov1 电池。不得用手工 `ros2 topic pub`/`ros2 service call` 绕过入口。

下面两次 run 共用第 4 节刚生成的 isolated install，但必须使用**不同 trial、fresh
server、fresh rosbag**。把每个终端中的 `/tmp/stage2b_colcon_build_XXXXXX` 替换为
第 4 节实际打印并留档的绝对 build root；任何 package prefix 不在该 install 下就
停止。示例 ID 若已存在，增加编号，绝不能复用、清空或覆盖，尤其不能指向
trial_009。live adapter 的输出目录固定为 `--rosbag-manifest` 的父 trial root，下面
刻意省略 `--output-dir`；若显式传入，它也必须与该父目录完全相同。

### 7.1 第一次：只读 `--preflight-only`

终端 1：插 radio、只给拆桨固定后的 nokov1 接电，然后启动 fresh 单机 server：

```bash
source /opt/ros/humble/setup.bash
export STAGE2B_BUILD_ROOT=/tmp/stage2b_colcon_build_XXXXXX
source "${STAGE2B_BUILD_ROOT}/install/setup.bash"
ros2 launch crazyflie launch.py \
  teleop:=False \
  backend:=cpp \
  crazyflies_yaml_file:=/home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/config/stage2b_nokov1_crazyflies.yaml \
  server_safety_yaml_file:=/home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/config/stage2b_server_safety.yaml
```

该 server 必须重新做 no-cache CRTP TOC/value readback，并只出现 nokov1 URI。若
nokov2/nokov3 被声明、readback/CPU UID 不匹配或 overlay 两个 firmware lock 参数
不是 true，后续 adapter 会 fail-closed。

终端 2：source 同一 isolated install，启动 fresh preflight rosbag；该命令保持前台
运行：

```bash
source /opt/ros/humble/setup.bash
export STAGE2B_BUILD_ROOT=/tmp/stage2b_colcon_build_XXXXXX
source "${STAGE2B_BUILD_ROOT}/install/setup.bash"
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/recording/record_cmd_full_state_identification_bag.py \
  --config /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/config/cmd_full_state_identification.yaml \
  --robot nokov1 \
  --experiment-id stage2b_props_off_001 \
  --trial-id preflight_nokov1_001
```

等待以下 manifest 出现 `state=recording`、`ready_for_flight=true` 且有有效的独立
rosbag PID：

```text
/home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/experiment_data/cmd_full_state_identification/stage2b_props_off_001/preflight_nokov1_001/rosbag_manifest.json
```

终端 3：source 同一 isolated install，运行只读门禁：

```bash
source /opt/ros/humble/setup.bash
export STAGE2B_BUILD_ROOT=/tmp/stage2b_colcon_build_XXXXXX
source "${STAGE2B_BUILD_ROOT}/install/setup.bash"
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/stage2b_props_off_validation.py \
  --preflight-only \
  --config /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/config/cmd_full_state_identification.yaml \
  --robot nokov1 \
  --experiment-id stage2b_props_off_001 \
  --trial-id preflight_nokov1_001 \
  --rosbag-manifest /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/experiment_data/cmd_full_state_identification/stage2b_props_off_001/preflight_nokov1_001/rosbag_manifest.json
```

`--preflight-only` 只创建非控制 telemetry subscriptions 与 evidence recorder：不会
创建 FullState publisher，也不会创建 Arm/Notify client，更不会 arm。它同时核对
selected-only URI、fresh immutable firmware snapshot、10 个 required topic/type、
manifest/config hash、raw/onboard pose chain、两个 disarmed CAN_BE_ARMED Status、
五个 preflight actual-motor zeros、三个 queue/outstanding 双零、电压/PM state 和
unicast ACK rate。live graph 不只核名字/type，还持续做 endpoint ownership gate：

- ROS graph 中必须恰好一个 `/crazyflie_server` 和一个
  `/stage2b_props_off_nokov1`；
- `/nokov1/arm`、`/nokov1/notify_setpoints_stop` 及 nokov1 的 individual pose、
  Status、motor、connection/queue/outstanding telemetry 必须各自只由该
  `/crazyflie_server` 提供；全局 `/poses` 必须恰好一个 mocap publisher；
- events/commands 必须只由本 adapter 发布；只读 preflight 尚未创建
  `/nokov1/cmd_full_state` publisher 时，该 topic 必须恰好由
  `/crazyflie_server` 与本 adapter recorder 订阅，rosbag2 此时通常不会为一个没有
  publisher 的 topic 建立订阅。execute 创建唯一且有界的 publisher 后，门禁立即
  收紧为恰好 `/crazyflie_server`、本 adapter recorder 与 `/rosbag2_recorder`
  三者，不能有第四个订阅者；Arm 前和每个控制周期都重复核验。

rosbag PID 存活且 events/commands 两个 evidence publisher 均已匹配 subscriber
也是 preflight gate。通过后 adapter 会各发布一条纯证据、no-control 的 event 与
frozen-command marker，然后才报告 `PREFLIGHT_ONLY_PASSED`；因此干净停止 bag 后
这两个 required topic 不应再天然为 0。该 marker 不发送 Crazyflie control packet，
不改变“未创建 FullState/Arm/Notify interface”的只读边界；selected
`/nokov1/cmd_full_state` 仍不会被发布，所以 preflight bag 不是 execute 的 10-topic
完成证据。

只有结果为 `PREFLIGHT_ONLY_PASSED` 才继续。随后在终端 2 用 Ctrl-C 干净结束这次
bag；最终 manifest 中 events/commands 应各自 `count>0`，而 selected
`cmd_full_state` 缺失或 `count=0`、整体 `state=incomplete` 是 read-only run 的预期
边界，不是 execute 完成证据。然后在终端 1 停 server，并断开 nokov1 电池。
**这份 preflight trial 永远不转作 execute trial**；下一次必须换 trial ID、重启
server，让 CRTP 身份读回和所有进程/锁/证据从零开始。

### 7.2 第二次：fresh nominal `--execute`

再次确认桨叶仍全部拆除、机体仍固定、只有 nokov1 上电。终端 1 用 7.1 的同一
launch 命令启动一个 fresh server。终端 2 改用全新 trial 启动 fresh rosbag：

```bash
source /opt/ros/humble/setup.bash
export STAGE2B_BUILD_ROOT=/tmp/stage2b_colcon_build_XXXXXX
source "${STAGE2B_BUILD_ROOT}/install/setup.bash"
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/recording/record_cmd_full_state_identification_bag.py \
  --config /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/config/cmd_full_state_identification.yaml \
  --robot nokov1 \
  --experiment-id stage2b_props_off_001 \
  --trial-id execute_nokov1_001
```

待新 manifest 为 recording/ready 后，终端 3 执行：

```bash
source /opt/ros/humble/setup.bash
export STAGE2B_BUILD_ROOT=/tmp/stage2b_colcon_build_XXXXXX
source "${STAGE2B_BUILD_ROOT}/install/setup.bash"
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/stage2b_props_off_validation.py \
  --execute \
  --config /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/config/cmd_full_state_identification.yaml \
  --robot nokov1 \
  --experiment-id stage2b_props_off_001 \
  --trial-id execute_nokov1_001 \
  --rosbag-manifest /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/experiment_data/cmd_full_state_identification/stage2b_props_off_001/execute_nokov1_001/rosbag_manifest.json
```

第一次交互确认必须逐字符输入，不能由命令行 flag 跳过：

```text
PROPS REMOVED; AIRFRAME SECURED; ONLY SELECTED AIRCRAFT POWERED; POWER CUT READY
```

输入后 adapter 会在**创建任何 flight publisher/client 之前**重新采集 fresh window，
并在同一 runtime context 重读 graph、URI、immutable firmware/CPU snapshot。随后只
创建 selected publisher/client；arm 前要求 rosbag 进程仍存活，且
`/transport_experiment/events` 与 `/transport_experiment/commands` 两个 publisher
都已经匹配 rosbag subscriber。adapter 会在 arm 前分别发布 event 和 frozen-command
evidence，保证 execute bag 中二者非零；endpoint ownership 会在 initial preflight、
第一次确认后、flight interface 创建后、Arm(true) 紧前、每个 execute/stream tick、
人工停机确认等待、fresh ground window 与最终 `FINISHED` 边界持续复核。任何时点
出现第二个 server、错误 service/topic provider、额外 command subscriber、bag 消失
或 events/commands 失配都 fail-closed。

修复后设计的 nominal 动作严格为一次 arm、50 Hz 的 10 个 frozen-pose FullState
（0.2 s）；每条同时写 evidence topic，并经 selected `send_full_state` service 等待
exact radio-link ACK 与 stream sequence 回显。随后一次
atomic disarm、一次 single-aircraft notify。disarm 必须同时证明 fresh stop ticket
ACK、firmware response、low-level quiesced、两个 post-request armed-clear Status、
三个 queue/outstanding 双零，以及 stop guard 后五个 fresh actual-motor strict zeros。
`motor.m1req..m4req` 可以 stale/nonzero，只作诊断。

FullState exact ACK 仅证明 unicast radio link receipt；STM32 是否持续运行和消费命令
仍须由请求后的 Status、actual motor output、pose 与最终 nominal stop 证据共同约束。

自动证据成立后会出现第二个、8 s 内完成的精确确认：

```text
MOTORS VISUALLY AND AUDIBLY STOPPED
```

actual `motor.m1..m4=0` 只证明固件给 driver 的 command 为零，不是 RPM、电流或
推力测量，所以第二句话必须由现场目视/听感后亲自输入。之后 adapter 再采 fresh
ground windows，才发送 single-aircraft notify；exact notify ACK 后还要通过
`POST_NOTIFY_VERIFY` 才能 `FINISHED`。

### 7.3 收尾、rosbag 完整性和失败动作

live CSV/JSON 与 bag 共用本次 trial root，但各自有独占 lock，任何既有 sidecar、
CSV、summary、bag 或内容不同的 config snapshot 都会拒绝覆盖。execute 成功后，
终端 3 必须显示 `Props-off validation passed. This does not release B001.`；再在终端 2
Ctrl-C 干净结束 bag。live summary 的 `FINISHED` 不能单独判定证据完成；必须在
recorder 已退出后重新读取最终 manifest，交叉确认它为 `state=finished`、
`complete=true`，且 10 个 required topic 全部存在并各自 `count>0`。只有 selected
motor topic 类型匹配、metadata 可解析、recorder rc=0 时才会形成该最终状态；其余
9 项的精确 live type 已由 preflight graph 合同先行核对。
尤其 events、commands、selected `cmd_full_state` 和 selected motor topic 都必须非零。

可在 bag 停止后只读核验：

```bash
python3 - <<'PY'
import json
from pathlib import Path

root = Path("/home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/experiment_data/cmd_full_state_identification/stage2b_props_off_001/execute_nokov1_001")
summary = json.loads((root / "props_off_live_summary.json").read_text())
manifest = json.loads((root / "rosbag_manifest.json").read_text())
assert summary["passed"] is True
assert summary["final_phase"] == "FINISHED"
assert summary["b001_released"] is False
assert manifest["state"] == "finished" and manifest["complete"] is True
assert len(manifest["required_topics"]) == 10
assert not manifest["missing_required_topics"]
assert not manifest["zero_message_required_topics"]
for topic in ("/transport_experiment/events", "/transport_experiment/commands"):
    assert manifest["topic_message_counts"][topic] > 0
print("nominal props-off evidence complete; B001 remains blocked")
PY
```

通过后断开 nokov1 电池并停 fresh server。任何 pre-arm failure 都禁止 arm；任何已
尝试 arm 后的 exception/timeout/gate loss 都永久关流并最多补一次 bounded atomic
disarm。只要结果不是完整 `FINISHED`，操作者都必须**立即切断 selected aircraft
电池，不依赖 radio 恢复**，保留失败 trial 后修复重测，绝不能直接进入系留。

本轮 nominal props-off 不制造 queue flood、不拔 radio、不注入迟到 response，也
不在硬件上强造 retry 三分支或 post-stop negative。radio loss 只允许未来独立的
破坏性 trial；拔出后 server 不热恢复，只能 `STOP_UNCONFIRMED`、人工断电并重启。

## 8. 低高度系留门禁

三机分别通过 props-off 后，只对 nokov1：无载、低高度、物理系留、清空场地、
独立 emergency 操作者在位。起飞前采集至少 100 个 distinct mocap frame，计算
本场 ground_z；标准差必须不超过 3 mm。然后验证：

- z reference 单调、连续，最大速度/加速度满足 YAML；
- actual touchdown 围绕 ground_z，而不是围绕 below-ground reference；
- 触地前绝不 stop/disarm；触地 latch 后绝不恢复 FullState；
- 短时 mocap/Status dropout、scheduler lateness、radio degradation 下的行为；
- stop ACK、disarm response、Status clear、motor zero、ground-only single notify
  exact ACK 的完整顺序。

below-ground 最终参考当前仅是保守初值 20 mm，开始允许 touchdown dwell 的
最小 reference 深度为 YAML 中显式的 5 mm；二者都绝不能未经系留数据就作为
最终飞行参数。阈值需按实际 rigid-body 原点和地面姿态重新标定。

注意：当前没有真实 flight executor。YAML 的 100 帧 distinct median/3 mm std
门禁以及 `notify_setpoints_stop_valid_ms` 的真实 ROS request 发送器仍是待实现规格；
response→landing evidence adapter 已按 `accepted && link_acked` fail-closed。
dry-run 使用固定的 `dry_run_nominal_ground_z_m`，不会冒充完成实场 ground 标定
或真实 request 映射。这也是 `runtime_executor_implemented=false` 和 B001 硬阻断
的一部分。

## 9. 离线分析

```bash
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/analysis/analysis_cmd_full_state_response.py \
  hover_tests/experiment_data/cmd_full_state_identification/<experiment>/<trial>
```

分析器对 timing、reference/topic 等价性、三种 delay、两类模型、Status
placeholder、固件扩展位和 unknown mask 做 fail-closed 处理。原 CSV 永远保留。

## 10. 当前没有 B001 实飞命令

`cmd_full_state_identification.py --execute` 仍会在任何 Crazyswarm 初始化之前退出。
第 7 节 `stage2b_props_off_validation.py --execute` 只开放拆桨固定验证，summary 永远
写 `b001_released=false`，不能被解释为飞行放行。三架 nominal props-off 和 nokov1
tether 证据经复核后，才由操作者单独确认并在本手册新增唯一的 B001 命令；不得继续用
`three_drone_payload_transport_calibration_nokov.py` 代替 Stage 2B。
