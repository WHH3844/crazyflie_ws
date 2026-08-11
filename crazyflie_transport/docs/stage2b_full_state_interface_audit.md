# Stage 2B `cmd_full_state` 精确固件与安全退出审计

审计日期：2026-08-08（Asia/Shanghai）
实装对象：nokov1、nokov2、nokov3（无刷）
实装固件：Bitcraze `2025.09.1`，revision `6532d3876741`
当前 B001 判定：**`BLOCKED`（live adapter 已离线通过，等待 nominal 拆桨与低高度系留）**

## 1. 结论先行

先前的两个 `UNKNOWN` 已经关闭：三架机均由本次连接的 CRTP 参数读回确认
为 `stabilizer.controller=1`（PID），固件均为未修改的
`6532d3876741`。该 revision 对应官方完整 commit
`6532d3876741c3e14fb3fd2626d506d06bb1d147`、tag `2025.09.1`。
用户认为这版无刷固件稳定，因此本方案保留现有固件，不要求升级或重刷。

精确源码审计也已完成。结论是：

- PID 下，连续降低 FullState 的 `position.z` 可以形成位置闭环下降；只给负
  `velocity.z`、却固定 `position.z`，不会得到所设想的速度前馈下降。
- 不能在空中做 `notifySetpointsStop -> land`，也不能靠紧邻的
  `land -> notifySetpointsStop` 解决交接；主机 port priority 和缺少 land
  机载处理应答使这两种顺序都不可证明安全。
- 正常路径改为全程低层 FullState 下降，按本场独立 `ground_z` 多帧确认触地，
  然后原子关流、取消未发送旧低层包、等待**具体 stop 包**的链路 ACK，再请求
  单机 disarm；最后用请求之后的 distinct、非占位 Status 清除 `IS_ARMED`
  做第二证据。notify 只允许在已确认地面和 disarm 后清理 priority。
- 该状态机、消息映射、逐包 ACK、服务响应、motor evidence、纯离线 harness 与
  single-aircraft props-off live adapter 均已实现并完成离线测试；但尚未部署到当前
  install，也未做任何硬件验证，所以 B001 仍然硬阻断。首轮 live 只允许 nokov1，
  nokov2/nokov3 断电；props-off `FINISHED` 也不会释放 B001。

## 2. 三机直读证据

证据目录：

`hover_tests/experiment_data/cmd_full_state_identification/stage2b_preflight/firmware_readback_20260808_001`

| 飞机 | URI | controller | revision | modified | CPU id0/id1/id2 |
|---|---|---:|---|---:|---|
| nokov1 | `radio://0/80/2M/E7E7E7E701` | 1 / PID | `6532d3876741` | 0 | `2359360/875841297/859255350` |
| nokov2 | `radio://0/80/2M/E7E7E7E702` | 1 / PID | `6532d3876741` | 0 | `2555957/875841297/859255350` |
| nokov3 | `radio://0/80/2M/E7E7E7E703` | 1 / PID | `6532d3876741` | 0 | `2293826/875841297/859255350` |

三份输出均有 302 项 TOC、CRC `1636237614`。`found cache` 只表示 TOC
结构来自缓存；`listParams` 仍逐项读取本次连接的机载参数值。原始文件、TOC
缓存、精确官方源码 archive 和 SHA-256 均已留档。它们与 trial_009 分离，
没有复制、覆盖或修改历史 trial。

`props_off_param_audit.json` 与三份原始读回是批准的静态库存映射锚，不是未来
某次连接的在场证明。通用 server 默认 `query_all_values_on_connect=false`、
`lock_runtime_updates_on_connect=false`；Stage 2B safety overlay 强制二者为 true。
锁定模式执行 `requestParamToc(forceNoCache=true, requestValues=true)`，因此不用
TOC cache 并读取本次 onboard value；`<selected>.params.*` 用 read-only descriptor
声明且 `ignore_override=true`，ROS launch/YAML 同名 override 不能污染 snapshot，
`all.params.*` broadcast-write namespace 也保持 undeclared。graph gate 同时调用
GetParameters 与 DescribeParameters，精确核对
两个 lock 参数、controller=1、revision0=1697829767、revision1=26433、
modified=0 和表中完整 CPU tuple。任一 live value 缺失、ROS parameter 类型不是
integer、与批准映射不一致，或 DescribeParameters 未证明全部 12 项 Stage 2B
startup/server parameter、selected URI 与 7 项 selected firmware/CPU value 的
descriptor 全部 `read_only=true` 都 fail-closed；不能用 TOC cache、只声明参数名
或静态 manifest 替代本次 server-start readback。

## 3. 精确固件基线

- full commit：`6532d3876741c3e14fb3fd2626d506d06bb1d147`
- tree：`df0077b5a49cca026179165dfb75c2b2a214d8cb`
- tag：`2025.09.1`
- commit date：`2025-10-09T16:23:33+02:00`
- source archive SHA-256：
  `2057263facb7b37fd6f875f23181c013b1a2c230795e97700f53a399fc303d2f`
- CRTP protocol：10（`src/modules/interface/crtp.h`）

此前本地源码 `16c5630707e9` 不是实装 revision，不能作为身份依据。两版在
FullState、commander priority、notify 和 watchdog 的核心行为一致，但只有
`6532…` 用于本次最终判定。

## 4. FullState 到 PID 的真实语义

ROS `FullState` 包含 position、quaternion、linear/angular velocity 和
acceleration。主机将其编码为 CRTP port 7/channel 0/type 6；p/v/a/omega
乘 1000 后存入 int16，quaternion 压缩。固件解码后将 x/y/z 设为
`modeAbs`。

在实装 PID controller 中：

- x/y/z position 进入位置 PID；
- quaternion 主要贡献 yaw；
- position PID 会覆盖 velocity target，因此消息中的 velocity 不作为最终
  PID 位置环前馈；
- acceleration 和 body angular velocity 也不进入当前 PID 的最终控制路径。

因此 B001 的 `+0.05 m/s` 必须通过积分得到连续 `position.x` 参考。下降也必须
连续降低 `position.z`。消息里的 v/a 仍保持解析一致，用于记录和未来 controller
对比，但不能把它们当成本机 PID 已消费的前馈量。

## 5. priority、notify 与 watchdog

固件 commander priority 为 high-level=1、CRTP low-level=2。每个被接受的
FullState 都会停止并忘记原 high-level planner。`notifySetpointsStop` 只降低
当前 priority；实装源码忽略 `remainValidMillisecs`，它不会创建 landing
trajectory。planner 已停止时，notify 后 high-level 可产生 null setpoint。

主机发送队列按 `(CRTP port, sequence)` 排序。land 是 port 8，notify/FullState
是 port 7，因此 port 7 能越过或饿住 port 8。ROS service 返回也只说明主机
callback 完成，不能证明 land 已被机载处理。由此，Stage 2B 不再使用任何空中
high-level land/notify handoff。

机载 commander watchdog 在约 500 ms 后进入 warning，在约 2 s 后锁定/停桨；
它不是受控下降。主机 publisher 崩溃、完全失去 radio 时仍不存在软件保证的
平稳落地，必须通过系留、场地清空和人工 emergency 覆盖该残余风险。

## 6. Status 契约

ROS `Status.msg` 公开到 `0x007f`；精确 `6532…` 固件的 `supervisor.info`
实际已知 mask 是 `0x07ff`，额外位为：

| bit | mask | 含义 |
|---:|---:|---|
| 7 | `0x0080` | crashed |
| 8 | `0x0100` | high-level active |
| 9 | `0x0200` | trajectory finished |
| 10 | `0x0400` | high-level disabled |

因此 trial_007/008/009 中的 513、522、538、794 在本固件契约下不再是未知值；
只有 `raw & ~0x07ff` 才标 UNKNOWN。分析器仍保留 raw 值，不做枚举相等比较。
配置校验器和分析器都把该解释严格绑定到 release `2025.09.1`、revision
`6532d3876741`、documented mask `0x007f` 和 known mask `0x07ff`；仅有正确格式
但身份不同的 revision 不再被接受。

全零无线/电池占位 Status 必须标 invalid，不能用其 `supervisor_info=0` 证明
disarm。最终 ground verify 至少要求两个请求之后、timestamp 递增、sample id
不同、非占位的 Status，且 `IS_ARMED` 位均清零。任何 `raw & ~0x07ff != 0`
的有效样本同样 fail-closed，不能计入 armed-clear 证据。

## 7. Motor evidence 契约与证据边界

三份 Stage 2B-only 单机 YAML 都定义 selected aircraft 的
`/<selected>/motor_outputs` custom log topic：10 Hz、消息类型
`crazyflie_interfaces/msg/LogDataGeneric`，value 顺序固定为：

```text
motor.m1, motor.m2, motor.m3, motor.m4,
motor.m1req, motor.m2req, motor.m3req, motor.m4req
```

前四项是 `uint16` actual driver ratio，后四项是 `int32` uncapped requested value，
合计 8 个变量、24 B，低于本地单 block 的 26 B/9-variable 上限。generic ROS
message 将这些值转换成 8 个 float，但变量顺序和数量是严格合同；缺值、额外值、
NaN/Inf、时间倒退或 topic/type 不符均 fail-closed。

精确 `6532…` 固件在 disarmed stabilizer 分支调用 `motorsStop()`；它把 driver
`motor_ratios`，即 actual `motor.m1..m4`，写为 0，但不会同步刷新
`motorThrustBatCompUncapped`，即 `motor.m1req..m4req`。因此 zero gate **只**接受
stop request guard 之后连续 5 个 fresh 10 Hz 样本中 actual 四值全部严格等于 0；
requested 四值仅作诊断，允许 stale/nonzero，不能把它们也要求为零。

actual ratio=0 仅证明固件给 motor driver 的 command 为零；它不是物理 RPM、
电流、转矩或推力传感器。nominal props-off 必须另外由操作者目视并听感确认电机
实际停止。机器日志和人工观察是两个独立证据，前者不能替代后者。

rosbag 对 motor topic 只请求 selected robot 的这一项，不请求两架断电 peer 的
motor topic。单机完成判定从原来的 9 项更新为 10 项：3 个全局 evidence topic，
加 selected robot 的 pose、Status、motor outputs、connection statistics、queue
depth、outstanding count 和 `cmd_full_state`；selected motor topic 缺失、类型不是
`crazyflie_interfaces/msg/LogDataGeneric` 或 count=0 均判失败。

execute 在 arm 前还要求 events/commands 两个 ROS publisher 均已匹配 live rosbag
subscriber，并分别发布 event 与 frozen-command evidence；每个 stream tick 继续
复核 bag PID、subscriber 与完整 endpoint ownership。最终 manifest 必须在 recorder
干净停止后同时为 `state=finished`、`complete=true`，并让全部 10 个 required topic
（含 events、commands、selected command/motor）都 count>0；不能用 live summary、
“已配置”或 bag 进程曾存在替代。

`--preflight-only` 通过同一 subscription gate 后也会各发布一条纯证据的 no-control
event 与 frozen-command marker，所以其 events/commands 不再天然为 0；它仍不创建
FullState publisher 或 Arm/Notify client，不发送 Crazyflie control packet，selected
command topic 仍会缺失或为 0，最终 `state=incomplete` 是预期边界。该 preflight bag
只证明只读门禁和 evidence plumbing，不能当成 execute 的 10-topic 完成证据。

## 8. 新的地面退出链路

纯状态机顺序为：

1. `LOW_LEVEL_DESCENT`：保持最后安全 x/y/yaw，按 C2 quintic 单调降低 z；
2. `TOUCHDOWN_VERIFY`：实际 `ground_z` 来自本场起飞前 distinct mocap 中值，
   与小幅 below-ground z reference 分开；按高度、垂直/水平速度、XY 误差、
   distinct 帧数和 dwell 联合确认；
3. `STOP_DISARM`：触地 latch 后 FullState 永久停流，server 全局禁止广播控制，
   单机 gate 原子关闭，取消尚未发送的 port 3/7/8/13 旧控制包；若旧包已在 safelink
   retry/in-flight，则按 two-stop 规则用 normal-stop 安全替换/跟随；最后必须等待
   **fresh normal-stop ticket** 自身的 radio ACK，再请求 disarm；
4. `GROUND_VERIFY`：同时要求 `firmware_response_received=true`、legacy firmware
   armSystem response 报 success，以及两个请求后的有效 Status 清 `IS_ARMED`；
5. `PRIORITY_CLEANUP`：仅在地面调用单机 notify，并分别要求 request accepted
   与该 exact notify packet 的 link ACK；
6. `FINISHED`。

上述是 B001 低层下降的全局 phase 名称。纯 landing controller 中
`LOW_LEVEL_DESCENT` 对应 `DESCENDING`，`TOUCHDOWN_VERIFY` 对应
`TOUCHDOWN_CONFIRM`；其余四个正常 phase 同名。dry-run summary 输出纯 landing
名称，不表示缺少全局 phase。

另有 ROS-independent `props_off_harness.py`，把拆桨验证严格建模为：

```text
PRECHECK → ARM_REQUEST → ARM_VERIFY → FINITE_FULLSTATE
→ STOP_DISARM → GROUND_VERIFY → PRIORITY_CLEANUP
→ POST_NOTIFY_VERIFY → FINISHED
```

它在 `GROUND_VERIFY` 除 atomic response 和两个 fresh armed-clear Status 外，还
要求上述 actual-motor 连续五零报告以及三次 queue/outstanding 双零。single-aircraft
notify 必须 `accepted && link_acked`；随后 `POST_NOTIFY_VERIFY` 再要求 exact ACK
之后的 fresh Status armed-clear、actual motor zero 与 queue/outstanding zero，才能
进入 `FINISHED`。arm request 之后的任何 fault 都永久关流并最多请求一次 atomic
stop/disarm；无法形成完整停机证据时进入 `STOP_UNCONFIRMED`，不得恢复 FullState。

精确固件的 protocol v10 使用 legacy platform port 13/channel 0。源码虽写入
success 和 isArmed，但 `p->size=2`，线上可靠响应只有 command+success，没有
事务 ID 或最终 state。因此 service 的 `accepted` 不能单独证明已 disarm，
Status 二次确认不可省略。

状态机将触地设为不可逆 latch：触地前 stale 进入 airborne hold 并要求人工处置；
触地后无论 mocap/Status/service 是否超时，都绝不恢复 FullState，只能进入
`GROUND_STOP_UNCONFIRMED`。notify 失败也不能伪报 `FINISHED`。

## 9. 主机侧实现与边界

当前源码已实现：

- 所有单机 low-level callbacks 共享 mutex gate；单机
  start-trajectory/takeoff/land/go-to 也共享 stop-until-restart gate，避免 stop 后
  重新提交 port-8 控制；
- 通用 `server.yaml` 保持 Stage 2A 兼容默认（broadcast control 开启、额外
  diagnostics 关闭、stop/notify/confirmed-arm latch 关闭）；Stage 2B 必须通过
  launch 的 `server_safety_yaml_file` 显式加载专用 overlay，禁用广播 control，
  broadcast emergency 保留；
- 通用 server 的 query/lock 两项均保持 false；Stage 2B overlay 强制二者为 true，
  通过 force-no-cache CRTP TOC/value readback 生成 read-only、ignore-override 的
  selected snapshot，并保持 `all.params.*` undeclared；只读 graph gate 核对两个
  flag、本次 controller、firmware revision/modified 和完整 CPU UID；
- Stage 2B 专用 overlay 要求本次 server run 内的单机 arm response 成功后才放行
  单机 low-level 以及 start-trajectory/takeoff/land/go-to；失败、stop 或 link latch
  都清除此证据；
- 通用 Stage 2A 默认 `require_confirmed_arm_before_control=false` 时保留旧的
  fire-and-forget 主机控制门：firmware response timeout/reject 仍在 response 中
  明确报 `accepted=false`，但不会因新增确认字段永久关闭 legacy control gate；
  Stage 2B overlay 为 true 时则只有 accepted 才开门，继续 fail-closed；
- props-off 使用三份 Stage 2B-only 单机 crazyflies YAML；每份只列一架、固定
  URI/vendor mocap/estimator=2/PID=1。只读 graph gate 除 selected FullState topic
  外，还要求 live `robots.*.uri` 恰好只有 selected 被声明且 URI 精确匹配；通用
  三机 YAML 不能通过此门禁；
- queued port 3/7/8/13 控制包可取消；retry-at-rest 的旧包被同一 safelink uplink bit
  的 normal-stop replacement 取代，旧 ticket 以 failed 完成；
- 已进入同步 radio call 的 in-flight 旧包不可撤回：若它 ACK，待用 replacement
  被丢弃；若它 no-ACK，旧包以 failed 完成、replacement 成为同 bit retry。两条
  分支之后都还会发送一个独立 fresh normal-stop，只有 fresh ticket 自身 ACK 才
  能令 `stop_link_acked=true`；
- `Connection` 为需要确认的包预先登记 completion ticket，radio worker 只有在
  对该 packet 收到 ACK 后才完成 ticket；queue depth 不再冒充 ACK；
- 新增 outstanding gauge，覆盖 queued + in-flight + retry；queue depth 和
  outstanding 都只是诊断，stop 的安全条件仍是 exact ticket ACK；
- ACK 比率修为 `ack_count / sent_count`；
- radio/USB worker 的 shutdown flag 使用 atomic；radio connection removal 等待
  worker 的新快照或 error，而不是等待一个预先置 false 后立即满足的反向谓词；
- link exception 在已审计的低层 callback、stop/arm/notify/emergency 退出路径、
  单机 high-level callback、connection 诊断 timer 和 mocap/broadcast send 路径中
  被捕获并 latch；本结论不扩张到本阶段未使用的 parameter service；
- stop/disarm 后默认 latch 到 server restart，禁止 stale DDS command 在 re-arm
  后补发；
- Python backend 明确把所有安全确认置 false，不能冒充已审计 C++ backend。
- 单机 C++ notify 使用独立 packet ticket；`accepted` 与 `link_acked` 分开返回，
  landing 必须同时要求二者。broadcast notify 永远没有逐机 exact ACK；Python、
  simulation backend 也明确 fail-closed。
- Arm/Notify response 到纯 landing evidence 均有 fail-closed adapter，旧空 response
  会映射为确认全 false；legacy teleop 不消费这些字段且保留旧 high-level 交接，
  因而 Stage 2B launch 必须使用 `teleop:=False`。
- live 入口固定为
  `crazyflie_transport/hover_tests/stage2b_props_off_validation.py`；
  `--preflight-only` 不创建 FullState publisher 或 Arm/Notify client，只在 PASS 后
  写 no-control event/command evidence markers；`--execute` 只创建 selected entity，
  并在第一次 operator prompt 后重新采 fresh window、重核 graph/URI/immutable
  firmware snapshot，再允许创建 flight interface；
- endpoint ownership gate 要求 graph 中恰好一个 `/crazyflie_server` 和一个 selected
  adapter；selected Arm/Notify service 与 individual pose、Status、motor、connection、
  queue、outstanding telemetry 必须各自由该 server 唯一提供，全局 `/poses` 只有一个
  mocap publisher，events/commands 只由 adapter 发布；selected `cmd_full_state`
  subscriber 在只读 preflight 必须恰好为 server 和本 adapter recorder；execute
  创建唯一 publisher 后才必须再精确包含 `/rosbag2_recorder`，且不得有额外订阅者；该门禁
  在 initial/post-prompt preflight、Arm 紧前、每个 execute tick、物理检查等待、
  fresh ground window 与最终 `FINISHED` 边界持续复核；
- `--execute` 需要两个不可由 flag 绕过的 exact phrase：
  `PROPS REMOVED; AIRFRAME SECURED; ONLY SELECTED AIRCRAFT POWERED; POWER CUT READY`
  与 `MOTORS VISUALLY AND AUDIBLY STOPPED`。第二项只在自动 armed-clear、actual
  motor 五零和 queue 三零成立后询问，并在人工确认后再次采 ground window；
- live run 与 rosbag 共用 trial root 但各自独占锁。Stage 2B recorder 禁止写通用
  三机 `crazyflies.yaml`；bag 写 selected-only YAML 和主 config snapshot，所有
  snapshot 都是 create-once/same-content-only，既有不同内容绝不覆盖；preflight 与
  execute 必须使用 fresh trial、fresh bag、fresh server。

props-off runtime 已实现，但真实 B001 flight executor 仍不存在。YAML 中
`ground_z_sample_count`/`ground_z_max_std_m` 以及
`notify_setpoints_stop_valid_ms` 当前只是待实现门禁规格：前两项尚未接入起飞前
distinct-median/std 采集器，后一项尚未接入 B001 landing request sender；props-off
single-aircraft notify sender 已开放且仍按 `accepted && link_acked` fail-closed。配置用
`runtime_executor_implemented=false` 和显式 `unimplemented_runtime_gates` 标记，
不得把 dry-run 的固定 `dry_run_nominal_ground_z_m` 当作实场标定结果。

仍需硬件验证的边界：

- total radio loss 时 stop ticket 和 disarm 都可能无法送达；物理拔 radio 会使
  当前 server latch runtime error，同一进程不能热恢复，因此只能在未来独立的
  破坏性 run 中验证，并以 `STOP_UNCONFIRMED`、人工断电和 server restart 收尾；
- protocol v10 response 无事务 ID，迟到 response 只能由 post-request Status
  最终约束；
- shared per-CF service callback group 会在同步等待期间暂停其它 CF 的服务和
  packet processing；props-off 必须一次仅一架；
- 工作树的接口发生 ABI/ROS type 变更，使用前必须 clean rebuild、重新 source、
  重启 server；当前 `/home/nav/crazyswarm2/install` 不能视为已部署新版。

## 10. 当前测试证据

- landing/profile/state-machine 定向测试覆盖：ground/reference 分离、悬停误判、
  replay 帧、触地前 stale、触地后 stale/timeout 不恢复流、service reject、
  Status placeholder、notify ack、大 monotonic clock offset；
- host contract 测试覆盖：Arm response 字段、gate/cancel/ACK/response 顺序、所有
  单机 callback gate/exception latch、广播 barrier、two-stop retry supersede、
  generic/Stage2B 参数拆分、launch overlay、confirmed-arm、single notify exact ACK
  以及 broadcast/Python/simulation fail-closed；
- native CTest 覆盖 retry-at-rest、in-flight ACK、in-flight no-ACK、idempotent
  completion、fail-all，以及 notify CRTP 布局/exact 方法签名；
- props-off adapter 离线测试覆盖 live preflight contracts、manifest/config binding、
  exact operator confirmation、post-prompt revalidation、bounded nominal sequence、
  publisher/bag/subscriber TOCTOU loss 以及 post-arm single-disarm containment；
- 完整 hover_tests 已通过；收尾测试数字由最终 validation 命令重新生成，不在此
  固定旧数字；
- 最终隔离 colcon build 已通过 `crazyflie_interfaces`、`crazyflie_py`、
  `crazyflie_server_py`、`crazyflie`，且父工程能构建并发现上述 nested CTest；
- 未启动 ROS graph、未连接 radio、未 arm、未发布 setpoint。

纯离线 props-off nominal simulation 可独立执行：

```bash
python3 /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/identification/props_off_harness.py \
  --dry-run \
  --robot nokov1 \
  --experiment-id stage2b_props_off \
  --trial-id dryrun_nokov1_001 \
  --output-dir /home/nav/crazyswarm2/src/crazyswarm2/crazyflie_transport/hover_tests/experiment_data/cmd_full_state_identification/stage2b_preflight/props_off_dryrun_nokov1_001
```

它只生成不覆盖的 CSV/JSON/SHA256 合成证据，不初始化 ROS、不连接 radio、不调用
service、不发布 FullState；pure core 自己的 `--execute` 会在任何 I/O 前拒绝。
live adapter 已在独立入口实现，必须严格按运行手册第 7 节先 fresh
`--preflight-only`，结束后再用另一组 fresh server/bag/trial 执行 `--execute`；本审计
不重复容易失配的三终端命令。

## 11. B001 放行门禁

顺序不能跳级：

1. clean rebuild/re-source 后，首轮只对 nokov1：fresh server/bag/trial 先通过只读
   `--preflight-only`，全部结束后再用另一组 fresh server/bag/trial 执行 nominal；
   nokov2/nokov3 断电；
2. 每架分别完成一次 nominal 拆桨固定测试，记录 exact stop ticket ACK、firmware
   response、queue/outstanding=0、两个 fresh Status armed-clear、stop guard 后连续
   5 个 actual `motor.m1..m4` 严格全零，以及操作者目视/听感确认物理停机；
3. native deterministic CTest 覆盖 retry-at-rest、in-flight old ACK 与 in-flight
   old no-ACK，确认 replacement 不冒充 fresh stop ACK；首轮 nominal 硬件 run 不
   制造 queue flood、不拔 radio、不注入迟到 response，也不把当前缺少可靠 host
   rejection 证据的 post-stop 再发布命令列为必测项；
4. 每架分别通过，且 CPU UID 与 URI 清单匹配；
5. 仅 nokov1 做低高度系留下降，标定本场 `ground_z`、below-ground delta、
   接触阈值以及短时 mocap/Status dropout；
6. dry-run、ROS graph、rosbag ready/finished manifest 和离线分析入口均通过；graph
   先精确核对 10 项 live type，execute bag 的全部 10 个 required topic 必须
   count>0，且 recorder 停止后的 finished manifest/metadata 再核 selected motor
   type；
7. 操作者再次单独确认 B001。

未来若要验证 radio loss，必须另建独立、明确的破坏性 trial；拔出后不期待 server
热恢复或继续取得 motor/disarm 证据，只能进入 `STOP_UNCONFIRMED`、人工切断电池并
重启 server。该试验不与 nominal props-off 合并，也不是首轮 nominal 的步骤。

在第 1–6 项形成留档前，B001 的 `cmd_full_state_identification.py --execute` 必须继续
在 Crazyswarm 初始化、arm、takeoff 和任何 publish 之前退出；props-off live
`--execute` 即使 `FINISHED` 也固定 `b001_released=false`。不得复用或覆盖 trial_009，也不得使用原
`three_drone_payload_transport_calibration_nokov.py` 采 B001。
