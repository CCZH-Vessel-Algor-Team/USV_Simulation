# 完整 CCS 船模 / 原生 HIL I/O 离线集成

2026-12-15。本轮未连接、读取或修改真实 V5；没有串口、参数、重启或解锁操作。
所有授权只针对测试创建的私有 Gazebo 世界，假 FCU 是 UDP 脚本，不是 PX4。

## 本轮增量

- bringup 新增 `config/system/system_hitl_x86.yaml` 和
  `config/simulation/ccs_config_hitl.yaml`，不覆盖实船/SITL profile。
- 使用完整 CCS 船体、舷外机、浮力、水动力、风和原世界，不是固定台架或
  简化推进器 fixture。四类传感器使用实际船体安装和原生系统。
- 默认只接本机 UDP `14660/14661`；MAVROS、传感器及执行器适配器在私有域 62，
  guard 同域；公共仿真不切域。父域等于 HIL 域时拒绝启动 I/O。
- guard 显式开启，旧推力/舵角 bridge 关闭。生成器也对 guarded 船体抑制这些
  bridge，避免复制配置时保留 `thrusters.enabled=true`。
- 无业务定位、感知或导航。原生 ROS 真值保留在 `source/gazebo`，
  主 `/usv_1/odom` 和导航 TF 没有仿真发布者。话题列表可能包含消费者订阅，
  不能仅凭名字存在就认定有真值泄漏。
- 增加最早时钟失败原因、采样间隔、接收间隔和时钟漂移日志，以及慢 IMU
  mutex/ROS 发布诊断。漂移字段来自最近一次完成的时钟比较；若更早在乱序/
  gap 检查拒绝，不能将其当成本次间隔的漂移。保护阈值、锁存和恢复规则未放宽。

## 验证链路

`test/test_hitl_vessel_simulation.py` 为显式 opt-in：

1. 从 feature bringup 的 HITL profile 生成真实模型，保留原船体和世界插件；
2. Gazebo 原生传感器 → 实际传感器适配器 → 实际 MAVROS → UDP 假 FCU；
3. 新消息 93 → 实际执行器适配器 → 已授权 guard → 原船推进器/水动力；
4. 以原生 odometry/GNSS/IMU 及线协议观测判断，不用输出命令回显冒充船体运动；
5. 单独运行实际 `system.launch.py` 编排，无心跳、不授权，检查原生 I/O、
   公私域、真值发布者和模型 manifest。

测试仅覆盖开发场景；没有 held-out 预算或可靠性结论。
隔离域/随机 Gazebo 分区/临时 UDP 端口不同于部署默认，其余物理参数和保护期限一致。

### 最近一次完整运行（attempt 05）

两个集成用例通过，约 31.3 s。实际系统入口的无授权观察窗口为 3.0 s：
收到 61 帧 HIL_GPS、304 帧 HIL_SENSOR，guard 从未授权、armed/HIL 均为 false。
未发现公共导航 odom/TF 发布者或公共域中的 HIL 原始/命令端点。
线协议只允许 HIL_GPS/HIL_SENSOR，没有 HIL_STATE_QUATERNION 或业务命令。

| 量测 | 结果 |
|---|---|
| 原生 IMU / GNSS / 磁场 / 气压采样率（仿真采样戳） | 100 / 20 / 50 / 20 Hz |
| 无推力窗口 FRD Z 比力均值 | −9.651 m/s²；船体仍有水面起伏，并非绝对静止 |
| 同向正推后 body X 速度 | +1.358 m/s |
| 该窗口原生 GNSS east / 线协议 east | +1.374 / +1.444 m/s |
| 反推后 body X 速度 | −1.179 m/s |
| 左转 odom yaw rate / 原生 IMU Z / 线协议 FRD Z | +0.4476 / +0.4452 / −0.4456 rad/s |
| 右转 odom yaw rate | −0.4503 rad/s |

名义指令为 ±0.15，限幅前约 ±352.5 N/侧，实际水中推力还乘浸水比例。
这不是受限真实飞控试验，也不是实船力标定或速度上界。
速度均值窗口不同，不将上述 GNSS/线协议均值之差当作配准误差统计。
逐步 JSONL 保留原生与线协议样本、时间戳和实际推力诊断。

失效检查通过：

- 消息 93 停止而心跳及原生传感器继续：撤推力、适配器硬故障锁存；
  返回合法报文不自动恢复。
- pause/resume：撤权，传感器输入 gap 锁存；重启适配器后仍须新授权。
- 世界 reset：时间回退锁存；原生传感器/物理反馈恢复后仍不自动授权。
- armed-zero 合法；取消推力不等于船体速度瞬间为零。

### 不能隐去的早期失败

| attempt | 结果及变化 |
|---|---|
| 01 | 原生源和采样率正常；传感器时间检查意外锁存，guard 拒绝首次授权 |
| 02 | 仅增加原生接收时间记录后，完整动态/故障链通过 |
| 03 | 正推期间传感器检查意外锁存并撤权；新系统入口测试另有测试自身的 rclpy context 错误 |
| 04 | 补精确时钟诊断、修正 context 后，动态链通过；系统入口已就绪，但测试把仅有订阅者的公共 odom 话题误判为发布泄漏 |
| 05 | 增加慢回调/发布诊断；改为检查公共 odom 发布者，两个用例通过 |

01/03 的**间歇性传感器锁存原因尚未定位，不能称为已修复**。
03 的独立原生观察流约为 0.997 倍实时、累计接收/采样偏差不超过约 44 ms，
因此也不能凭最后一个泛化错误就断言“整个世界太慢”。
05 没有复现非预期锁存或慢回调告警；日志准确辨认了主动 pause 的 gap 和 reset
的采样时间回退，但这不能替代对早期故障的解释。
下一轮应先用新增诊断定位此问题，不以重试、自动重启或提高 100 ms 漂移预算掩盖。

## 回归边界

- 三个 feature 包在隔离前缀构建通过。
- 新 profile/launch 针对性检查 19 项通过；完整生成模型仍覆盖 legacy 和 guard
  bridge、原生传感器及安装契约。
- 扩大静态回归：308 passed、1 skipped、5 failed。五项均在未修改 HEAD 基线
  复现：实船 MAVROS/rosbridge 默认值、毫米波话题、相机安装值与旧断言不一致，
  以及旧 ARM profile 引用缺失的 `monitor/sensors_arm.yaml`。没有为测试开启
  实船功能或改动这些旧 profile。
- 另一次 source-only launch 图回归有 11 项 fixture 错误：fixture 递归扫描
  `/home/cc-liu`，读到其他仓库 OpticalFlow 的非 XML `package.xml`。
  未修改该 fixture 或第三方文件；这些项不算通过。
- 最终 CTest 19/19 目标通过；XML 共 80 项、0 failures/errors、4 skipped。
  跳过的是两个新完整船模用例及两个原 opt-in 物理用例；新的两个用例已在
  attempt 05 单独显式运行，不把默认跳过当作执行通过。

证据目录：
`/home/cc-liu/usv_ws_test/output/hitl_full_vessel_offline_20261215T033915Z/`。
保留所有早期失败、生成 URDF/SDF、时序记录、MAVROS/Gazebo 日志、测试 XML、
关键源码快照和 SHA-256；SIGINT 收尾产生的 exit −2 与运行中故障分开看。

## 尚未覆盖

真实 V5 的 EKF/GPS readiness、输出功能/左右/反推映射、真实执行器隔离，
以及 ARM profile、实际感知、系统时间 gateway、正式定位/TF、导航和长期实时性
均未验收。默认四类 HIL 传感器之外的相机/雷达没有被真值检测器替代。
任何新的真实 V5 注入、改参、重启、解锁或动作须另外取得对应授权。
