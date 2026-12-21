# HIL 传感器回调阻塞修复

2026-12-15。本轮仅使用隔离 Gazebo、ROS、本机 UDP 假飞控及合成输入，
未连接、读取、改参、重启或注入真实 V5，没有真实解锁/运动。
保留全部失败；不是 held-out 可靠性、真实输出链或导航 readiness 验收。

## 根因证据

上一轮独立观察器发现：相同磁场/GNSS 样本在 C++ 适配器中约晚 99 ms 处理。
本轮在**未修改程序**上，仅给传感器进程增加 strace 睡眠调用栈，运行一次原完整船模用例：

```text
1797322075.728529 clock_nanosleep(... tv_nsec=100000000 ...) <0.100103>
libgz-transport13.so.13.6.0: NodeShared::OnNewSrvConnection(...)
1797322075.834678 IMU clock rejected: simulation/receipt clock drift
```

休眠结束约 6 ms 后出现 IMU 拒绝；接收间隔 110.390 ms、累计漂移 −101.130 ms，
独立观察器同一末尾样本比适配器早约 95.894 ms 收到。
另有两次同一调用栈的 100 ms 休眠。被检查的 13.6.0 源码确认：

- `OnNewSrvConnection()` 无条件连接新服务地址并休眠 100 ms，
  即使没有等待该服务的请求；
- 这段逻辑持有 `NodeShared::mutex`，`RecvMsgUpdate()` 也需要同一锁，
  因而无关服务发现能阻塞话题回调。

源码版本：
<https://github.com/gazebosim/gz-transport/blob/gz-transport13_13.6.0/src/NodeShared.cc>
（`OnNewSrvConnection` 约 1228—1255 行、`RecvMsgUpdate` 约 434—515 行）。
strace 也记录到启动时 Fast DDS 共享内存线程的另一段等待，未将所有等待统称为此根因。

## 实现

- 新增 `HitlTopicOnlyDiscovery.hh`，由 `HitlGpsAdapter.cc` 在第一个 Gazebo Node
  创建前使用；不修改系统 Gazebo 库或 PX4 固件。
- 仅该独立进程的 `GZ_DISCOVERY_SRV_PORT` 使用 OS 分配的非零端口，
  持有兼容 Gazebo `SO_REUSEADDR` 的本地 UDP 预留 socket，
  避免“探测端口、关闭后再绑定”的空窗。
- 保持 `GZ_DISCOVERY_MSG_PORT`、`GZ_PARTITION`、ROS 域和传感器话题不变。
  世界、GUI、CLI 和业务进程仍使用原服务发现平面；world control 不经过传感器进程。
- 不修改传感器采样时刻/映射、输入 gap 500 ms、累计漂移 100 ms、guard 期限或授权规则；
  没有过滤旧样本、重置累计漂移、自动重启或自动授权。
- 非法发现端口配置或资源分配失败即退出，不静默回退到未隔离状态。

**使用边界：**此 executable 是只订阅原生话题的专用进程，不提供/调用 Gazebo 服务。
若以后嵌入另一个已创建 Gazebo Node 的进程，或加入 Gazebo service client，
必须重新设计初始化/服务平面，不能认为构造 `HitlGpsAdapter` 类就自动获得该隔离。
这是避免无关服务竞争的隔离，不是网络认证；真正的输入延迟仍应触发原保护。

## 针对性反例回归

`test_hitl_sensor_discovery.py` 使用真实 adapter executable 和三个独立的迟到服务
advertiser。原生传感器按系统时间连续发布；没有 FCU、串口或任何授权客户端。
同一输入、断言和默认 500/100 ms 期限分别测试旧程序和修复版：

| 情况 | 结果 |
|---|---|
| 封存的旧 executable | 迟到服务后 IMU 接收间隔 200.600 ms、漂移 −195.410 ms，健康丢失，测试按预期检出故障 |
| 修复版 executable | 三个服务出现后流和健康持续；该窗口 ROS HIL_SENSOR 最大接收间隔约 12.636 ms |
| 修复版，随后停止磁场输入 | 健康撤销、HIL_SENSOR 锁存关闭；磁场恢复后不自启，GPS 仍继续 |

新增三个 C++ 单测检查端口预留、Gazebo bind 兼容性、环境保持/恢复及非法配置拒绝。
测试服务 helper 只为测试构建，不安装到部署目录。

可以通过 CTest 执行，不需要手写 helper 路径：

```bash
ctest -R '^test_hitl_(topic_only_discovery|sensor_discovery)$' --output-on-failure
```

手动运行 pytest 时，需将 `USV_HITL_DISCOVERY_SOURCE` 设为构建目录中的
`hitl_service_discovery_source`。只有反例比较才设置
`USV_HITL_SENSOR_EXE` 指向封存的旧程序；测试默认使用安装的修复版。
没有为旧程序另写较弱断言。

## 完整船模：未优化构建失败，优化构建开发通过

修复后按事先规定的两次预算执行**未修改**的两个完整船模用例：

| 运行 | 动态用例 | 无授权 system profile 用例 |
|---|---|---|
| 01 | 正推阶段触发原累计漂移保护，速度断言失败 | 通过 |
| 02 | 正推通过，反推阶段触发原累计漂移保护，速度断言失败 | 通过 |

这两次不是原来的约 100 ms 适配器积压：

- 01 的独立源端 sim/receipt 比约 0.974，累计落后约 174 ms；
  故障末尾 IMU 的 adapter−observer 时间约 −0.106 ms（该环最大绝对差约 2.52 ms）。
- 02 的独立源端比约 0.985；磁场/gnss 的该环最大 adapter−observer 差分别
  约 0.113 / 0.589 ms。
- 仍有 −104.650 / −100.285 ms 累计漂移拒绝，guard 撤权后船速不再满足动态断言。
  没有将正常的撤权说成推进器/反推映射已验证通过。

因此只隔离服务发现还不够，源端执行开销也必须满足实时预算。
没有提高 100 ms 预算、换采样时间或重复运行同一版本直到通过。

### 单独的优化构建对照

检查发现隔离构建的 `CMAKE_BUILD_TYPE` 为空，`ThrusterTilt` 等 C++ 目标没有 `-O`。
在运行前单独写下假设、唯一变化和**一次完整 suite**预算：
同一源码使用 `RelWithDebInfo`（`-O2 -g -DNDEBUG`，不含 `-ffast-math`），
构建至另一临时前缀，保留未优化的前缀/日志，不更改任务断言、模型或期限。

这次原两个完整船模用例 **2 passed，28.91 s**，执行了全部正反推/转向和
断流、暂停、重置、不自动重新授权分支：

| 量测 | 结果 |
|---|---:|
| 正推 body X 均速 | +1.358 m/s |
| 反推 body X 均速 | −1.193 m/s |
| 左/右转 FLU yaw rate | +0.4476 / −0.4507 rad/s |
| 左转原生 IMU Z / 线协议 FRD Z | +0.4486 / −0.4490 rad/s |
| 第一次主动故障前的原生 IMU sim/receipt 比 | 0.99849 |
| 同窗口独立观察器累计漂移范围 | −21.63 至 0 ms |
| 同窗口原生 IMU 最大接收间隔 | 17.73 ms |

该窗口从第一个原生样本到主动停止消息 93，约 12 秒，不把故意 pause/reset 计入
正常漂移。优化构建改善了这次量测中的源端进度，并在原预算内通过开发用例；
不是证明所有机器/负载下都会稳定，也没有做统计显著性或长期可靠性声明。
没有抹去两次未优化构建失败，且不能把新对照扩写成“原构建已修好”。

当前验证过的优化 overlay：
`/tmp/opencode/hitl-opt-20261215T080421Z-install/`，只重建本 feature 的
`usv_vessel_devices`，其余 feature 包由原隔离 overlay 提供。运行时顺序：

```bash
source /home/cc-liu/usv_ws_test/install/setup.bash
source /tmp/opencode/px4-hitl-install/setup.bash
source /tmp/opencode/hitl-opt-20261215T080421Z-install/local_setup.bash
```

普通 `px4-hitl-install` 仍是保留的未优化构建，不要仅 source 它就认为使用了本次
通过完整动态用例的组合。新建 HITL overlay 时应显式用
`--cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo`（或另行验证的 Release），
不修改已有实船/SITL 构建目录。

## 其余回归

- bringup 参数/协议/launch/profile：78 项通过。
- 未优化构建的默认 CTest：20/21 目标通过，底层 85 项、1 failure、0 errors、
  4 skipped。失败在既有执行器 fixture：Gazebo 在 armed-zero 阶段意外退出（code 0），
  退出原因未证明；保留 fixture、日志和 XML，未通过重跑消除这条记录。
- 优化构建的默认 CTest：**21/21 目标通过**，底层 85 项、0 failures、0 errors、
  4 skipped；跳过的 4 项为两个完整船模 opt-in 和两个既有物理 opt-in。
  优化版中该执行器 fixture 通过，但未用重跑来抹去其未优化版中的意外退出记录。
- 一次手动合并 pytest 调用漏传 CTest 自动注入的 `USV_HITL_DISCOVERY_SOURCE`，
  在启动任何进程之前因环境变量缺失失败。保留了运行结果，并用 CTest 等价的显式
  helper 路径重新执行针对性检查：60 项通过（含 59 项参数回归和 1 项迟到服务回归）；
  该次调用错误不算产品失败。
- 完整船模 opt-in 在默认 CTest 跳过，不以该跳过代替上述显式失败。
- 一次增量编译进程被终止，随后同源码重新构建成功且无新增编译警告；
  未将未解释的终止改称为源码编译错误。

本轮重要证据：
`/home/cc-liu/usv_ws_test/output/hitl_callback_repair_20261215T080421Z/`。
包含已保存旧 binary、strace 调用栈、精确版本源码、反例/修复版结果、
两次完整船模失败、时间戳配准、构建记录及回归失败。
