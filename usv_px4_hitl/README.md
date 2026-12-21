# PX4 HITL 仿真接口

本包承载 PX4 HITL 的传感器编码、原始 MAVLink 传输、执行器输入和 Gazebo 推力保护：

- `hitl_gps_adapter` 直接读取 Gazebo 原生 GNSS、IMU、磁场和气压，直接生成原始 MAVLink `HIL_GPS` 和 `HIL_SENSOR`，不再经过 MAVROS `hil` 插件。
- `hitl_mavlink_bridge` 把 ROS 原始 MAVLink 话题和本机 UDP 的 mavlink-routerd 互转，只放行约定的传感器帧和飞控心跳/执行器回传。
- mavlink-routerd 支持可选的本机只读遥测观察端（`DenyAllIn=true` + 白名单输出），默认不启用；飞控仍只收 `HIL_SENSOR/HIL_GPS`，bridge/guard 仍只收 `HEARTBEAT/HIL_ACTUATOR_CONTROLS`。
- `hitl_actuator_adapter` 校验消息 93 并发布左右模拟推力命令。
- `HitlThrusterTilt` 插件是 HITL 船模使用的施力入口，替代普通 `ThrusterTilt`，两者不会同时加载。

HITL 消息和服务均在本包定义。ROS 内仍使用 `mavros_msgs/Mavlink` 作为原始帧容器，但 HITL 运行时不启动 MAVROS，也不经过 MAVROS 内部 router。

mavlink-router 源码已放入 `src/usv_comm/mavlink-router/`（同一 `feat/px4_hitl` 分支）。使用 `bash src/usv_comm/mavlink-router/build_workspace.sh` 构建到工作区 `install/mavlink-router/bin/mavlink-routerd`；HITL launch 会优先使用工作区构建的版本。

HITL 插件继承自原推进器控制逻辑的一份副本，因为原 `usv_vessel_devices` 插件没有可插入推力保护的公开接口。普通船模的插件、模型配置和 `usv_vessel_devices` 源码保持原样；起翘状态和服务类型仍复用 `usv_vessel_devices`。

`docs/` 中注明日期的记录描述方案 2 迁移前的历史试验，其中的旧包名、MAVROS 链路和二进制标识只用于查证据。当前离线启动与测试见 `usv_bringup/docs/PX4_HITL_OFFLINE.md`。
