# 动态船与风暴回归测试

此集合针对当前版本的操作和接口，后续修改动态船、风暴或 RViz 面板后运行。

| 文件 | 防止退化的行为 |
| --- | --- |
| `test_dynamic_ship_placement.py` | 单击默认航向、拖拽四向航向、仿真/虚拟分流、非法输入拒绝、虚拟船添加与删除/清空。 |
| `test_dynamic_ship_deletion.py` | Gazebo 删除确认、外部删除检测、查询失败不误删、失败后保留注册。 |
| `test_virtual_dynamic_ship.py` | 虚拟船不创建 Gazebo 发布器、往返运动、掉头期间零速度。 |
| `test_pose_feedback.py` | 当前纳秒时间戳的反馈有效期、速度计算、乱序忽略及重置。 |
| `test_storm_field_manager_node.py` | 漂移方向、默认配置隔离、天气/航迹/Marker 一致性、过期和删除/清空。 |
| `../../env_panel/test/test_target_list.cpp` | 中文与转义名称、选中状态保留、非法列表、控件销毁时取消排队更新。 |
| `../../env_panel/test/test_panel_interaction.cpp` | 两个互斥类型按钮、切换状态、底部备注、单一动态船添加工具。 |

在工作区根目录构建并运行（Bash）：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select env_panel --symlink-install --cmake-args -DBUILD_TESTING=ON
bash src/usv_simulation/usv_sim_full/test/run_dynamic_storm.sh
```

Python 测试隔离外部仿真调用；Qt 测试使用 offscreen 模式。此集合不启动 Gazebo，不能代替真实仿真中的鼠标交互与实体回归。

## 动态船静态场景放置检查

- `test_static_spawn_scene.py`：SDF 层级位姿、完整几何偏移、三角网格通道、桥下净空、闭合地形内部，以及实际 CCS 光伏／码头资源。
- `test_dynamic_fleet_manager.py`：所有实物后端共用地图、静态几何和目标船检查，自定义网格偏移触碰障碍时不创建实体或发布器。
- `test_static_spawn_scene_simulation.py`：可选集成测试，使用实际 CCS 静态场景和故意全空白的导航图，检查全部 13 个实物船型在光伏桩柱处被拒绝，船高碰上上部结构也被拒绝；开阔水域和真实通道允许生成，虚拟船行为不变。

集成测试必须先构建并加载工作区，再选择当前未使用的 ROS domain。例如确认 207 空闲后运行：

```bash
ROS_DOMAIN_ID=207 USV_STATIC_SPAWN_INTEGRATION=1 python3 -B -m pytest -q -s \
  src/usv_simulation/usv_sim_full/test/test_static_spawn_scene_simulation.py
```

测试只清理自己创建的进程，并使用独立 `GZ_PARTITION`，不调用主启动入口或全局清理脚本。
