# M10 船模：CAD 细化、传感器安装与语音设备控制

本版按提供的 **船长 10.32 m、船宽 2.86 m、型深 1.58 m、满载吃水 0.60 m** 重建。船长/宽用于船壳基准，护舷与舷外机等外伸附件另计；型深在船中从龙骨基准量至甲板。

总吨位 8、净吨位 2 作为船舶登记信息记录，**不当作 8000/2000 kg**。质量按最终船壳在 0.60 m 吃水下的排水体积估算，仍需实船重量和装载资料校准。[IMO 吨位说明](https://www.imo.org/en/about/conventions/page/international-convention-on-tonnage-measurement-of-ships.aspx)

![Blender 全船预览](M10_preview.png)

## 启动

```bash
cd /home/cc-liu/usv_ws_test
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch usv_bringup system.launch.py \
  system_config_file:=$PWD/src/usv_bringup/config/system/system_sim_m10.yaml
```

系统会启动 Gazebo、传感器、导航和控制，以及原来的 `usv_voice_control`。浏览器调试台地址为 **http://127.0.0.1:8766**。仿真默认 `serial_enabled: false`，可用原五字节命令帧/UI 操作。

接真实语音串口模块时，在 `system_sim_m10.yaml` 的 `voice_control.arguments` 中设 `serial_enabled: true`，并修改 `config/control/voice_control_m10.yaml` 的串口参数。已有语音模块协议不变；仿真验收没有连接物理语音模块或麦克风。

## 本版修正

1. 驾驶舱、舱底过渡和船头甲板使用闭合几何，共用同一条连接边。删除旧加工肋板残片，修正船壳顶缘收缩成中线的问题。
2. 摄像头、激光、毫米波和导航雷达均有可见支柱/底座，配置位置与安装面一致。导航雷达挂在 `mast_link` 上，随倒桅运动；定位 IMU/磁力计保留在船体上。
3. 救生圈移至 x=-1.90 m 的后部两舷，增加背板和固定卡扣；护舷球增加系绳。
4. 原始 3DM 中每台推进器的机罩、下部机身、螺旋桨单独导入、修补及限面，保留正确轮廓；发动机、螺旋桨从船体网格拆出，跟随转向、起翘和螺旋桨关节。
5. 还原原 CAD 桅杆的结构件、横臂、上段、灯壳和全景相机，增加可倒伏的安装关节；沿用 5 米船的设备命令和状态接口，保留 9 灯控制、左右独立/同时起翘。

M10 桅杆的质量/执行器与 M5 不同，使用独立的 1000 Nm 名义力矩限值和重力补偿。M5 默认仍为 100 Nm、关闭新增补偿。这里的力矩是仿真执行器设置，不是实船液压设备的测量值。

![推进器 CAD 细节](M10_engine_detail.png)

## 文件与修改入口

- `M10_lowpoly.blend`：Blender 5.3 编辑源文件，包含全船装配、预览传感器、材质和相机。
- `mesh/M10_body.dae`：固定船体、驾驶舱、前甲板、工作架和安装支架。
- `mesh/M10_mast.dae`：仅可倒伏的上半段桅杆；`M10_left/right_engine.dae`、`M10_left/right_propeller.dae`：独立推进部件；`M10_lens_*.dae`：受控灯罩。
- `M10_assembly.json`：尺寸、CAD 部件索引、关节坐标原点、传感器安装坐标及各网格。
- `M10_physics.json`：排水积分、稳性拟合、惯量估算和设备质量分配。
- `usv_bringup/config/simulation/ccs_config_m10.yaml`：质量、浮力、阻尼、传感器、灯光/桅杆/起翘参数。
- `usv_bringup/config/control/control_m10.yaml`：M10 速度与转向控制；`voice_control_m10.yaml`：语音模块/调试台设置。
- `usv_sim_full/description/urdf/m10_devices.xacro`：M10 专用可动设备几何，复用 `usv_vessel_devices` 协议。
- `usv_bringup/config/safety/safety_m10.yaml`：吃水和搁浅计算参数。

`model.sdf` 是包含全部分件的静态检查模型；实际动力学由 `m10_no_battery.urdf.xacro` 生成。`base_link` 位于设计水线、船中、纵中线；+X 船艏、+Y 左舷、+Z 向上。

## 资源与物理参数

| 项目 | 当前结果 |
|---|---:|
| 全部分件三角面，含必要反面 | 68,354 |
| 固定船体三角面 | 34,146 |
| 所有 DAE 合计 | 8,692,894 字节 |
| 原模型三角面 | 1,860,274 |
| 相对原模型减面 | 96.33% |
| 水下船壳体积 | 6.41110 m³ |
| 海水密度 | 1025 kg/m³ |
| 几何排水质量 | 6571.38 kg，约 6.57 t |
| 主刚体质量 | 6530.51558 kg，另有设备/关节代理质量 |
| 整船重心基准 | x≈-1.212 m，z=+0.50 m（估计） |
| 横向初稳性高度 GM | 约 0.564 m（估计） |

比上一版增加了一些面数，用于恢复推进器和桅杆细节。未进行隔离 FPS 或内存对比。惯量、重心高度和阻尼仍是工程估计，登记吨位不能替代实测排水量。

浮力圆缺只作为等效积分体，匹配排水量、水线面积和横/纵恢复刚度；它的采样深度不等于船壳吃水。吃水显示按 -0.60 m 龙骨基准统计。舷外机最低点约 -0.64 m，是当前 CAD 安装位置的估计；靠泊/浅水判断还需考虑附件与安全余量。

## 从加工文件重新生成

原文件：`/home/cc-liu/model/M10总体加工文件（含内饰）.3dm`。提取器需要 `rhino3dm` 和 `numpy`；Blender 脚本无需外部插件。

```bash
python3 src/usv_simulation/usv_sim_full/tools/m10_cad_extract.py \
  --source '/home/cc-liu/model/M10总体加工文件（含内饰）.3dm' \
  --native-info output/m10_refinement/before/M10-Base/M10_export_info.json \
  --output output/m10_refinement/cad

/home/cc-liu/APP/blender-5.3.0-linux-x64/blender --background --threads 8 \
  --python-exit-code 1 \
  --python src/usv_simulation/usv_sim_full/tools/m10_blender_refine.py -- \
  --base output/m10_refinement/before/M10-Base/M10_lowpoly.blend \
  --cad-cache output/m10_refinement/cad \
  --output src/usv_simulation/usv_sim_full/description/models/M10-Base
```

旧版保存在 `output/m10_refinement/before/`。重建几何后需重新核算质量/浮力并执行设备及航行验证，不要只替换 DAE。

本次实际验证、原命令帧记录、Gazebo 渲染和动态采样见工作空间 `output/m10_refinement/`；早期测试日志属于排查过程，最终以带 final 的运行记录和 `device_results.json` 为准。


## 本轮后续修正（2026-11-30）

- 下部塔架固定，只将上半段柱体和顶灯倒伏；导航雷达及下层舷灯保持固定。
- 恢复双发动机井，修正横向起翘轴、支架和碰撞代理；左右及同时起翘保留原语音命令。
- 前视黑盒子为毫米波雷达外壳。雷达仍位于镜头前方，高度降至 2.389 m；前视相机抬至 2.664 m，实际画面遮挡消失。
- 水动力作用点移到重心附近独立固定坐标系，修正额外偏航力矩；保持 3 m/s 巡航目标，加入纵向阻力前馈，倒车推力限制为 1000 N，与物理插件对齐。
- 同一弯曲航线单轮对比：最大横向误差 2.63 → 1.76 m，P95 2.47 → 1.72 m，RMS 1.17 → 1.18 m；平均航速 2.31 → 2.58 m/s。不能表述为所有误差指标均改善。
- 492 项 Python 检查、8 项 ALOS C++ 检查通过；设备动作全流程与静水物理测试已有记录。按用户要求停止后续检查，直线补测中止，不计为通过。

本轮最终记录在工作空间 `output/m10_iteration3/README.md`，弯曲航线最终数据为 `hydro_tracking_result.json`。正式启动入口仍是 `system_sim_m10.yaml`，重启仿真后加载新模型和参数。此节替代前文涉及整座桅杆倒伏或旧数值的描述。

按用户要求，已撤回 usv_nav 中此前新增的航向控制代码及测试，并删除 M10 的 heading_gain 参数。此前循线对比包含已撤回改动，仅作为历史记录，不能作为当前原版导航算法的验收结论。


## 独立三轴云台（远端 develop 移植）

`payload_gimbal` 已默认启用，安装于驾驶舱顶 `(1.2, -0.6, 2.9)` m，有独立支架。保留原三路固定相机；云台位于前视相机后方。控制入口为 `/usv_1/gimbal/payload_gimbal/control`（`usv_interfaces/msg/GimbalControl`），状态为同路径 `/state`；角度数组顺序为 `[roll, pitch, yaw]`，单位为度。图像为 `/usv_1/sensors/camera/payload_gimbal/image_raw`。

示例：`ros2 topic pub --once /usv_1/gimbal/payload_gimbal/control usv_interfaces/msg/GimbalControl "{mode: 2, angle: [0.0, -15.0, 40.0], speed: [0.0, 0.0, 0.0]}"`。

Blender 工程已加入云台预览，实际 Gazebo 云台由 URDF 传感器宏生成。新增云台约 1.02 万面，没有烘焙到船体 DAE；安装支架和云台质量已计入主刚体配平。当前云台实测与接口说明见工作空间 `output/m10_gimbal_port/README.md` 及 `usv_sim_full/docs/gimbal_camera.md`。

注意：上文旧循线数值包含现已撤回的 `usv_nav` 改动，仅为历史记录；当前导航算法已恢复原版，本轮仅验证云台，不重新进行循线测试。
