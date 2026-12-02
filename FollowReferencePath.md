# feat/FollowReferencePath

本文件只记录本仓库向基线发起 PR 的文件增删。行为见工作区 `usv_ws_test` 分支 `feat/FollowReferencePath` 的 `docs/FollowReferencePath.md` 第 3 节，这里不重复。

| 项 | 值 |
| --- | --- |
| 本仓库分支 | `feat/FollowReferencePath` |
| 本分支提交 | `8205c4ffbab7931ef6f67f451b47ae7e09e19975` |
| 实现基线 | `main` `37e683b0ccdc` |
| 本轮 PR 目标 | `develop` |
| 删除的文件 | 无 |

比较范围：`git diff 37e683b0ccdc...8205c4ffbab7931ef6f67f451b47ae7e09e19975`

## 新增

- `env_panel/include/env_panel/own_ship_status_panel.hpp`
- `env_panel/src/own_ship_status_panel.cpp`
- `usv_sim_full/worlds/ccs_open_water_gaogongdao_v2.sdf`
- `usv_sim_full/worlds/models/gaogongdao_harbor_photo_v1/`
- `usv_sim_full/worlds/models/iea15_offshore_turbine/`

## 调整

- `env_panel/CMakeLists.txt`
- `env_panel/package.xml`
- `env_panel/plugin_description.xml`
- `usv_sim_full/config/control_params.yaml`
- `usv_sim_full/config/sensor_config.yaml`
