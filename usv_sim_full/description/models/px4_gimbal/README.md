# PX4 CGO3 Meshes

The four STL files in `meshes/` are copied from PX4-Autopilot's
`Tools/simulation/gz/models/gimbal/meshes/` directory. They are used only as
visual assets by the ROS-controlled WAM-V payload gimbal; its model, ROS
interfaces, and control implementation remain in `usv_sim_full`.

Source project: PX4-Autopilot, BSD-3-Clause license.

M10 uses Blender-derived assets in `meshes_lowpoly/`. These keep the same BSD-3-Clause source attribution. Their native millimetre coordinates are recentered into the URDF joint frames; `metadata.json` records the source hashes, offsets and triangle counts. The original `meshes/` files used by M5 are unchanged. Rebuild with `tools/m10_gimbal_lowpoly.py` using Blender background mode.
