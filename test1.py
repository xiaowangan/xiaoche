#!/usr/bin/env python3
import sys
import os
import mujoco
import mujoco.viewer
"""注意URDF_PATH"""
URDF_PATH = "/tmp/jetrover_mecanum.urdf"

print("[1/2] 加载进 MuJoCo...")
try:
    model = mujoco.MjModel.from_xml_path(URDF_PATH)
except Exception as e:
    print(f"❌ 加载失败：{e}")
    sys.exit(1)

data = mujoco.MjData(model)
print(f"✅ 加载成功！nq={model.nq} nv={model.nv} nu={model.nu} nbody={model.nbody}")

print("\n── 关节列表 ──")
for i in range(model.njnt):
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
    print(f"  [{i}] {name}")

print("\n[2/2] 打开 Viewer...")
qpos0 = data.qpos.copy()

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        data.qpos[:] = qpos0
        data.qvel[:] = 0
        mujoco.mj_step(model, data)
        viewer.sync()
