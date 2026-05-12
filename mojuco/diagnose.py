"""
诊断脚本：打印所有关节/执行器/qpos 索引
运行：python diagnose.py --env jetrover_env.xml
"""
import argparse
import numpy as np
import mujoco

parser = argparse.ArgumentParser()
parser.add_argument("--env", default="jetrover_env.xml")
args = parser.parse_args()

model = mujoco.MjModel.from_xml_path(args.env)
data  = mujoco.MjData(model)
mujoco.mj_forward(model, data)

print(f"\n{'='*55}")
print(f"  模型基本信息")
print(f"{'='*55}")
print(f"  nq (qpos长度) = {model.nq}")
print(f"  nv (qvel长度) = {model.nv}")
print(f"  nu (ctrl长度) = {model.nu}")
print(f"  njnt (关节数) = {model.njnt}")

print(f"\n{'='*55}")
print(f"  所有关节详情（名称 / 类型 / qpos起始索引）")
print(f"{'='*55}")
JOINT_TYPES = {0: "free", 1: "ball", 2: "slide", 3: "hinge"}
for i in range(model.njnt):
    name  = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
    jtype = JOINT_TYPES.get(model.jnt_type[i], f"type{model.jnt_type[i]}")
    qadr  = model.jnt_qposadr[i]
    vadr  = model.jnt_dofadr[i]
    val   = data.qpos[qadr]
    print(f"  [{i:2d}] {name:<30s}  type={jtype:<6s}  qpos[{qadr}]={val:.4f}  dof[{vadr}]")

print(f"\n{'='*55}")
print(f"  所有执行器（名称 / ctrl索引 / 当前值）")
print(f"{'='*55}")
for i in range(model.nu):
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
    print(f"  ctrl[{i:2d}] = {data.ctrl[i]:7.4f}   actuator: {name}")

print(f"\n{'='*55}")
print(f"  完整 qpos 当前值")
print(f"{'='*55}")
for i, v in enumerate(data.qpos):
    print(f"  qpos[{i:2d}] = {v:.6f}")

print(f"\n{'='*55}")
print(f"  机械臂关节 qpos 索引推断")
print(f"{'='*55}")
arm_joints = ["joint1","joint2","joint3","joint4","joint5"]
grip_joints = ["r_joint","l_joint"]
for name in arm_joints + grip_joints:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if jid >= 0:
        qadr = model.jnt_qposadr[jid]
        vadr = model.jnt_dofadr[jid]
        print(f"  {name:<12s}  joint_id={jid}  qpos[{qadr}]={data.qpos[qadr]:.4f}  dof[{vadr}]")
    else:
        print(f"  {name:<12s}  *** 未找到 ***")

print(f"\n{'='*55}")
print(f"  结论：teleop_record.py 中应使用的索引")
print(f"{'='*55}")
j1_id   = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "joint1")
rj_id   = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "r_joint")
lj_id   = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "l_joint")
j1_qadr = model.jnt_qposadr[j1_id]
rj_qadr = model.jnt_qposadr[rj_id]
lj_qadr = model.jnt_qposadr[lj_id]
print(f"  arm_target  初始化: data.qpos[{j1_qadr}:{j1_qadr+5}]")
print(f"  grip_target 初始化: data.qpos[[{rj_qadr},{lj_qadr}]]")
print(f"  （把这些数字填进 teleop_record.py 的初始化部分）")
print()
