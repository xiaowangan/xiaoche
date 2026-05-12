#!/usr/bin/env python3
"""
测试脚本：将 jetrover xacro 展开为 URDF，再加载进 MuJoCo 查看
用法：python test_mujoco.py [acker|mecanum|tank]
注意URDF_PATH
"""

import subprocess
import sys
import os
import tempfile
import mujoco
import mujoco.viewer
import numpy as np

# ── 1. 确定底盘类型 ──────────────────────────────────────────
# ── 1. 确定底盘类型 ──────────────────────────────────────────
chassis = sys.argv[1] if len(sys.argv) > 1 else "mecanum"

chassis_map = {
    "mecanum": "JetRover_Mecanum",
    "acker":   "JetRover_Acker",
    "tank":    "JetRover_Tank",
}
assert chassis in chassis_map, "底盘类型必须是 acker / mecanum / tank"

# 注入环境变量，xacro 展开时会读取
os.environ["MACHINE_TYPE"] = chassis_map[chassis]
os.environ.setdefault("LIDAR_TYPE", "A1")  # 默认A1，可改

REPO_ROOT = os.path.dirname(os.path.abspath(__file__))
XACRO_FILE = os.path.join(REPO_ROOT, "src/urdf/jetrover.xacro")

print(f"[1/3] 展开 xacro，底盘类型: {chassis}")

# ── 2. 用 xacro 命令展开为标准 URDF ─────────────────────────
with tempfile.NamedTemporaryFile(suffix=".urdf", delete=False, mode="w") as f:
    urdf_path = f.name

result = subprocess.run(
    ["xacro", XACRO_FILE],
    capture_output=True, text=True
)

if result.returncode != 0:
    print("❌ xacro 展开失败：")
    print(result.stderr)
    sys.exit(1)

urdf_str = result.stdout

# MuJoCo 要求 mesh 路径是绝对路径或相对于 URDF 所在目录
# 把 package://jetrover_description/meshes 替换为实际路径
mesh_root = os.path.join(REPO_ROOT, "src/meshes")

# 替换 ament 解析后的绝对路径（install目录）
import re
urdf_str = re.sub(
    r'file://[^\s"\']*?/meshes/',
    f"{mesh_root}/",
    urdf_str
)

with open(urdf_path, "w") as f:
    f.write(urdf_str)

print(f"    URDF 已写入临时文件: {urdf_path}")

# ── 3. 加载进 MuJoCo ─────────────────────────────────────────
print("[2/3] 加载进 MuJoCo...")

try:
    model = mujoco.MjModel.from_xml_string(
        urdf_str,
        assets={}   # mesh 路径已替换为绝对路径，无需额外 assets
    )
except Exception:
    # 备用：从文件加载（有时绝对路径更可靠）
    try:
        model = mujoco.MjModel.from_xml_path(urdf_path)
    except Exception as e:
        print(f"❌ MuJoCo 加载失败：{e}")
        print("\n常见原因：")
        print("  1. mesh 文件路径未找到 → 检查 src/meshes/ 目录")
        print("  2. URDF 包含 MuJoCo 不支持的标签 → 考虑转 MJCF")
        os.unlink(urdf_path)
        sys.exit(1)

data = mujoco.MjData(model)

print(f"✅ 加载成功！")
print(f"   关节数 (nq): {model.nq}")
print(f"   自由度  (nv): {model.nv}")
print(f"   执行器  (nu): {model.nu}")
print(f"   刚体数       : {model.nbody}")

# 打印所有关节名
print("\n── 关节列表 ──")
for i in range(model.njnt):
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
    print(f"  [{i}] {name}")

print("\n── 执行器列表 ──")
for i in range(model.nu):
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
    print(f"  [{i}] {name}")

# ── 4. 打开可视化窗口 ─────────────────────────────────────────
print("\n[3/3] 打开 MuJoCo Viewer（关闭窗口即退出）...")

with mujoco.viewer.launch_passive(model, data) as viewer:
    # 记录初始关节角度
    qpos0 = data.qpos.copy()
    
    while viewer.is_running():
        # PD控制：让所有关节保持初始位置
        data.ctrl[:] = 0  # 如果有actuator
        
        # 直接锁定关节位置（没有actuator时用这个）
        data.qpos[:] = qpos0
        data.qvel[:] = 0
        
        mujoco.mj_step(model, data)
        viewer.sync()

os.unlink(urdf_path)
print("完成。")
