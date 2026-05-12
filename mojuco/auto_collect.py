"""
JetRover 自动演示采集器（脚本化策略）
=====================================================
不需要手动操作，脚本自动完成 pick-and-place 任务并记录演示。
支持添加随机噪声扰动，生成多样化演示数据。

任务流程（每条演示）：
  阶段0: 初始位姿复位
  阶段1: 小车前进到物体旁
  阶段2: 机械臂伸出 + 张开夹爪
  阶段3: 夹爪闭合抓取
  阶段4: 机械臂收回
  阶段5: 小车移动到放置台
  阶段6: 机械臂伸出到平台上方
  阶段7: 夹爪张开放下
  阶段8: 机械臂归位

用法：
  python auto_collect.py --env jetrover_env.xml --out demos.hdf5 --n 50
  python auto_collect.py --env jetrover_env.xml --out demos.hdf5 --n 50 --noise 0.05
"""

import argparse
import time
import numpy as np
import mujoco
import h5py
from datetime import datetime


# ─── 可调参数 ────────────────────────────────────────────────
WHEEL_VEL   = 3.0
SIM_FPS     = 20       # 控制频率
SIM_DT      = 1.0 / SIM_FPS


# ─── 阶段定义（每个阶段：持续帧数 + 目标控制量）─────────────
def build_phases(noise_scale=0.0):
    """
    返回 [(frames, wheel4, arm5, grip2), ...]
    noise_scale: 在关节目标上叠加的高斯噪声标准差（rad）
    """
    def rn(shape, scale=noise_scale):
        return np.random.normal(0, scale, shape) if scale > 0 else np.zeros(shape)

    phases = [
        # (帧数, 车轮速度[4], 机械臂目标[5], 夹爪目标[2])
        # ── 阶段1: 小车前进靠近物体 ──
        (30, [WHEEL_VEL]*4,  [0.0, 0.3, 0.5, -0.3, 0.0], [-0.5, -0.5]),
        # ── 阶段2: 停车，机械臂伸向物体上方 ──
        (25, [0]*4,           [0.0+rn(1)[0], 0.8+rn(1)[0], 0.8+rn(1)[0],
                                -0.5+rn(1)[0], 0.1+rn(1)[0]], [-0.8, -0.8]),
        # ── 阶段3: 机械臂下探 ──
        (20, [0]*4,           [0.0+rn(1)[0], 1.0+rn(1)[0], 1.1+rn(1)[0],
                                -0.6+rn(1)[0], 0.0+rn(1)[0]], [-0.8, -0.8]),
        # ── 阶段4: 夹爪闭合抓取 ──
        (20, [0]*4,           [0.0, 1.0, 1.1, -0.6, 0.0],  [ 0.5,  0.5]),
        # ── 阶段5: 机械臂抬起 ──
        (20, [0]*4,           [0.0, 0.5, 0.6, -0.3, 0.0],  [ 0.5,  0.5]),
        # ── 阶段6: 小车后退转向到放置台 ──
        (15, [-WHEEL_VEL]*4,  [0.0, 0.5, 0.6, -0.3, 0.0],  [ 0.5,  0.5]),
        (20, [WHEEL_VEL, WHEEL_VEL, -WHEEL_VEL, -WHEEL_VEL],  # 右旋
              [0.0, 0.5, 0.6, -0.3, 0.0], [0.5, 0.5]),
        (25, [WHEEL_VEL]*4,   [0.0, 0.5, 0.6, -0.3, 0.0],  [ 0.5,  0.5]),
        # ── 阶段7: 停车，机械臂伸向平台 ──
        (25, [0]*4,           [0.2+rn(1)[0], 0.8+rn(1)[0], 0.9+rn(1)[0],
                                -0.5+rn(1)[0], 0.0+rn(1)[0]], [ 0.5,  0.5]),
        # ── 阶段8: 夹爪张开放下 ──
        (20, [0]*4,           [0.2, 0.8, 0.9, -0.5, 0.0],  [-0.5, -0.5]),
        # ── 阶段9: 机械臂归位 ──
        (20, [0]*4,           [0.0, 0.0, 0.0,  0.0, 0.0],  [-0.5, -0.5]),
    ]
    return phases


def get_obs(data, nq, nv):
    qpos = data.qpos[:nq].copy()
    qvel = data.qvel[:nv].copy()
    return np.concatenate([qpos, qvel]).astype(np.float32)


def run_episode(model, data, noise_scale=0.0, render=False, viewer=None):
    """
    运行一条完整演示，返回 (obs_list, action_list)
    """
    # 复位
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    phases   = build_phases(noise_scale)
    obs_buf  = []
    act_buf  = []

    arm_pos  = np.zeros(5)
    grip_pos = np.full(2, -0.5)

    for (frames, wheel, arm_tgt, grip_tgt) in phases:
        arm_tgt  = np.array(arm_tgt,  dtype=float)
        grip_tgt = np.array(grip_tgt, dtype=float)

        for _ in range(frames):
            # 平滑插值（避免关节跳变）
            arm_pos  += 0.15 * (arm_tgt  - arm_pos)
            grip_pos += 0.15 * (grip_tgt - grip_pos)

            # 写控制量
            data.ctrl[0:4]  = wheel
            data.ctrl[4:9]  = arm_pos
            data.ctrl[9:11] = grip_pos

            # 构造 action（与 teleop 保持一致格式）
            action = np.concatenate([
                np.array(wheel,    dtype=np.float32),
                arm_pos.astype(np.float32),
                grip_pos.astype(np.float32)
            ])

            # 仿真步进
            n_sub = max(1, int(SIM_DT / model.opt.timestep))
            for _ in range(n_sub):
                mujoco.mj_step(model, data)

            obs = get_obs(data, model.nq, model.nv)
            obs_buf.append(obs)
            act_buf.append(action)

            if render and viewer is not None:
                viewer.sync()

    return np.array(obs_buf, dtype=np.float32), np.array(act_buf, dtype=np.float32)


def save_demo(hdf5_path, idx, obs, action, noise_scale):
    with h5py.File(hdf5_path, "a") as f:
        grp = f.create_group(f"demo_{idx:04d}")
        grp.create_dataset("obs",    data=obs,    compression="gzip")
        grp.create_dataset("action", data=action, compression="gzip")
        grp.attrs["timestamp"]   = datetime.now().isoformat()
        grp.attrs["length"]      = len(obs)
        grp.attrs["noise_scale"] = noise_scale


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--env",   default="jetrover_env.xml")
    parser.add_argument("--out",   default="demos.hdf5")
    parser.add_argument("--n",     default=50,   type=int,   help="采集条数")
    parser.add_argument("--noise", default=0.04, type=float, help="关节噪声标准差(rad)")
    parser.add_argument("--render",action="store_true",       help="显示仿真画面（慢）")
    args = parser.parse_args()

    print(f"加载: {args.env}")
    model = mujoco.MjModel.from_xml_path(args.env)
    data  = mujoco.MjData(model)
    print(f"模型: nq={model.nq} nv={model.nv} nu={model.nu}")
    print(f"计划采集 {args.n} 条，噪声={args.noise} rad")
    print(f"输出: {args.out}\n")

    viewer = None
    if args.render:
        import mujoco.viewer as mv
        # 无渲染锁模式（passive）
        viewer = mv.launch_passive(model, data)

    success = 0
    for i in range(1, args.n + 1):
        # 前10条用零噪声（clean demos），之后加噪声
        ns = 0.0 if i <= 10 else args.noise
        obs, action = run_episode(model, data, noise_scale=ns, render=args.render, viewer=viewer)
        save_demo(args.out, i, obs, action, ns)
        success += 1
        print(f"  [{i:3d}/{args.n}] 完成，length={len(obs)}, noise={ns:.3f}")

    if viewer:
        viewer.close()

    print(f"\n✅ 完成！共采集 {success} 条演示，保存到 {args.out}")
    print(f"   obs_dim={obs.shape[1]}  action_dim={action.shape[1]}")

    # 打印统计
    with h5py.File(args.out, "r") as f:
        keys = list(f.keys())
        lengths = [f[k].attrs["length"] for k in keys]
    print(f"   平均轨迹长度: {np.mean(lengths):.0f} 帧")


if __name__ == "__main__":
    main()
