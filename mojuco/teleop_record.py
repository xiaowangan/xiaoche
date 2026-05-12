"""
JetRover 键盘遥控 + 演示数据采集 (带实时诊断)
"""
import argparse, time, numpy as np, mujoco, mujoco.viewer, h5py
from datetime import datetime
import pygame

WHEEL_VEL  = 5.0
ARM_DELTA  = 0.03
GRIP_DELTA = 0.15

wheel_cmd   = np.zeros(4)
arm_target  = np.zeros(5)
grip_target = np.zeros(2)
recording   = False
traj_buf    = []
demo_count  = 0
out_path    = "demos.hdf5"


def save_demo(buf, idx):
    obs_arr    = np.array([x[0] for x in buf], dtype=np.float32)
    action_arr = np.array([x[1] for x in buf], dtype=np.float32)
    with h5py.File(out_path, "a") as f:
        grp = f.create_group(f"demo_{idx:04d}")
        grp.create_dataset("obs",    data=obs_arr,    compression="gzip")
        grp.create_dataset("action", data=action_arr, compression="gzip")
        grp.attrs["timestamp"] = datetime.now().isoformat()
        grp.attrs["length"]    = len(buf)
    print(f"  → 写入 {out_path}: demo_{idx:04d}, obs{obs_arr.shape}, action{action_arr.shape}")


def main():
    global arm_target, grip_target, out_path, recording, traj_buf, demo_count

    parser = argparse.ArgumentParser()
    parser.add_argument("--env", default="jetrover_env.xml")
    parser.add_argument("--out", default="demos.hdf5")
    parser.add_argument("--fps", default=20, type=int)
    args = parser.parse_args()
    out_path = args.out

    # ════════════════════════════════════════════════════════════
    # 启动诊断 1：加载模型，打印所有关节、qpos、ctrl 信息
    # ════════════════════════════════════════════════════════════
    print("\n" + "="*60)
    print("  启动诊断 [1/3]: 模型结构")
    print("="*60)
    model = mujoco.MjModel.from_xml_path(args.env)
    data  = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    print(f"  nq={model.nq}  nv={model.nv}  nu={model.nu}  njnt={model.njnt}")

    JT = {0:"free",1:"ball",2:"slide",3:"hinge"}
    print(f"\n  所有关节：")
    for i in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i) or "(无名)"
        jt   = JT.get(model.jnt_type[i], "?")
        qa   = model.jnt_qposadr[i]
        print(f"    [{i:2d}] {name:<28s} type={jt:<6s} qpos[{qa}]={data.qpos[qa]:.4f}")

    print(f"\n  所有执行器：")
    for i in range(model.nu):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) or "(无名)"
        lo, hi = model.actuator_ctrlrange[i]
        print(f"    ctrl[{i:2d}] = {data.ctrl[i]:.3f}   {name:<15s}  range=[{lo:.2f},{hi:.2f}]")

    # ════════════════════════════════════════════════════════════
    # 启动诊断 2：用关节名解析 qpos 索引
    # ════════════════════════════════════════════════════════════
    print("\n" + "="*60)
    print("  启动诊断 [2/3]: 关节索引解析")
    print("="*60)
    def qadr(jname):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
        if jid < 0:
            print(f"  ❌ 找不到关节 '{jname}'")
            return None
        return model.jnt_qposadr[jid]

    arm_qidx  = [qadr(f"joint{i+1}") for i in range(5)]
    grip_qidx = [qadr("r_joint"), qadr("l_joint")]
    print(f"  机械臂 qpos 索引: {arm_qidx}")
    print(f"  夹爪   qpos 索引: {grip_qidx}")

    # ════════════════════════════════════════════════════════════
    # 启动诊断 3：初始化 target 并打印
    # ════════════════════════════════════════════════════════════
    print("\n" + "="*60)
    print("  启动诊断 [3/3]: 初始化控制目标")
    print("="*60)
    arm_target[:]  = [data.qpos[i] for i in arm_qidx]
    grip_target[:] = [data.qpos[i] for i in grip_qidx]
    print(f"  arm_target  初始 = {arm_target}")
    print(f"  grip_target 初始 = {grip_target}")
    print(f"  → 第一次 ctrl 写入将是：")
    print(f"    ctrl[0:4]  = {wheel_cmd}  (车轮速度)")
    print(f"    ctrl[4:9]  = {arm_target}  (机械臂位置)")
    print(f"    ctrl[9:11] = {grip_target}  (夹爪位置)")
    print("="*60 + "\n")

    # ════════════════════════════════════════════════════════════
    # pygame
    # ════════════════════════════════════════════════════════════
    pygame.init()
    screen = pygame.display.set_mode((520, 340))
    pygame.display.set_caption("JetRover 控制台 — 点我获得焦点")
    font  = pygame.font.SysFont("monospace", 14)
    clock = pygame.time.Clock()

    dt    = 1.0 / args.fps
    n_sub = max(1, int(dt / model.opt.timestep))

    # 实时诊断状态
    last_diag_print = 0
    step_count = 0
    qacc_warn_count = 0
    key_event_count = 0
    last_key_pressed = "无"

    print(">>> 点击 pygame 窗口获得焦点后按键 <<<")
    print(">>> 实时诊断每 1 秒打印一次 <<<\n")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            t_loop = time.time()

            # ── pygame 事件 ──────────────────────────────────
            events = pygame.event.get()
            pressed = pygame.key.get_pressed()

            if pressed[pygame.K_ESCAPE]:
                break

            # 小车
            w_target = np.zeros(4)
            if pressed[pygame.K_w]: w_target += [ WHEEL_VEL]*4
            if pressed[pygame.K_s]: w_target += [-WHEEL_VEL]*4
            if pressed[pygame.K_a]: w_target += [-WHEEL_VEL, -WHEEL_VEL,  WHEEL_VEL,  WHEEL_VEL]   # 左转
            if pressed[pygame.K_d]: w_target += [ WHEEL_VEL,  WHEEL_VEL, -WHEEL_VEL, -WHEEL_VEL]   # 右转
            if pressed[pygame.K_q]: w_target += [-WHEEL_VEL,  WHEEL_VEL,  WHEEL_VEL, -WHEEL_VEL]   # 左平移（麦轮，可能打滑）
            if pressed[pygame.K_e]: w_target += [ WHEEL_VEL, -WHEEL_VEL, -WHEEL_VEL,  WHEEL_VEL]   # 右平移
            if pressed[pygame.K_SPACE]: w_target[:] = 0
            # 平滑插值：当前值向目标值缓慢逼近（避免瞬间跳变）
            alpha = 0.15
            wheel_cmd[:] = (1-alpha)*wheel_cmd + alpha*np.clip(w_target, -WHEEL_VEL, WHEEL_VEL)

            # 单次按键
            for ev in events:
                if ev.type != pygame.KEYDOWN:
                    continue
                key_event_count += 1
                last_key_pressed = pygame.key.name(ev.key)
                k = ev.key
                arm_map = {
                    pygame.K_1:(0,+ARM_DELTA), pygame.K_2:(0,-ARM_DELTA),
                    pygame.K_3:(1,+ARM_DELTA), pygame.K_4:(1,-ARM_DELTA),
                    pygame.K_5:(2,+ARM_DELTA), pygame.K_6:(2,-ARM_DELTA),
                    pygame.K_7:(3,+ARM_DELTA), pygame.K_8:(3,-ARM_DELTA),
                    pygame.K_9:(4,+ARM_DELTA), pygame.K_0:(4,-ARM_DELTA),
                }
                if k in arm_map:
                    idx, delta = arm_map[k]
                    arm_target[idx] = float(np.clip(arm_target[idx]+delta, -3.14, 3.14))
                if k == pygame.K_o:
                    grip_target[:] = np.clip(grip_target - GRIP_DELTA, -1.5, 1.5)
                if k == pygame.K_p:
                    grip_target[:] = np.clip(grip_target + GRIP_DELTA, -1.5, 1.5)
                if k == pygame.K_r:
                    recording = True; traj_buf.clear()
                    print("🔴 开始录制")
                elif k == pygame.K_t:
                    if recording and len(traj_buf) > 10:
                        recording = False
                        demo_count += 1
                        save_demo(traj_buf.copy(), demo_count)
                        traj_buf.clear()
                    else:
                        print("⚠ 数据太少")
                        recording = False
                elif k == pygame.K_x:
                    recording = False; traj_buf.clear()
                    print("❌ 放弃")

            # ── 写控制量 ─────────────────────────────────────
            data.ctrl[0:4]  = wheel_cmd
            data.ctrl[4:9]  = arm_target
            data.ctrl[9]  = grip_target[0]   # 右爪：正向
            data.ctrl[10] = -grip_target[1]  # 左爪：反向（镜像）

            # ── 采集 ─────────────────────────────────────────
            if recording:
                obs = np.concatenate([data.qpos[:model.nq], data.qvel[:model.nv]]).astype(np.float32)
                action = np.concatenate([wheel_cmd, arm_target, grip_target]).astype(np.float32)
                traj_buf.append((obs, action))

            # ── 仿真步进（带 NaN 检测）──────────────────────
            try:
                for _ in range(n_sub):
                    mujoco.mj_step(model, data)
                # 检测 qpos/qvel 是否爆炸
                if not np.all(np.isfinite(data.qpos)):
                    qacc_warn_count += 1
                if np.max(np.abs(data.qvel)) > 1000:
                    qacc_warn_count += 1
            except Exception as e:
                print(f"❌ 仿真异常：{e}")

            viewer.sync()
            step_count += 1

            # ── 实时诊断（每秒打印一次）──────────────────
            if time.time() - last_diag_print > 1.0:
                last_diag_print = time.time()
                arm_qpos_now  = np.array([data.qpos[i] for i in arm_qidx])
                grip_qpos_now = np.array([data.qpos[i] for i in grip_qidx])
                print(f"┌── t={step_count*dt:.1f}s ── step={step_count} ── 按键={last_key_pressed}({key_event_count}次)")
                # 车轮单独的 qvel（dof 索引：free joint 占 0~5，所以车轮 dof 从 6 开始）
                wheel_dof = [model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
                             for n in ["wheel_left_front_joint","wheel_left_back_joint",
                                       "wheel_right_front_joint","wheel_right_back_joint"]]
                wheel_qvel = np.array([data.qvel[i] for i in wheel_dof])
                # 底盘 free joint 的速度（前 6 个：x,y,z 平移 + rx,ry,rz 旋转）
                base_qvel = data.qvel[:6] if model.jnt_type[0]==0 else np.zeros(6)
                print(f"│ wheel cmd   : {np.round(wheel_cmd,2)}")
                print(f"│ wheel qvel  : {np.round(wheel_qvel,3)}   (实际转速 rad/s)")
                print(f"│ 底盘 qvel   : {np.round(base_qvel,3)}   (小车 xyz+旋转)")
                print(f"│ arm target  : {np.round(arm_target,3)}")
                print(f"│ arm qpos实际: {np.round(arm_qpos_now,3)}")
                print(f"│ arm 误差    : {np.round(arm_target - arm_qpos_now,3)}")
                print(f"│ grip target : {np.round(grip_target,3)}")
                print(f"│ grip qpos   : {np.round(grip_qpos_now,3)}")
                print(f"│ ctrl[0:11]  : {np.round(data.ctrl[:11],2)}")
                print(f"│ qvel max abs: {np.max(np.abs(data.qvel)):.2f}")
                print(f"│ NaN/爆炸警告: {qacc_warn_count}")
                pygame_focus = pygame.key.get_focused()
                print(f"│ pygame窗口焦点: {pygame_focus}  (False=没焦点，按键不会被捕获)")
                print(f"└─")

            # ── pygame 显示 ──────────────────────────────────
            screen.fill((18, 18, 28))
            lines = [
                "WASD/QE 移动  空格停止",
                "1-0 机械臂  O/P 夹爪",
                "R 录制  T 保存  X 放弃  ESC 退出",
                "",
                f"焦点: {pygame.key.get_focused()}  最后按键: {last_key_pressed}",
                f"录制: {'YES ' + str(len(traj_buf)) + '帧' if recording else 'NO'}",
                f"wheel : {np.round(wheel_cmd,1)}",
                f"arm   : {np.round(arm_target,2)}",
                f"grip  : {np.round(grip_target,3)}",
                f"qvel⁺ : {np.max(np.abs(data.qvel)):.1f}",
            ]
            for i, txt in enumerate(lines):
                col = (255,100,100) if "YES" in txt else (200,220,255)
                surf = font.render(txt, True, col)
                screen.blit(surf, (15, 12 + i*28))
            pygame.display.flip()
            clock.tick(args.fps)

    pygame.quit()
    print(f"\n退出，共保存 {demo_count} 条演示到 {args.out}")


if __name__ == "__main__":
    main()
