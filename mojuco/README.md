# JetRover 采集流程使用说明

## 文件清单

| 文件 | 作用 |
|------|------|
| `teleop_record.py`  | 键盘手动遥控 + 录制，按 R 开始、T 保存 |
| `auto_collect.py`   | 脚本自动采集，一次性生成 N 条演示 |
| `env_additions.xml` | 把放置台、目标方块加进环境的 XML 片段 |

---

## 第一步：更新环境文件（加放置台）

打开 `jetrover_env.xml`，在 `<worldbody>` 标签内粘贴 `env_additions.xml` 的内容。

---

## 第二步：快速采集策略

推荐分两轮：

### 轮一：手动采集 10 条高质量演示

```bash
python teleop_record.py --env jetrover_env.xml --out demos.hdf5
```

操作步骤：
1. 按 `R` 开始录制
2. WASD 开小车到红色方块旁
3. 数字键伸出机械臂（1~5 控制各关节，+/-）
4. `P` 闭合夹爪抓取
5. WASD 开车到蓝色平台旁
6. 数字键把机械臂移到平台上方
7. `O` 张开夹爪放下
8. 按 `T` 保存这条轨迹
9. 重复 10 次

### 轮二：自动采集剩余 40 条（带噪声扰动）

```bash
python auto_collect.py --env jetrover_env.xml --out demos.hdf5 --n 40 --noise 0.04
```

脚本会在你手动演示的基础动作上加随机扰动，自动生成更多样化的数据。  
全程无需操作，约 5 分钟跑完（不开渲染更快）。

如果你想看仿真画面：
```bash
python auto_collect.py --env jetrover_env.xml --out demos.hdf5 --n 40 --render
```

---

## 第三步：验证数据

```python
import h5py, numpy as np

with h5py.File("demos.hdf5", "r") as f:
    keys = list(f.keys())
    print(f"共 {len(keys)} 条演示")
    for k in keys[:3]:
        obs    = f[k]["obs"][:]
        action = f[k]["action"][:]
        print(f"  {k}: obs{obs.shape}, action{action.shape}")
```

期望输出：
```
共 50 条演示
  demo_0001: obs(185, 30), action(185, 11)
  demo_0002: obs(185, 30), action(185, 11)
  ...
```

---

## 数据格式说明

| 字段 | Shape | 含义 |
|------|-------|------|
| `obs` | (T, 30) | T 帧，qpos(15) + qvel(15) |
| `action` | (T, 11) | 车轮速度(4) + 机械臂目标(5) + 夹爪目标(2) |

---

## 关于机械臂为什么是 5 轴

你的 JetRover 配的是 **5-DOF 机械臂**（joint1~5），不是 6 轴工业臂。
- 前3关节（joint1~3）负责**末端位置**
- 后2关节（joint4~5）负责**末端姿态**

5轴对于桌面 pick-and-place 任务完全够用，6轴通常需要额外自由度来避障或特殊姿态，你的场景不需要。

---

## 下一步：训练 Diffusion Policy

数据采集完成后：
```bash
git clone https://github.com/real-stanford/diffusion_policy
cd diffusion_policy
# 按照 README 配置你的 obs_dim=30, action_dim=11
# batch_size=32 适配你的 RTX 3050
```
