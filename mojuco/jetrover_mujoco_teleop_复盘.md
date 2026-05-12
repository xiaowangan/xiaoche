# JetRover MuJoCo Teleop 调试全流程复盘

**环境**：RTX 3050 + Ryzen 5800H + Ubuntu + ROS2 Humble + conda proj4  
**目标**：键盘控制小车+机械臂，采集 Diffusion Policy 演示数据

---

## 一、环境文件准备

### 问题 1：目标方块 freejoint 导致 qpos 偏移

**现象**：`nq=22`（原本预期 15），机械臂 `arm_target` 初始化读错位置，启动即乱动。

**原因**：在 `jetrover_env.xml` 的 `worldbody` 里给目标方块加了 `<freejoint/>`，占用了 qpos[0:7]（位置 xyz=3 + 四元数 xyzw=4），导致后续所有关节的 qpos 索引全部后移 7 位。

**解决**：不要写死索引，改用关节名查询：
```python
def qadr(jname):
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
    return model.jnt_qposadr[jid]
arm_target[:] = [data.qpos[qadr(f"joint{i+1}")] for i in range(5)]
```

---

### 问题 2：放置平台缺失

**现象**：环境里只有地面和红色目标方块，没有放置区域，pick-and-place 任务不完整。

**解决**：在 `worldbody` 里加固定台子和方块：
```xml
<!-- 目标方块（可被夹走）-->
<body name="target_box" pos="0.6 0 0.025">
  <freejoint/>
  <geom type="box" size="0.02 0.02 0.02" rgba="0.9 0.1 0.1 1" mass="0.1" condim="4"/>
</body>

<!-- 放置平台（固定）-->
<body name="place_platform" pos="0.5 -0.8 0">
  <geom type="cylinder" size="0.035 0.125" pos="0 0 0.125" rgba="0.25 0.35 0.8 1"/>
  <geom type="box" size="0.13 0.13 0.01" pos="0 0 0.26" rgba="0.2 0.45 0.9 1" friction="1.0 0.005 0.0001"/>
</body>
```

---

## 二、键盘控制方案选型

### 问题 3：MuJoCo viewer 拦截键盘

**现象**：原代码用 `mujoco.viewer.launch_passive` 的 `key_callback`，按 W/S/A/D 会控制相机视角而不是小车（地面出现网格、视角变黑等），数字键切换渲染模式。

**原因**：MuJoCo viewer 有内置快捷键，优先级高于 `key_callback`，W/S/A/D 和数字键都被 viewer 拦截。

**尝试方案 1：pynput 全局监听**  
失败——Ubuntu Wayland 环境下 pynput 无法捕获全局键盘事件（按键无输出）。

**最终方案：pygame 独立窗口**  
开一个 pygame 控制台窗口，点击获得焦点后按键，完全绕过 viewer：
```python
pygame.init()
screen = pygame.display.set_mode((520, 340))
# 主循环里读取
pressed = pygame.key.get_pressed()
events  = pygame.event.get()
```

---

## 三、物理仿真崩溃（NaN/爆炸）

### 问题 4：仿真启动即 `Nan, Inf or huge value in QACC`

**现象**：第一帧就报 `WARNING: Nan, Inf or huge value in QACC at DOF 10`，车轮 qvel 飙到 8000+。

**根本原因（多个叠加）**：

| 原因 | 说明 |
|------|------|
| position ctrl 目标=0，但关节实际≠0 | 启动时 ctrl 全 0，但 qpos 非 0，控制器全力往 0 拽 |
| `kp=50, forcerange=±1000` | 刚度太高 + 力矩上限太大，关节质量（0.03kg）极小，瞬间加速无穷大 |
| 无 damping | 关节无阻尼，能量无法耗散，系统发散 |
| 夹爪被动关节（l_in/l_out/r_in/r_out）无约束 | 4 个从动关节自由摆动，跟着爆炸 |

**解决**：
1. 启动时初始化 ctrl 对齐当前 qpos
2. 降低 kp（50→30→100，最终配合 forcerange 调整）
3. 加 `<default>` 块统一给所有关节加 `damping` 和 `armature`
4. 改用 `integrator="implicitfast"`（更稳定的积分器）
5. 机械臂关节各自加 `damping="0.5" armature="0.01"`

---

## 四、车轮 actuator 不工作

### 问题 5：车轮 ctrlrange 被锁死为 [0, 0]

**现象**：诊断输出 `wheel_lf range=[0.00, 0.00]`，ctrl 写入 3 被 clip 成 0，小车完全不动。

**原因**：URDF 的 `<velocity>` actuator 没有指定 `ctrlrange`，MuJoCo 默认值是 [0,0]（不是无穷大！）。

**解决**：手动加 ctrlrange：
```xml
<velocity name="wheel_lf" joint="wheel_left_front_joint" kv="3" ctrlrange="-10 10" forcerange="-1.5 1.5"/>
```

---

### 问题 6：小车底盘没有 freejoint，整车钉死在世界坐标

**现象**：`ctrl` 有值，`wheel qvel` 有小值，但 `底盘 qvel = [0,0,0,0,0,0]`，小车完全不动。

**原因**：URDF → MJCF 转换后，所有 link 直接挂在 worldbody 下，但没有 freejoint 把底盘与世界连接，底盘被隐式固定（等价于焊死）。

**诊断方法**：看 `底盘 qvel` 是否全 0，以及所有 freejoint 列表里有没有底盘对应的关节。

**解决**：把所有车体包进一个 base_link body 并加 freejoint：
```xml
<body name="base_link" pos="0 0 0.05">
  <freejoint name="base_freejoint"/>
  <inertial pos="0 0 0.02" mass="5.0" diaginertia="0.1 0.1 0.15"/>
  <!-- 原来的所有 geom + 车轮 body + 机械臂 body 全部放这里 -->
</body>
```

---

### 问题 7：车轮 damping 太大/太小

**现象**：
- damping=0.5（太大）→ velocity actuator 力矩全被耗散，车轮转不动
- damping=0.001（太小）→ 松开按键后车轮靠惯性猛转，车子跳起

**解决**：车轮 damping=0.05（中等），松手自然减速：
```xml
<joint name="wheel_left_front_joint" ... damping="0.05" armature="0.001"/>
```

---

### 问题 8：motor actuator 导致车轮飞转

**尝试**：把车轮从 velocity 换成 motor（直接力矩），ctrl=5 N·m，`wheel qvel` 飙到 64~1520 rad/s，车跳起。

**原因**：motor 直接给力矩，0.3kg 小轮惯量极小，5 N·m → 角加速度 = 5/0.000039 ≈ 128000 rad/s²，一帧就飞。

**解决**：改回 velocity actuator，velocity 控制器内置速度反馈更稳定。

---

### 问题 9：按键瞬间松开车辆跳起

**原因**：`wheel_cmd` 瞬间从 5 归零，velocity 目标突变，控制器给反向力矩制动，配合车轮残余惯量造成机械冲击。

**解决**：加速度平滑插值：
```python
alpha = 0.15
wheel_cmd[:] = (1-alpha)*wheel_cmd + alpha*np.clip(w_target, -WHEEL_VEL, WHEEL_VEL)
```

---

## 五、机械臂问题

### 问题 10：joint1 完全不跟随（绕 Z 轴旋转）

**现象**：`arm target[0]=0.36`，`arm qpos[0]=0.003`，误差 0.357，关节完全没动。

**原因**：joint1 绕垂直轴旋转，需要驱动整个手臂旋转，力矩需求大；而 `forcerange=±15` 加上 `kp=30` 力矩根本不够。

**解决**：大幅提升参数：`kp=200, kv=20, forcerange=±100`

---

### 问题 11：ARM_DELTA 太小，每次只转 1.7°

**解决**：`ARM_DELTA = 0.03 → 0.1`（每按一次 ≈ 5.7°，明显可见）

---

## 六、夹爪问题

### 问题 12：夹爪方向错误（两爪同向偏转）

**原因**：`r_joint` 和 `l_joint` 是镜像关节，给相同 ctrl 值会同向运动，看起来像两个手指都朝一边倒。

**解决**：左爪指令取反：
```python
data.ctrl[9]  =  grip_target[0]   # 右爪正向
data.ctrl[10] = -grip_target[1]   # 左爪取反（镜像）
```

---

### 问题 13：夹爪持续震荡抖动

**原因**：`kp=40, forcerange=±30`，刚度过高，小关节（mass≈0.002kg）在目标位置附近反复超调。

**解决**：大幅降低：`kp=8, kv=2, forcerange=±3`，并给关节加阻尼：
```xml
<joint name="r_joint" ... damping="0.5" armature="0.001"/>
<joint name="l_joint" ... damping="0.5" armature="0.001"/>
```

---

## 七、麦轮横移问题

### 问题 14：A/D 按键（横移）没有反应

**原因**：麦克纳姆轮的横移靠轮上的斜向辊子产生侧向分力。URDF→MJCF 转换时，车轮 geom 是整体 mesh（普通轮），没有辊子结构，侧向摩擦系数和纵向一样大，对角轮反转时力相互抵消，车不会横移。

**解决（近期）**：A/D 改为差速转向（左右轮速度相反），Q/E 保留麦轮逻辑但实际效果有限：
```python
if pressed[pygame.K_a]: w_target += [-WHEEL_VEL, -WHEEL_VEL,  WHEEL_VEL,  WHEEL_VEL]  # 左转
if pressed[pygame.K_d]: w_target += [ WHEEL_VEL,  WHEEL_VEL, -WHEEL_VEL, -WHEEL_VEL]  # 右转
```

**解决（彻底）**：给每个车轮 geom 加各向异性摩擦 `friction="2.0 0.001 0.0001"`（侧向阻力极小），或用多个小圆柱 geom 模拟辊子（复杂，后期优化）。

---

## 八、最终工作状态（当前）

| 功能 | 状态 | 备注 |
|------|------|------|
| W/S 前进/后退 | ✅ | 平滑加减速 |
| A/D 原地转向 | ✅ | 差速实现 |
| Q/E 横移 | ⚠️ | 车轮打滑，效果差 |
| 机械臂 1~9/0 | ✅ | 5 关节均响应 |
| 夹爪 O/P | ✅ | 双爪对称张合 |
| 仿真稳定 | ✅ | qvel max ≈ 2，无爆炸 |
| 目标方块 | ✅ | 红色小立方体 |
| 放置平台 | ✅ | 蓝色固定台 |
| HDF5 录制 | ✅ | R 开始，T 保存 |

---

## 九、关键参数速查

### jetrover_env.xml
```xml
<!-- 底盘 -->
<inertial pos="0 0 0.05" mass="2.0" diaginertia="0.02 0.02 0.03"/>	<!--原本-->
<inertial pos="0 0 0.02" mass="5.0" diaginertia="0.1 0.1 0.15"/>
<freejoint name="base_freejoint"/>

<!-- 车轮 joint -->
damping="0.001" armature="0.0001"	<!--原本-->
damping="0.05" armature="0.001"

<!-- 车轮 actuator -->
<motor name="wheel_lf" joint="wheel_left_front_joint" gear="1" ctrlrange="-50 50"/><!--原本-->
<velocity name="wheel_lf" joint="wheel_left_front_joint" kv="10" ctrlrange="-15 15" forcerange="-5 5"/><!--原本-->
<velocity kv="3" ctrlrange="-10 10" forcerange="-1.5 1.5"/>
<geom type="mesh" rgba="0.1 0.1 0.1 1" mesh="wheel_left_front_link_collision" friction="2.0 0.05 0.001" condim="4"/>

<!-- 地面 -->
<geom name="floor" type="plane" size="10 10 0.1" condim="3" friction="0.8 0.005 0.0001" rgba="0.6 0.6 0.6 1"/>
<geom name="floor" type="plane" size="10 10 0.1" condim="4" friction="2.0 0.05 0.001" rgba="0.6 0.6 0.6 1"/>

<!-- 机械臂 joint -->
damping="0.5" armature="0.01"

<!-- 机械臂 actuator -->
<position kp="200" kv="20" ctrlrange="-2.09 2.09" forcerange="-100 100"/>

<!-- 夹爪 joint -->
damping="0.5" armature="0.001"

<!-- 夹爪 actuator -->
<position kp="8" kv="2" ctrlrange="-0.5 0.5" forcerange="-3 3"/>

<!-- 积分器 -->
integrator="implicitfast"
```

### teleop_record.py
```python
WHEEL_VEL  = 5.0   # 车轮目标速度 rad/s
ARM_DELTA  = 0.1   # 机械臂单次步长 rad（≈5.7°）
GRIP_DELTA = 0.15  # 夹爪单次步长 rad

alpha = 0.15  # 速度平滑系数

# 左爪取反
data.ctrl[9]  =  grip_target[0]
data.ctrl[10] = -grip_target[1]
```

---

## 十、踩坑规律总结

1. **URDF→MJCF 必须手动检查 actuator ctrlrange**，默认值 [0,0] 会把所有控制量 clip 成 0
2. **底盘必须有 freejoint**，否则整车焊死无法移动，但 qvel 诊断不会报错
3. **qpos 索引不要写死**，freejoint 占 7 个 qpos（xyz + 四元数），每加一个就偏移
4. **关节质量极小时 kp 不能太大**，否则一帧内加速到无穷大导致 NaN
5. **velocity actuator 比 motor 稳定**，motor 需要自己实现速度环
6. **Wayland 下 pynput 不可用**，改用 pygame 独立窗口读键盘
7. **调参顺序**：先保证物理稳定（不 NaN），再调力矩（能动），最后调手感（平滑）

---

## 十一、下一步

1. **采集演示数据**：R 开始录制，完成一次 pick-and-place，T 保存（建议手动 10 条 + 自动脚本 40 条）
2. **配置 Diffusion Policy**：obs_dim=44（nq+nv），action_dim=11，batch_size=32
3. **训练**：约 300 epoch，RTX 3050 约 2~3 小时
4. **推理测试**：在仿真里跑策略，检验泛化能力
