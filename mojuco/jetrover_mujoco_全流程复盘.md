# JetRover × MuJoCo × Diffusion Policy 全流程复盘

**硬件环境**：RTX 3050 + Ryzen 5800H + 16G RAM，Ubuntu Linux，ROS2 Humble，conda 环境 `proj4`

---

## 一、最终文件结构

```
~/xiaoche/
├── src/
│   ├── urdf/
│   │   ├── jetrover.xacro        # 主入口（需要环境变量）
│   │   ├── car_mecanum.urdf.xacro
│   │   ├── arm.urdf.xacro
│   │   ├── gripper.urdf.xacro
│   │   └── ...（其他子模块）
│   └── meshes/
│       ├── mecanum/              # 麦轮底盘 STL
│       ├── arm/                  # 机械臂 STL
│       ├── gripper/              # 夹爪 STL
│       └── common/               # 公共 STL
├── jetrover.xml                  # URDF 转换出的 MJCF（中间产物）
├── jetrover_env.xml              # ✅ 最终可用的完整环境文件
└── test1.py                      # MuJoCo 加载测试脚本
```

---

## 二、踩坑全记录

### 坑 1：`cat` 命令路径写错
**错误**
```bash
cat src/urdf jetrover.xacro   # 空格当成两个参数
```
**解决**
```bash
cat src/urdf/jetrover.xacro   # 用 / 连接路径
```

---

### 坑 2：xacro 展开失败——找不到包
**错误**
```
PackageNotFoundError: package 'jetrover_description' not found
```
**原因**：`jetrover.xacro` 用了 `$(find jetrover_description)` 和 `$(env ...)` 两类宏，需要 ROS2 ament 索引和环境变量同时满足。

**解决**：设置两个必要环境变量，让 xacro 能正确解析
```bash
export MACHINE_TYPE=JetRover_Mecanum   # 底盘类型
export LIDAR_TYPE=A1                   # 雷达类型
xacro src/urdf/jetrover.xacro > /tmp/jetrover_mecanum.urdf
```

---

### 坑 3：mesh 路径格式错误
**错误**
```
Error opening file 'file:///home/an/xiaoche/install/.../meshes/...'
```
**原因**：xacro 展开后 mesh 路径带了 `file://` 前缀和 install 目录，MuJoCo 需要纯绝对路径指向 `src/meshes/`。

**解决**：用 sed 直接替换
```bash
sed -i 's|file:///home/an/xiaoche/install/jetrover_description/share/jetrover_description/meshes/|/home/an/xiaoche/src/meshes/|g' /tmp/jetrover_mecanum.urdf
```

---

### 坑 4：车轮关节是 fixed，无法驱动
**错误**：加载成功但 `nq=11`，关节列表里没有车轮，只有机械臂。

**原因**：URDF 里四个车轮关节类型是 `type="fixed"`。

**解决**：sed 批量改为 `continuous`
```bash
sed -i 's|<joint name="wheel_left_front_joint" type="fixed">|<joint name="wheel_left_front_joint" type="continuous">|g' /tmp/jetrover_mecanum.urdf
sed -i 's|<joint name="wheel_left_back_joint" type="fixed">|<joint name="wheel_left_back_joint" type="continuous">|g' /tmp/jetrover_mecanum.urdf
sed -i 's|<joint name="wheel_right_front_joint" type="fixed">|<joint name="wheel_right_front_joint" type="continuous">|g' /tmp/jetrover_mecanum.urdf
sed -i 's|<joint name="wheel_right_back_joint" type="fixed">|<joint name="wheel_right_back_joint" type="continuous">|g' /tmp/jetrover_mecanum.urdf
```

---

### 坑 5：车轮 axis 是零向量
**错误**
```
ValueError: Error: axis too small in joint
Element name 'wheel_left_front_joint'
```
**原因**：URDF 里车轮 `<axis xyz="0 0 0"/>`，改成 continuous 后 MuJoCo 要求 axis 必须是非零向量。

**解决**：改为绕 Y 轴旋转（麦轮正确旋转轴）
```bash
sed -i '/wheel_left_front_joint/,/wheel_left_back_joint/{s|<axis xyz="0 0 0"/>|<axis xyz="0 1 0"/>|}' /tmp/jetrover_mecanum.urdf
sed -i '/wheel_left_back_joint/,/wheel_right_front_joint/{s|<axis xyz="0 0 0"/>|<axis xyz="0 1 0"/>|}' /tmp/jetrover_mecanum.urdf
sed -i '/wheel_right_front_joint/,/wheel_right_back_joint/{s|<axis xyz="0 0 0"/>|<axis xyz="0 1 0"/>|}' /tmp/jetrover_mecanum.urdf
sed -i '/wheel_right_back_joint/,/imu_joint/{s|<axis xyz="0 0 0"/>|<axis xyz="0 1 0"/>|}' /tmp/jetrover_mecanum.urdf
```

---

### 坑 6：env.xml include jetrover.xml 冲突
**错误**
```
Schema violation: unrecognized element 'compiler'
```
**原因**：`jetrover.xml` 是完整的 `<mujoco>` 文件，已含 `<compiler>`，不能被另一个 `<mujoco>` 文件 include（会有重复顶层标签冲突）。

**解决**：用 Python 脚本把地面、灯光、执行器直接合并进 `jetrover.xml`，生成 `jetrover_env.xml`，不用 include。

---

## 三、完整可复现流程（从零开始）

```bash
# 0. 激活环境
conda activate proj4
pip install mujoco xacro

# 1. 克隆仓库
git clone https://github.com/xiaowangan/xiaoche.git
cd ~/xiaoche

# 2. 展开 xacro → URDF
export MACHINE_TYPE=JetRover_Mecanum
export LIDAR_TYPE=A1
xacro src/urdf/jetrover.xacro > /tmp/jetrover_mecanum.urdf

# 3. 修复 mesh 路径
sed -i 's|file:///home/an/xiaoche/install/jetrover_description/share/jetrover_description/meshes/|/home/an/xiaoche/src/meshes/|g' /tmp/jetrover_mecanum.urdf

# 4. 修复车轮关节
sed -i 's|type="fixed">|type="continuous">|g' /tmp/jetrover_mecanum.urdf   # 注意：只改车轮！实际用精确名称
# axis 修复
sed -i '/wheel_left_front_joint/,/wheel_left_back_joint/{s|<axis xyz="0 0 0"/>|<axis xyz="0 1 0"/>|}' /tmp/jetrover_mecanum.urdf
sed -i '/wheel_left_back_joint/,/wheel_right_front_joint/{s|<axis xyz="0 0 0"/>|<axis xyz="0 1 0"/>|}' /tmp/jetrover_mecanum.urdf
sed -i '/wheel_right_front_joint/,/wheel_right_back_joint/{s|<axis xyz="0 0 0"/>|<axis xyz="0 1 0"/>|}' /tmp/jetrover_mecanum.urdf
sed -i '/wheel_right_back_joint/,/imu_joint/{s|<axis xyz="0 0 0"/>|<axis xyz="0 1 0"/>|}' /tmp/jetrover_mecanum.urdf

# 5. URDF → MJCF
python -c "
import mujoco
model = mujoco.MjModel.from_xml_path('/tmp/jetrover_mecanum.urdf')
mujoco.mj_saveLastXML('jetrover.xml', model)
print('nq=', model.nq, 'nv=', model.nv)
"
# 期望输出: nq=15 nv=15

# 6. 合并环境（地面+灯光+执行器）→ jetrover_env.xml
# 运行之前写好的 Python 合并脚本（见上文）

# 7. 启动仿真————————先激活环境
python -c "
import mujoco, mujoco.viewer
model = mujoco.MjModel.from_xml_path('jetrover_env.xml')
data = mujoco.MjData(model)
print(f'nu={model.nu}, nq={model.nq}')
with mujoco.viewer.launch_passive(model, data) as v:
    while v.is_running():
        mujoco.mj_step(model, data)
        v.sync()
"
```

---

## 四、当前状态 & 下一步

### ✅ 已完成
| 项目 | 状态 |
|------|------|
| MuJoCo 安装 | ✅ |
| URDF 加载进 MuJoCo | ✅ |
| 麦轮底盘可驱动（4轮 continuous） | ✅ |
| 机械臂 5 关节 + 夹爪 2 关节 | ✅ |
| 执行器定义（velocity + position） | ✅ |
| 地面 + 灯光 + 背景 | ✅ |
| 目标抓取物（红色方块） | ✅ |

### 🔲 下一步：采集演示数据
| 步骤 | 说明 |
|------|------|
| 1. 键盘/手柄 Teleoperation | WASD 控制小车，数字键控制机械臂 |
| 2. 保存轨迹为 HDF5 | obs（位置/速度）+ action（控制量） |
| 3. 采集 50~200 条演示 | 任务：小车前进 → 机械臂抓取方块 |
| 4. 配置 Diffusion Policy | 设置 obs_dim/action_dim/网络结构 |
| 5. 训练（batch_size=32，3050适用） | 约 300 epoch |
| 6. 推理测试 | 在仿真环境中跑策略 |

### 机器人关节总览
```
nq = 15，nv = 15，nu = 11

车轮（velocity control）:
  [0] wheel_left_front_joint
  [1] wheel_left_back_joint
  [2] wheel_right_front_joint
  [3] wheel_right_back_joint

机械臂（position control）:
  [4] joint1   [5] joint2   [6] joint3
  [7] joint4   [8] joint5

夹爪（position control）:
  [9] r_joint  [10] l_joint
  （+ l_in_joint, l_out_joint, r_in_joint, r_out_joint 为从动关节）
```
