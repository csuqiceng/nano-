# 具身智能机械手控制平台 - PyBullet 仿真方案

> 版本:v1.0
> 日期:2026-07-30
> 状态:技术验证用,适用于 MVP 零成本阶段
> 关联文档:[01-实现方案文档.md](./01-实现方案文档.md) / [04-可行性评估报告.md](./04-可行性评估报告.md)

---

## 一、为什么用 PyBullet

### 1.1 定位

PyBullet 是本项目 **MVP 阶段零成本技术验证**的核心仿真工具,用于在没买 UR5e(¥25-30 万)之前,先跑通「文本指令 → LLM → JSON 参数 → 仿真机械手执行」的完整软件链路。

### 1.2 选型理由

| 对比项 | PyBullet | Isaac Sim | Gazebo | MuJoCo |
|--------|----------|-----------|--------|--------|
| 安装难度 | `pip install` 一行 | 10GB+ 安装包 | 需配 ROS | 二进制下载 |
| 物理引擎 | Bullet(开源) | PhysX(NVIDIA) | ODE/Bullet | MuJoCo(开源) |
| GPU 依赖 | 不需要 | 必须 RTX | 不需要 | 不需要 |
| 六轴机械手支持 | ✅ URDF 直接加载 | ✅ | ✅ | ✅ MJCF |
| 实时渲染 | CPU 软渲染够用 | 光追渲染 | OpenGL | 软渲染 |
| 上手成本 | 半天 | 1-2 周 | 1 周 | 2-3 天 |
| 许可证 | zlib 开源 | 商用免费 | Apache 2 | Apache 2 |
| **本项目选择** | ✅ **MVP 首选** | 后期研究用 | ROS 集成阶段 | 不用 |

**结论**:MVP 阶段用 PyBullet,**3 周零成本**就能验证软件链路,后期上真机后改用 Gazebo(Ignition)与 ROS 2 集成。

---

## 二、PyBullet 是什么

### 2.1 一句话定义

PyBullet 是基于 Bullet 物理引擎的 Python 仿真库,通过加载 URDF/SDF 模型文件,在虚拟世界里模拟机器人的运动学、动力学、碰撞检测,并提供正向/逆向运动学计算接口。

### 2.2 工作原理

```
┌─────────────────────────────────────────────────┐
│              PyBullet 仿真循环                   │
│                                                 │
│  ① 加载 URDF 模型 → 创建虚拟机械手              │
│       ↓                                         │
│  ② 设置初始位姿(关节角、末端位姿)              │
│       ↓                                         │
│  ③ 步进仿真 stepSimulation()(1/240s 一步)     │
│       ↓                                         │
│  ④ 读取状态(关节角、力矩、末端位姿)            │
│       ↓                                         │
│  ⑤ 计算目标(逆运动学 IK / 轨迹规划)            │
│       ↓                                         │
│  ⑥ 下发控制(位置/速度/力矩)                    │
│       ↓                                         │
│  ⑦ 碰撞检测 + 物理积分                          │
│       ↓                                         │
│  ⑧ 渲染画面(GUI 模式)或返回图像(Direct 模式) │
│                                                 │
│  循环 ③→⑧,直到任务完成                         │
└─────────────────────────────────────────────────┘
```

### 2.3 关键能力清单

| 能力 | API | 用途 |
|------|-----|------|
| 加载模型 | `loadURDF()` | 加载机械手、夹爪、工件、桌面 |
| 正运动学 | `getLinkState()` | 由关节角算末端位姿 |
| 逆运动学 | `calculateInverseKinematics()` | 由目标位姿反算关节角 |
| 碰撞检测 | `getContactPoints()` / `getClosestPoints()` | 检查是否撞到环境/自身 |
| 施加控制 | `setJointMotorControl2()` | 位置/速度/力矩三种模式 |
| 读取状态 | `getJointState()` / `getJointStates()` | 关节角、速度、力矩 |
| 渲染图像 | `getCameraImage()` | 第三视角画面或自定义相机 |
| 步进仿真 | `stepSimulation()` | 推进物理世界 1/240s |

---

## 三、六轴工业机械手仿真能力评估

### 3.1 能力结论

✅ **PyBullet 完全可以仿真六轴工业机械手**,且是它的典型应用场景。

### 3.2 支持的六轴机型(URDF 模型直接可用)

| 机型 | 自由度 | URDF 来源 | 适用场景 |
|------|--------|-----------|---------|
| **UR5e** | 6 | PyBullet 官方示例自带 | 本项目 MVP 首选 |
| **UR3 / UR10** | 6 | PyBullet 官方 + ROS-Industrial | 小/大工件 |
| **Kuka iiwa 14/7** | 7 | Bullet 例子 `kuka_iiwa` | 高精度装配 |
| **Franka Emika Panda** | 7 | 第三方 URDF | 力控研究 |
| **通用六轴** | 6 | 自定义 URDF | 任意厂商 |

### 3.3 仿真覆盖度

| 仿真项 | 支持度 | 说明 |
|--------|--------|------|
| 正运动学 | ✅ 完整 | 关节角 → 末端位姿 |
| 逆运动学 | ✅ 完整 | 末端位姿 → 关节角(基于 DLS/Jacobian) |
| 关节位置控制 | ✅ 完整 | 伺服位置环 |
| 关节速度控制 | ✅ 完整 | 伺服速度环 |
| 力矩控制 | ⚠️ 有但不精确 | Sim-to-Real gap 大,摩擦/刚度建模不准 |
| 碰撞检测 | ✅ 完整 | 自身、环境、工件 |
| 轨迹规划 | ⚠️ 简单 | IK 逐点插值,复杂规划需配合 OMPL |
| 夹爪抓取 | ⚠️ 近似 | 摩擦力建模粗糙,抓取仿真可信度中 |
| 视觉感知 | ✅ 完整 | 内置虚拟相机,可生成 RGB-D |
| 力觉感知 | ⚠️ 有噪声 | 真实力传感器差异较大 |

---

## 四、环境搭建

### 4.1 安装

```bash
# 一行安装,无需额外依赖
pip install pybullet

# 验证
python -c "import pybullet; print(pybullet.getAPIVersion())"
```

### 4.2 启动官方 Kuka 示例(开箱即用)

```bash
# 自带 GUI 演示:Kuka iiwa 抓取小方块
python -m pybullet.examples.kuka
```

运行后会弹出 3D 窗口,看到 Kuka 机械手抓取方块的全过程。

### 4.3 启动 UR5e 相关示例

```bash
# 其他参考示例
python -m pybullet.examples.kuka_cam            # 带相机的 Kuka
python -m pybullet.examples.inverse_kinematics  # 逆运动学
python -m pybullet.examples.urdfEditor          # URDF 编辑器
```

---

## 五、核心实现代码

### 5.1 最小可运行示例:加载 UR5e 并运动

```python
"""
PyBullet 仿真最小示例:加载 UR5e,做一次关节运动
"""
import pybullet as p
import pybullet_data
import time

# ① 连接仿真(GUI 模式显示窗口,无头用 p.DIRECT)
physics_client = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# ② 设置重力 + 步长
p.setGravity(0, 0, -9.81)
p.setTimeStep(1. / 240)

# ③ 加载地面
p.loadURDF("plane.urdf")

# ④ 加载 UR5e(从 ROS-Industrial 或 PyBullet data 获取 urdf)
robot_id = p.loadURDF("ur5e.urdf", basePosition=[0, 0, 0], useFixedBase=True)

# ⑤ 读取关节信息
num_joints = p.getNumJoints(robot_id)
print(f"UR5e 共 {num_joints} 个关节")

# ⑥ 设置目标关节角(六个轴,单位弧度)
target_angles = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]

# ⑦ 位置控制模式,逐帧步进
for joint_idx, angle in enumerate(target_angles):
    p.setJointMotorControl2(
        bodyUniqueId=robot_id,
        jointIndex=joint_idx,
        controlMode=p.POSITION_CONTROL,
        targetPosition=angle,
        force=100.0
    )

# ⑧ 仿真循环,直到机械手稳定
for _ in range(2000):
    p.stepSimulation()
    time.sleep(1. / 240.)

p.disconnect()
```

### 5.2 逆运动学(IK):给定末端位姿反算关节角

```python
"""
逆运动学:让末端到达 [0.3, 0.2, 0.5] 位置
"""
import pybullet as p

# 末端 link 的 index(UR5e 通常为 7 或工具末端)
end_effector_link = 7

target_pos = [0.3, 0.2, 0.5]
target_orn = p.getQuaternionFromEuler([0, math.pi, 0])  # 末端朝向

# 计算关节角
joint_angles = p.calculateInverseKinematics(
    bodyUniqueId=robot_id,
    endEffectorLinkIndex=end_effector_link,
    targetPosition=target_pos,
    targetOrientation=target_orn,
    maxNumIterations=200,
    residualThreshold=1e-4
)

# joint_angles 即为 6 个关节的目标角度,下发控制即可
for joint_idx, angle in enumerate(joint_angles[:6]):
    p.setJointMotorControl2(robot_id, joint_idx, p.POSITION_CONTROL, angle)
```

### 5.3 碰撞检测

```python
"""
检测机械手当前位姿是否与环境/自身发生碰撞
"""
# 自身碰撞
self_collisions = p.getContactPoints(bodyA=robot_id, bodyB=robot_id)
if self_collisions:
    print(f"⚠️  发生自身碰撞 {len(self_collisions)} 处")

# 与环境物体碰撞(假设桌子 id = table_id)
env_collisions = p.getContactPoints(bodyA=robot_id, bodyB=table_id)
if env_collisions:
    print(f"⚠️  撞到桌子 {len(env_collisions)} 处")

# 最近距离(未接触也要预警)
closest = p.getClosestPoints(bodyA=robot_id, bodyB=table_id, distance=0.05)
if closest:
    print(f"⚠️  距离桌子最近 {closest[0][8]} 米,接近危险")
```

### 5.4 集成到本项目的 SafetyChecker(对接方案文档 3.5 节)

```python
"""
PyBulletSimulator:对接方案文档 v1.1 安全判断第三层(预演仿真)
"""
import pybullet as p
import pybullet_data
from dataclasses import dataclass

@dataclass
class SimResult:
    success: bool
    reason: str = ""
    max_torque: float = 0.0
    collision_count: int = 0

class PyBulletSimulator:
    """预演仿真器(无头模式,不弹窗口)"""

    def __init__(self, urdf_path: str):
        self.client = p.connect(p.DIRECT)  # 无头模式
        p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=self.client)
        p.setGravity(0, 0, -9.81, physicsClientId=self.client)
        p.loadURDF("plane.urdf", physicsClientId=self.client)
        self.robot = p.loadURDF(urdf_path, useFixedBase=True, physicsClientId=self.client)

    def simulate_trajectory(self, trajectory: list, max_steps: int = 5000) -> SimResult:
        """
        在仿真里完整跑一遍轨迹,返回是否安全
        trajectory: 关节角序列 [[j1..j6], ...]
        """
        max_torque = 0.0
        collision_count = 0

        for target_angles in trajectory:
            # 下发目标
            for j, angle in enumerate(target_angles):
                p.setJointMotorControl2(
                    self.robot, j, p.POSITION_CONTROL, angle, force=200.0,
                    physicsClientId=self.client
                )
            # 步进若干步,让物理收敛
            for _ in range(50):
                p.stepSimulation(physicsClientId=self.client)

                # 检查碰撞
                self_coll = p.getContactPoints(self.robot, self.robot, physicsClientId=self.client)
                collision_count += len(self_coll)

                # 检查力矩
                for j in range(6):
                    state = p.getJointState(self.robot, j, physicsClientId=self.client)
                    max_torque = max(max_torque, abs(state[3]))  # appliedTorque

            if collision_count > 0:
                return SimResult(False, f"仿真中发生碰撞 {collision_count} 次", max_torque, collision_count)
            if max_torque > 150.0:  # UR5e 额定力矩上限
                return SimResult(False, f"力矩超限 {max_torque:.1f} Nm", max_torque, collision_count)

        return SimResult(True, "仿真通过", max_torque, 0)

    def close(self):
        p.disconnect(physicsClientId=self.client)
```

---

## 六、URDF 模型来源

### 6.1 模型获取渠道

| 来源 | 机型 | 链接/路径 |
|------|------|-----------|
| **PyBullet 官方 data** | Kuka iiwa、UR 系列 | `pybullet_data.getDataPath()` |
| **ROS-Industrial** | UR5e、UR10、Kuka、ABB、Fanuc | https://github.com/ros-industrial/universal_robot |
| **yourdfpy** | URDF 解析与转换 | https://github.com/clemense/yourdfpy |
| **厂商官方** | UR / Franka / Kuka | 各厂商 GitHub |
| **自研** | 自定义六轴 | 用 URDF Editor 生成 |

### 6.2 UR5e URDF 获取示例

```bash
# 从 ROS-Industrial 仓库获取 UR5e URDF
git clone https://github.com/ros-industrial/universal_robot.git
# URDF 文件位置:
# universal_robot/ur_description/urdf/ur5e.urdf.xacro
# 需用 xacro 转换为纯 URDF
```

### 6.3 URDF 关键字段(简化示例)

```xml
<robot name="ur5e">
  <link name="base_link"> ... </link>
  <link name="shoulder_link"> ... </link>
  <link name="upper_arm_link"> ... </link>
  <link name="forearm_link"> ... </link>
  <link name="wrist_1_link"> ... </link>
  <link name="wrist_2_link"> ... </link>
  <link name="wrist_3_link"> ... </link>

  <joint name="shoulder_pan_joint" type="revolute">
    <parent link="base_link"/>
    <child link="shoulder_link"/>
    <limit lower="-6.28" upper="6.28" velocity="3.14" effort="150.0"/>
  </joint>
  <!-- 其余 5 个关节同理 -->
</robot>
```

---

## 七、在项目中的落地路径

### 7.1 三周零成本验证计划(对接可行性报告第 6.3 节)

| 周次 | 任务 | 产出 |
|------|------|------|
| **第 1 周** | 搭 MockAdapter + PyBullet 仿真环境 | UR5e 能在 PyBullet 里运动、读取状态 |
| **第 2 周** | 集成 DeepSeek,跑通「文本 → LLM → JSON 参数 → 仿真执行」 | LLM 输出参数驱动机械手 |
| **第 3 周** | React WebUI,显示仿真画面 + 状态 | 浏览器看机械手干活 |

### 7.2 在系统架构中的位置

```
用户文本指令
    ↓
LLM(DeepSeek) → 任务参数 JSON
    ↓
SafetyChecker 第三层:预演仿真(可选) ←── PyBullet 在这里
    ↓
MockAdapter(开发期)/ ROS2Adapter(实机)
    ↓
[PyBullet 仿真机械手] / [UR5e 真机]
```

### 7.3 MockAdapter 实现(对接方案文档 3.6 节)

```python
"""
MockAdapter:用 PyBullet 模拟机械手,接口完全对齐 RobotAdapter 抽象
开发期无需真机,实机阶段切到 ROS2Adapter 即可,上层代码零修改
"""
import pybullet as p
import pybullet_data
from dataclasses import dataclass
from typing import Tuple

@dataclass
class RobotState:
    joint_angles: Tuple[float, ...]
    joint_torques: Tuple[float, ...]
    cartesian_pose: Tuple[float, ...]
    temperature: float = 25.0
    errors: list = None
    estop_active: bool = False
    safety_controller_status: str = "OK"

class MockAdapter:
    """PyBullet 仿真 Adapter"""

    def __init__(self, urdf_path: str = "ur5e.urdf"):
        self.client = p.connect(p.GUI)  # 开发期用 GUI 看画面,生产用 p.DIRECT
        p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=self.client)
        p.setGravity(0, 0, -9.81, physicsClientId=self.client)
        p.loadURDF("plane.urdf", physicsClientId=self.client)
        self.robot = p.loadURDF(urdf_path, useFixedBase=True, physicsClientId=self.client)

    def connect(self, config: dict) -> bool:
        return True

    def execute_task(self, task_params: dict, trajectory) -> bool:
        for target in trajectory:
            for j, angle in enumerate(target):
                p.setJointMotorControl2(self.robot, j, p.POSITION_CONTROL, angle,
                                        physicsClientId=self.client)
            for _ in range(50):
                p.stepSimulation(physicsClientId=self.client)
        return True

    def get_safety_state(self) -> RobotState:
        states = p.getJointStates(self.robot, range(6), physicsClientId=self.client)
        return RobotState(
            joint_angles=tuple(s[0] for s in states),
            joint_torques=tuple(s[3] for s in states),
            cartesian_pose=p.getLinkState(self.robot, 7, physicsClientId=self.client)[:2]
        )

    def get_display_state(self) -> dict:
        state = self.get_safety_state()
        return {"joints": state.joint_angles, "pose": state.cartesian_pose}

    def soft_stop(self) -> bool:
        # 在仿真里冻结所有关节
        for j in range(6):
            cur = p.getJointState(self.robot, j, physicsClientId=self.client)[0]
            p.setJointMotorControl2(self.robot, j, p.POSITION_CONTROL, cur,
                                    physicsClientId=self.client)
        return True

    def disconnect(self) -> bool:
        p.disconnect(physicsClientId=self.client)
        return True
```

---

## 八、PyBullet 仿真的局限性

### 8.1 仿真与真机的差距(Sim-to-Real Gap)

| 差异项 | PyBullet 仿真 | 真机 | 影响 |
|--------|---------------|------|------|
| **摩擦系数** | 固定常数 | 随温度/磨损变化 | 抓取成功率虚高 |
| **关节刚度** | 理想刚性 | 柔性、有间隙 | 轨迹精度虚高 |
| **力矩控制** | 噪声小、线性 | 非线性、温度漂移 | 力控算法不可直接迁移 |
| **传感器噪声** | 无 | 编码器/力矩有噪声 | 滤波算法需重新调 |
| **碰撞响应** | 刚体接触 | 有形变、有缓冲 | 碰撞检测通过≠实机安全 |
| **通讯延迟** | 0ms | 10-100ms | 控制环带宽需重新评估 |
| **环境建模** | 几何精确 | 工件有毛刺/变形 | 抓取策略可能失败 |

### 8.2 不能用 PyBullet 替代真机验证的场景

| 场景 | 原因 |
|------|------|
| **力觉装配** | 柔性接触建模差,力控参数不可迁移 |
| **精密插装** | 间隙 < 0.1mm 时仿真不可信 |
| **安全认证** | 认证机构要求真机测试报告 |
| **人机协作安全** | ISO/TS 15066 力/压力限制需真人测试 |

### 8.3 PyBullet 能验证的部分(本项目 MVP 关心)

| 验证项 | 可信度 | 说明 |
|--------|--------|------|
| LLM 意图理解 → JSON 参数 | ✅ 高 | 与物理无关,纯软件链路 |
| 协议适配层接口正确性 | ✅ 高 | 接口契约验证 |
| 安全判断模块逻辑 | ✅ 高 | 静态规则、碰撞检测算法验证 |
| WebUI 状态显示 | ✅ 高 | 数据流验证 |
| 关节角运动可行性 | ⚠️ 中 | 无碰撞,但精度待实机验证 |
| 抓取策略 | ⚠️ 低 | 摩擦建模粗糙 |
| 力控策略 | ❌ 低 | 不可迁移 |

---

## 九、从仿真到实机的迁移策略

### 9.1 渐进式部署原则

```
阶段一(MVP 仿真):PyBullet + MockAdapter
    ↓ 验证软件链路通过
阶段二(实机接入):UR5e + ROS2Adapter,关闭预演仿真
    ↓ 安全判断改为静态+碰撞检测
阶段三(生产化):实机 + Gazebo 仿真兜底(用于回归测试)
```

### 9.2 迁移 checklist

- [ ] 仿真里 LLM 输出 JSON 参数 → MockAdapter 执行完整闭环
- [ ] 仿真里安全判断拦截至少 3 类违规指令
- [ ] 切换到 ROS2Adapter 时,上层代码零修改(只改 config.yaml)
- [ ] 实机首次运行时,`safety_check_level` 设为 `full`(强制跑预演仿真)
- [ ] 实机首 10 次任务全程人工监督 + 急停就位

---

## 十、总结

### 10.1 一句话结论

PyBullet 是本项目 MVP 阶段的**零成本验证利器**,能跑通完整软件链路,但不能替代真机做安全认证与力控验证。

### 10.2 关键数字

| 指标 | 数值 |
|------|------|
| 安装成本 | `pip install pybullet`(一行) |
| 验证周期 | 3 周 |
| 仿真步长 | 1/240s(约 4ms) |
| 默认重力 | -9.81 m/s² |
| UR5e 关节数 | 6 |
| 硬件成本 | ¥0(纯软件) |

### 10.3 推荐行动

```
第 1 步(今天):pip install pybullet
第 2 步:python -m pybullet.examples.kuka  ← 看 demo
第 3 步:复制本文档 5.1 节代码,加载 UR5e
第 4 步:接入 DeepSeek,跑通文本 → JSON → 仿真运动
第 5 步:3 周后用 demo 决策是否买 UR5e
```
