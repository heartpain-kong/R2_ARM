# R2_ARM — 六轴机械臂控制系统

![MCU](https://img.shields.io/badge/MCU-STM32H723VGTx-03234B)
![IDE](https://img.shields.io/badge/IDE-Keil%20MDK--ARM%20AC6-1f6feb)
![Loop](https://img.shields.io/badge/Control-1%20kHz-e05d44)
![Sim](https://img.shields.io/badge/Simulation-MATLAB%20R2025a-f39c12)

基于 **STM32H723VGTx** 的六自由度机械臂 + 四轮麦轮底盘嵌入式控制系统。
1 kHz 硬实时中断中完成遥控解析、底盘解算、机械臂逆解 / 规划 / 动力学前馈与 CAN 总线下发；
配套 MATLAB 运动学仿真（自包含，不依赖 Robotics Toolbox）对逆解、工作空间、轨迹与奇异位形做闭环验证。

> 代码风格：BSP / Driver / Algorithm / Task 分层，C 与 C++ 混编（电机类用 C++，算法与任务用 C），
> 全部实时控制集中在 `Task1ms_Callback()` 中，主循环留空。

---

## 目录

- [一、系统概览](#一系统概览)
- [二、硬件配置](#二硬件配置)
- [三、软件架构](#三软件架构)
- [四、运动学模型](#四运动学模型)
- [五、控制流程](#五控制流程)
- [六、MATLAB 仿真与验证](#六matlab-仿真与验证)
- [七、逆解实现说明](#七逆解实现说明)
- [八、编译与烧录](#八编译与烧录)
- [九、调试指南](#九调试指南)
- [十、已知限制与后续计划](#十已知限制与后续计划)

---

## 一、系统概览

| 项目 | 说明 |
|---|---|
| 主控 | STM32H723VGTx，Cortex-M7，SYSCLK 480 MHz（HSE 24 MHz → PLL M=2 / N=40 / P=1），HCLK 240 MHz |
| 执行机构 | 6 轴机械臂（3× 达妙 + 3× 灵足）＋ 4 轮麦轮底盘（4× 大疆 M3508） |
| 总线 | 3 路 FDCAN @ 1 Mbps，三类电机协议并存（扩展帧 / MIT 标准帧 / 大疆标准帧） |
| 控制周期 | TIM8 → **1 ms**（主控制）；TIM7 → 500 µs；TIM6 → 10 µs（预留） |
| 遥控 | SBUS（UART5，25 字节帧）→ 5 通道 + 2 段开关 |
| 调试 | USB CDC 虚拟串口 + Keil Watch 变量触发 |
| 仿真 | MATLAB R2025a，7 张 220 dpi 结果图，见[第六节](#六matlab-仿真与验证) |

核心能力：

- **解析逆解**：Pieper 球腕解耦，一次求解 8 组解，关节限幅后按“离参考角最近”选解，避免关节翻转；
- **腕部奇异处理**：`|sin q5| < 0.01` 时沿用上一帧 `q4/q6`，抑制腕部简并导致的数值跳变；
- **运动规划**：目标位姿 → 逆解一次 → 关节空间 S 型斜坡逼近，速度按 `最大偏差 / T_total` 自适应；
- **动力学前馈**：重力 + 科氏/离心项前馈到 J2 / J3 / J5 的力矩环；
- **安全保护**：目标与反馈偏差 > 0.2 rad 或超行程时，立即清零力矩并进入保护态。

---

## 二、硬件配置

### 2.1 关节与电机映射

| 关节 | 电机型号 | 总线 | CAN ID | 控制模式 | 关节限位 (°) |
|---|---|---|---|---|---|
| J1 | 达妙 DM-J4310 | FDCAN2 | 1 | 位置 | ±180 |
| J2 | 达妙 DM-J10010L | FDCAN2 | 2 | 力矩 + 前馈 | −170 ~ +15 |
| J3 | 灵足 LZ-02 | FDCAN1 | 1 | 力矩 + 前馈 | −50 ~ +50 |
| J4 | 达妙 DM-G6220 | FDCAN2 | 3 | 位置 | ±180 |
| J5 | 灵足 LZ-05 | FDCAN1 | 2 | 力矩 + 前馈 | −15 ~ +90 |
| J6 | 灵足 LZ-05 | FDCAN1 | 3 | 位置 | ±180 |
| 底盘 ×4 | 大疆 M3508 + C620 | FDCAN3 | 1–4 | 速度环 | — |

> 电机侧与关节侧的符号修正量 `arm_plus_minus[6] = {-2, 1, -1, -1, 1, 1}`，
> 与 `arm_Deviation[]` 一起把「电机原始值」映射到「关节角」，逆解输出前统一乘该系数。

### 2.2 外设分配

| 外设 | 用途 |
|---|---|
| FDCAN1 | 灵足电机（扩展帧，`0x18/0x02` 主动上报模式） |
| FDCAN2 | 达妙电机（MIT 模式，使能/失能/零位为 8 字节 0xFF…） |
| FDCAN3 | 大疆 M3508（标准帧 1–4 号） |
| UART5 | SBUS 遥控接收 |
| USART1/2/3/10、UART7 | 备用串口 / 上位机通信 |
| SPI2、ADC1、ADC3 | 传感器扩展 |
| USB_CDC | 调试虚拟串口（`usbd_cdc_if.c`） |
| TIM8 / TIM7 / TIM6 | 1 ms 主控 / 500 µs / 10 µs 任务 |
| 底盘几何 | 麦轮 ±45° 辊子，轮半径 63.5 mm，减速比 19:1 |

---

## 三、软件架构

```
User_File/
├── algorithm/
│   ├── PID/                 alg_pid        位置/速度 PID
│   ├── Slope/               alg_slope      一阶斜坡（目标逼近）
│   ├── math_support/        math_support   4×4 齐次变换、6×6 求逆、四元数、几何雅可比、LM 步长
│   ├── chassis/             chassis        麦轮正/逆解（4 轮速度合成）
│   └── robot/
│       ├── ik/              ik             解析逆解（8 组解 + 限幅 + 就近选解）
│       ├── Dynamic/         Dynamic        重力/科氏前馈力矩
│       ├── path_Planning/   Curve          S 曲线 / 五次多项式
│       ├── robot_task.cpp   规划器、1 ms 控制入口、调试量
│       └── robot_sports_data.h  底盘几何参数
├── BSP/                     CAN / UART 底层
├── Driver/remote_control/   SBUS 解析 + 行为模式状态机
├── motor/                   motor_LZ / motor_DM / motor_DJ / motor_YS 驱动类
└── task/                    motor_task / control_task
```

分层原则：

1. **BSP** 只负责帧收发（`bsp_fdcan.cpp`、`UART.cpp`），不含业务；
2. **Driver** 把电机协议封装成类（`Class_Motor_LZ/DM/DJ`），对外暴露 `Set_Pos/Set_W/Set_T/Set_Kp/Set_Kd`；
3. **Algorithm** 纯数学，不调用 HAL，可直接搬到 MATLAB / PC 复现；
4. **Task** 负责调度与状态机，所有实时动作在 1 ms 中断内按固定顺序执行。

---

## 四、运动学模型

### 4.1 改进 D-H 参数（与固件 `ik.cpp` 的 `DH[6][4]` 一致）

| i | θ (关节角) | α<sub>i−1</sub> | a<sub>i−1</sub> (mm) | d<sub>i</sub> (mm) |
|---|---|---|---|---|
| 1 | q₁ | 0° | 0 | 129 |
| 2 | q₂ | −90° | 0 | 0 |
| 3 | q₃ | 0° | 325 | 0 |
| 4 | q₄ | −90° | 0 | 226.5 |
| 5 | q₅ | +90° | 0 | 0 |
| 6 | q₆ | −90° | 0 | 234（含 74 + 160 工具段） |

单连杆变换（`math_matrix_DH()`，改进 D-H / Craig 约定）：

$$
T_i=\begin{bmatrix}
c\theta_i & -s\theta_i & 0 & a_{i-1}\\
s\theta_i c\alpha_{i-1} & c\theta_i c\alpha_{i-1} & -s\alpha_{i-1} & -d_i s\alpha_{i-1}\\
s\theta_i s\alpha_{i-1} & c\theta_i s\alpha_{i-1} & c\alpha_{i-1} & d_i c\alpha_{i-1}\\
0&0&0&1
\end{bmatrix},\qquad
T_0^6=\prod_{i=1}^{6}T_i
$$

### 4.2 解析逆解（Pieper 解耦）

1. **腕心**：$W = p - d_6\,z_6$（工具长度沿末端 z 轴退掉）；
2. **θ₁**：$\theta_1=\operatorname{atan2}(W_y,W_x)$，另一解 $+\pi$（肩左 / 肩右）；
3. **θ₃**：把腕心投影到关节 1 平面，余弦定理
   $\sin\theta_3=-\dfrac{A^2+B^2-a_2^2-d_4^2}{2a_2d_4}$，$\cos\theta_3=\pm\sqrt{1-\sin^2\theta_3}$（肘上 / 肘下）；
4. **θ₂**：平面二连杆 $\theta_2=\operatorname{atan2}(-B,A)-\operatorname{atan2}(K_2,K_1)$，$K_1=a_2-d_4s_3,\;K_2=d_4c_3$；
5. **腕部**：$R_3^6=R_0^{3\top}R$，由
   $c_5=r_{23},\;\theta_4=\operatorname{atan2}(r_{33},-r_{13}),\;\theta_6=\operatorname{atan2}(-r_{22},r_{21})$，
   翻转解为 $(\theta_4+\pi,\,-\theta_5,\,\theta_6+\pi)$。

合计最多 **8 组解** → 逐组限幅 → 与参考角（优先电机反馈，其次上一帧）取欧氏距离最小者。

### 4.3 奇异处理

| 奇异类型 | 判据 | 处理 |
|---|---|---|
| 腕部奇异 | $\lvert\sin\theta_5\rvert<0.01$ | q₄/q₆ 沿用上一帧，q₅ 变化率限制在 ±90°/帧 |
| 肩/肘伸展奇异 | 腕心落在工作空间边界（余弦定理 \|tmp\|>1） | 该组解直接丢弃，返回参考角 |

### 4.4 工作空间（关节全行程采样 12 万组）

| 方向 | 范围 |
|---|---|
| X | −742 ~ +738 mm |
| Y | −745 ~ +743 mm |
| Z | −414 ~ +878 mm |
| 最大伸距 | ≈ 879 mm |

---

## 五、控制流程

`Task1ms_Callback()`（TIM8，1 kHz）内的固定执行顺序：

```
┌─ 1. 遥控解析 behavior.mode_set()          SBUS → 5 通道 + 2 开关 → 4 种模式
├─ 2. 底盘解算 robot_chassis_M_motion()     麦轮逆解 → 4× M3508 速度环
├─ 3. 机械臂
│     ├─ 规划中：arm_planning_update()      关节斜坡步进 + 动力学前馈 → 电机给定
│     └─ 空闲：  arm_control_task_init()    IK 保持当前位置
│                arm_control_task_T()       力矩前馈 + Kp/Kd 整定
├─ 4. motor_task()                          三类电机的数据组帧与 CAN 下发
└─ 5. arm_control_task_ik()                 正解更新调试量（位置 / 欧拉角）
```

四种遥控模式（`control_behaviour.cpp`）：

| 模式 | 触发 | 行为 |
|---|---|---|
| `control_system_stop` | 开关居中 | 底盘与机械臂保持零速 |
| `control_chassis_run` | 右开关 + 摇杆 | 麦轮平移/自转（X/Y 取绝对值大者，防斜向漂移） |
| `control_chassis_run1` | 右开关另一档 | 同上，不同速度标定 |
| `control_arm` | 右开关 + 摇杆 | 机械臂规划模式 |

运动规划（`robot_task.cpp`）：

```
arm_planning_start(p_target, q_target, T_total)
    ├─ 读反馈 → 正解得到当前位姿
    ├─ 对目标位姿做一次 IK  →  joint_target[6]
    ├─ 每关节速度 = |Δq| / (T_total × 1000)   （1 ms 步进一次）
    └─ 1 ms 内：q += slope(q → joint_target)，同时算前馈力矩 → 下发
```

---

## 六、MATLAB 仿真与验证

`matlab/` 下三个文件即可复现全部结果（**不依赖 Robotics Toolbox**）：

| 文件 | 作用 |
|---|---|
| `r2_arm_sim.m` | 主仿真：生成 7 张图到 `docs/images/` |
| `pieper_ik.m` | 解析逆解函数（Pieper 球腕解耦，8 组解 + 限位 + 就近选解） |
| `check_pieper_dh.m` | 与原始推导稿 `pieper_DH.m` 的逐项对照（见[第七节](#七逆解实现说明)） |

```matlab
cd R2_ARM/matlab
r2_arm_sim          % 约 1~2 分钟，输出 docs/images/*.png
```

### 6.1 构型与关节坐标系

![构型](docs/images/fig1_arm_structure.png)

改进 D-H 约定下每个关节的 z 轴即其旋转轴：J2/J3、J5/J6 分别共点且正交，
构成肩部万向节与球腕；末端沿 z₆ 伸出 234 mm 工具段。

### 6.2 可达工作空间

![工作空间](docs/images/fig2_workspace.png)

12 万组关节角采样（含关节限位）得到的点云与 XY / XZ 投影：
最大伸距 879 mm，包络近似“上鼓下扁”的球壳，底盘侧留有 −414 mm 的下探空间。

### 6.3 逆解闭环验证

![逆解验证](docs/images/fig3_ik_verify.png)

600 组随机可达位姿的验证流程为 `q → T → IK → q' → T'`，再比较 `T` 与 `T'`：

| 指标 | 结果 |
|---|---|
| 非奇异样本（535 组）位置误差 | **max 5.7×10⁻¹³ mm**（float32 / 双精度舍入量级） |
| 非奇异样本姿态误差 | **max 1.7×10⁻⁶ deg** |
| 全域最差（\|q₅\|<1° 腕部奇异邻域） | 1.37 mm —— 该处 q₄/q₆ 自由度简并，由“沿用上一帧”策略引入 |
| 求解失败 | 0 组 |

结论：正解与闭式逆解严格互逆；奇异邻域内固件主动选择连续解而非精确位置，属设计取舍。

### 6.4 笛卡尔直线插补

![直线插补](docs/images/fig4_cartesian_line.png)

末端沿 355 mm 直线运动（姿态锁定），S 型时间律（五次多项式），峰值 555 mm/s；
逐点逆解后正解回代，最大跟踪误差 **3.0×10⁻¹³ mm**，关节角全程未触碰限位。

### 6.5 关节空间五次多项式插补

![关节轨迹](docs/images/fig5_joint_traj.png)

1.2 s 内六关节同步到位，速度/加速度起止为零，无冲击；峰值角速度约 95 °/s。

### 6.6 动力学前馈力矩

![前馈力矩](docs/images/fig6_torque_ff.png)

`Dynamic.cpp` 的重力/科氏前馈模型在 (q₂, q₃) 平面的分布：
τ₂ 在 q₂≈−60° 处换向，τ₃ 随 q₃ 单调增大，τ₅ 量级最小（×10⁻³）。
上排为力矩分布热图，下排为固定 q₃ 的切面曲线 —— 可直接对照实机调参。

### 6.7 奇异位形分析

![可操作度](docs/images/fig7_manipulability.png)

数值雅可比（长度统一到 m）的可操作度 $w=\sqrt{\det(JJ^\top)}$ 与最小奇异值 σ<sub>min</sub>：
- **q₅ = 0** 处的水平暗带 → 腕部奇异，对应固件 `S5_SAFE = 0.01` 判据；
- **q₂ ≈ −132°** 处的竖直暗带 → 肩/肘伸展奇异（手臂完全伸直）。

---

## 七、逆解实现说明

仓库里同时存在两份逆解，关系如下：

| 文件 | 角色 | 说明 |
|---|---|---|
| `pieper_DH.m` | **推导稿** | 用 Robotics Toolbox 的 `Link/SerialLink` 建 7 连杆模型，对**单个给定位姿**跑一遍 Pieper 解耦，最后 `teach` 交互展示；DH 为早期版本（d₄ = 206.5、末端拆成 74 + 160、α₅/α₆ 互换） |
| `ik.cpp` | **定稿（固件在用）** | 在推导稿基础上修正 DH 与腕部表达式，补齐 8 组解、限位、最近解选择、奇异处理，并把 `float` 运算压到 1 ms 周期内 |
| `matlab/pieper_ik.m` | **定稿的函数化复刻** | 与 `ik.cpp` 同一套公式，供仿真脚本批量调用 |

三者的实测差异（`matlab/check_pieper_dh.m`，可自行运行复现）：

| 对照项 | 结果 |
|---|---|
| 同一组 q 下，两套 DH 的末端位置 | 相差 **302 mm**（d₄ 206.5↔226.5 且 α₅/α₆ 互换） |
| 推导稿公式 + 推导稿 DH | 位置闭环 3.5×10⁻¹⁴ mm ✅，姿态误差 **159°** ❌（腕部表达式未闭合） |
| 推导稿公式 + 固件 DH | 位置误差 301 mm ❌（参数不匹配） |
| **定稿公式 + 固件 DH** | 位置 5.7×10⁻¹³ mm ✅，姿态 1.7×10⁻⁶ deg ✅ |

因此仿真与固件统一采用 `ik.cpp` 的定稿公式；`pieper_DH.m` 保留为推导过程记录，
`check_pieper_dh.m` 则把上述差异固化成可复跑的对照实验，避免以后改参数时再踩同一个坑。

---

## 八、编译与烧录

**环境**

- Keil MDK-ARM 5.38 及以上，ARMCLANG（AC6）9，Device Pack `Keil.STM32H7xx_DFP.4.1.3`
- 目标器件 `STM32H723VGTx`，Cortex-M7 + 双精度 FPU，C/C++ 混编（`arm_cortexM7lfdp_math.lib`）

**步骤**

```text
1. 打开 dm02/MDK-ARM/dm02.uvprojx
2. Project → Options → Target：确认 STM32H723VGTx / AC6 / 优化等级 -O0（调试期）
3. Rebuild（F7）→ 0 error / 0 warning
4. ST-Link 连接 → Download（F8）→ 复位运行
5. 设备枚举为 USB CDC 虚拟串口，可用于打印与上位机通信
```

> 仓库只提交源码与工程文件，`dm02/MDK-ARM/dm02/`（.o/.d/.axf/.hex/.map）已在 `.gitignore` 中排除，
> 编译产物请本地生成。

---

## 九、调试指南

**单步验证逆解**：把当前位姿作为目标下发一次，观察关节是否“原地不动”（`arm_control_task_init()` 即此逻辑）。

**触发一次规划运动**（无需改代码）：

```c
// Keil Watch 窗口
debug_target_pos   = {300.0f, 0.0f, 400.0f};   // 目标位置 mm
debug_target_euler = {0.0f, 0.0f, 0.0f};       // 目标姿态（ZYX 欧拉角，rad）
arm_motion_time    = 1.0f;                     // 运动总时间 s
debug_start_flag   = 1;                        // 置 1 触发 arm_plan_case_start()
```

**观察量**：`debug_current_pos[3]` / `debug_current_euler[3]` 为当前末端位姿正解结果，
`arm_plan_active` 指示规划是否在执行。

**力矩前馈**：`motor_dm_data[1].send.T_ff`（J2）、`motor_lz_data[0].send.T_ff`（J3）、
`motor_lz_data[1].send.T_ff`（J5）；Kp/Kd 在 `arm_control_task_T()` 中按关节整定。

**常见异常**

| 现象 | 排查 |
|---|---|
| 电机使能后不动 | 供电 / CAN 终端电阻 / `motor_*_Init()` 里的使能握手（DM 需 `while(Get_Now_Pos()==0)` 循环） |
| 关节抖动 | 前馈符号或 `arm_plus_minus` 与实际装配不符；先关前馈（`T_ff = 0`）单独调位置环 |
| 逆解跳变 | 检查是否进入腕部奇异（q₅≈0）；`S5_SAFE` 过小会导致 q₄ 翻转 |
| 上电即进入保护 | 目标与反馈偏差 > 0.2 rad 触发保护，检查初始关节角是否被限幅截断 |

---

## 十、已知限制与后续计划

- **规划仅有关节空间斜坡**：尚未实现笛卡尔直线 / 圆弧插补（仿真里已验证可行，固件待接入）；
- **前馈只覆盖 J2/J3/J5**：J1/J4/J6 的惯量与摩擦项未建模；
- **无阻抗 / 力控**：当前为纯位置 + 力矩前馈；
- **无奇异回避路径规划**：仅在解算层做奇异物判据；
- **标定**：`arm_Deviation[]` 目前全 0，各关节零位需按实机重新标定；
- 计划：补 Cartesian 插补、加入关节速度/加速度约束、把 `pieper_ik.m` 与 `ik.cpp` 做成同一份参数的回归测试。

---

## 参考

- Pieper, D. L. *The Kinematics of Manipulators Under Computer Control*, 1968 —— 球腕解耦解析解
- Craig, J. J. *Introduction to Robotics: Mechanics and Control* —— 改进 D-H 约定
- 达妙 / 灵足 / 大疆 电机通信协议手册
