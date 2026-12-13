# ASW ↔ RTE ↔ BSW 接口规范（RTE_Interface_Spec）

- **架构层级**：`BSW (STM32F103 硬件驱动与调度)` ↔ `RTE (Rte_BalCtrl)` ↔ `ASW (Simulink SWC: ASW_BalCtrl)`
- **调度周期**：`Ts = 0.005 s`（200 Hz 固定步长离散执行）
- **数据类型约定**：全链路单精度 `float` (`single`) 与无符号整数 `uint8_t` (`uint8`)，禁止 `double` 与动态内存分配。

---

## 1. 坐标系与正方向统一约定（BSW 负责在写入 RTE 前完成极性归一化）

| 物理量 | 正方向定义 | 单位 |
| :--- | :--- | :--- |
| 车轮位移 / 线速度 (`x`, `dx`) | 车轮向前滚动 | `m`, `m/s` |
| 车身俯仰角 / 角速度 (`pitch`, `pitch_rate`) | 车身向前倾（朝 `+x` 方向倒） | `rad`, `rad/s` |
| 偏航角 / 偏航角速度 (`yaw`, `yaw_rate`) | 俯视逆时针左转 | `rad`, `rad/s` |
| 相对编码器增量 (`enc_delta_l`, `enc_delta_r`) | 相对车身向前转动（轮锁死、车身前倾时为负） | `rad` (单步增量) |
| 电机占空比指令 (`duty_l`, `duty_r`) | 驱动对应车轮朝车头前进方向旋转 | 无量纲 `[-1.0, +1.0]` |

---

## 2. ASW 输入接口表（BSW 写入 → RTE → ASW 读取）

对应 Simulink Input Bus：`BalCtrl_In_Bus`

| 序号 | 信号名 | 类型 | 单位 | 范围 | 提供方 (BSW) | 说明 |
| :---: | :--- | :---: | :---: | :---: | :--- | :--- |
| 1 | `pitch_rad` | `float` | `rad` | `[-π, +π]` | BSW IMU 滤波 | 互补滤波后车身俯仰角（未减 `P_ThetaZeroRad`），前倾为正 |
| 2 | `pitch_rate_rads` | `float` | `rad/s` | `[-10, +10]` | BSW MPU6050 | **原始去零偏陀螺仪俯仰角速度**（禁止角度差分），前倾为正 |
| 3 | `yaw_rate_rads` | `float` | `rad/s` | `[-10, +10]` | BSW MPU6050 | 原始去零偏陀螺仪 Z 轴角速度，俯视逆时针左转为正 |
| 4 | `enc_delta_l_rad` | `float` | `rad` | `[-2, +2]` | BSW TIM3 | 本 5 ms 周期内左轮相对车身转角增量 `Δcnt_L * 2π / 408.1733` |
| 5 | `enc_delta_r_rad` | `float` | `rad` | `[-2, +2]` | BSW TIM4 | 本 5 ms 周期内右轮相对车身转角增量 `Δcnt_R * 2π / 408.1733` |
| 6 | `v_ref_mps` | `float` | `m/s` | `[-0.8, +0.8]` | BSW 遥控/蓝牙 | 目标前进线速度（失联超 0.5 s 由 BSW 自动归零） |
| 7 | `yaw_rate_ref_rads` | `float` | `rad/s` | `[-4.0, +4.0]` | BSW 遥控/蓝牙 | 目标左转角速度（`+` 左转，`-` 右转；失联自动归零） |
| 8 | `enable_cmd` | `uint8_t` | enum | `0 / 1` | BSW 按键/遥控 | `0`=失能/复位（清除 `FALLEN` 锁存），`1`=请求使能平衡 |
| 9 | `theta_zero_offset_rad` | `float` | `rad` | `[-0.2, +0.2]` | BSW 调参/Flash | 运行期在线微调的机械零点偏置附加量（与 `.sldd` 默认值叠加） |

---

## 3. ASW 输出接口表（ASW 写入 → RTE → BSW 读取）

对应 Simulink Output Bus：`BalCtrl_Out_Bus`

| 序号 | 信号名 | 类型 | 单位 | 范围 | 消费方 (BSW) | 说明 |
| :---: | :--- | :---: | :---: | :---: | :--- | :--- |
| 1 | `duty_l` | `float` | - | `[-1.0, +1.0]` | BSW Motor/PWM | 左轮归一化占空比（已含限幅与平滑死区补偿，`motor_enable=0` 时恒为 0） |
| 2 | `duty_r` | `float` | - | `[-1.0, +1.0]` | BSW Motor/PWM | 右轮归一化占空比（已含限幅与平滑死区补偿，`motor_enable=0` 时恒为 0） |
| 3 | `motor_enable` | `uint8_t` | bool | `0 / 1` | BSW Motor/LED | `1`=允许输出 PWM（仅 `BALANCING` 状态为 1）；`0`=强制切断电机输出 |
| 4 | `bal_state` | `uint8_t` | enum | `0 / 1 / 2` | BSW OLED/串口 | 状态机：`0=IDLE`，`1=BALANCING`，`2=FALLEN` |
| 5 | `dbg_theta_rad` | `float` | `rad` | `[-π, +π]` | BSW VOFA+/OLED | 去机械零点后的当前俯仰角 `theta` |
| 6 | `dbg_dtheta_rads` | `float` | `rad/s` | `[-10, +10]` | BSW VOFA+ | 当前陀螺仪俯仰角速度 `dtheta` |
| 7 | `dbg_x_m` | `float` | `m` | - | BSW VOFA+ | 运动学还原后的车轮绝对位移 `x = R * (phi_enc + theta)` |
| 8 | `dbg_dx_mps` | `float` | `m/s` | - | BSW VOFA+ | 25 ms 同步滑窗还原后的车轮绝对速度 `dx` |
| 9 | `dbg_ex_m` | `float` | `m` | `[-ExMax, +ExMax]` | BSW VOFA+ | 限幅后的位置误差 `e_x = clamp(x - x_ref)` |
| 10 | `dbg_yaw_rad` | `float` | `rad` | - | BSW VOFA+ | 积分偏航角 `yaw`（进入 `BALANCING` 时清零对齐） |
| 11 | `dbg_u_bal_duty` | `float` | - | `[-1.0, +1.0]` | BSW VOFA+ | LQR 平衡控制占空比输出（未叠转向与死区） |
| 12 | `dbg_u_yaw_duty` | `float` | - | `[-YawMax, +YawMax]` | BSW VOFA+ | Yaw PD 转向差速占空比输出（已单独限幅） |

---

## 4. ASW 标定量表（全部存放于 `mbd/dd/BalCtrl_DD.sldd`）

| 参数名 | 类型 | 默认初值（示例） | 单位 | 说明 |
| :--- | :---: | :---: | :---: | :--- |
| `P_Ts` | `single` | `0.005f` | `s` | 离散控制步长（200 Hz） |
| `P_R_Wheel` | `single` | `0.02815f` | `m` | 实测车轮半径（56.3 mm / 2） |
| `P_K_Lqr` | `single[4]` | 离线 `dlqr` 写入 | 见注释 | `[k_x(1/m), k_dx(s/m), k_theta(1/rad), k_dtheta(s/rad)]`，全负 |
| `P_ThetaZeroRad` | `single` | `0.0f` | `rad` | 默认机械重心零点偏置 |
| `P_ExMaxM` | `single` | `0.25f` | `m` | 位置误差限幅与反扣防积分饱和阈值 |
| `P_StartAngleRad` | `single` | `0.1745f` (10°) | `rad` | `IDLE → BALANCING` 软启动倾角门槛 |
| `P_FallAngleRad` | `single` | `0.6632f` (38°) | `rad` | `BALANCING → FALLEN` 倒地断电阈值 |
| `P_KpYaw` | `single` | `0.15f` | `1/rad` | 转向航向比例增益 |
| `P_KdYaw` | `single` | `0.08f` | `s/rad` | 转向角速度阻尼增益 |
| `P_YawDutyMax` | `single` | `0.25f` | - | 转向占空比独立限幅（保留直立裕量） |
| `P_DutyMax` | `single` | `0.60f` | - | 单轮总占空比限幅（首飞保守 0.60，稳后可放至 0.95） |
| `P_DeadzoneDuty` | `single` | `0.015f` | - | 温和静摩擦死区补偿幅值（最大过零斜率仅 1.43×） |
| `P_DeadzoneBand` | `single` | `0.035f` | - | 宽过渡带宽度（防死区斜率过高起振） |
| `P_VrefAccelMax` | `single` | `0.45f` | `m/s²` | 遥控前进速度斜坡限幅（平滑起步防掀翻） |
| `P_YawAccelMax` | `single` | `3.0f` | `rad/s²` | 遥控转向角速度斜坡限幅 |
| `P_EdxMaxMps` | `single` | `0.20f` | `m/s` | 速度误差限幅（等价封顶加速最大前倾角） |
| `P_TestPitchOnly` | `uint8` | `0` | bool | `1`=临时屏蔽 `k_x, k_dx`，仅测直立环方向与手感 |

---

## 5. RTE 函数接口契约（`stm32_fw/RTE/Rte_BalCtrl.h`）

BSW 与 ASW 之间仅通过以下标准 RTE API 交互：
- `void Rte_BalCtrl_Init(void);` — 初始化 RTE 缓冲区并调用 ASW 初始化函数
- `void Rte_Write_BalCtrl_In(const Rte_BalCtrl_In_t *in);` — BSW 在 200 Hz 周期头部写入传感器与遥控输入
- `void Rte_BalCtrl_Step_5ms(void);` — RTE 将输入喂给 ASW、触发一次 5 ms 步进并锁存输出
- `void Rte_Read_BalCtrl_Out(Rte_BalCtrl_Out_t *out);` — BSW 读取占空比、状态机与调试观测量
- `void Rte_Read_BalCtrl_Diag(Rte_BalCtrl_Diag_t *diag);` — 主循环（OLED/VOFA+/蓝牙/NRF 回传）无锁快照读取观测量
