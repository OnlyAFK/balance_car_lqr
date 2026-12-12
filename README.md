# STM32F103 两轮平衡车离散 LQR 控制工程（Simulink MBD + ASW/RTE/BSW）

基于江协科技 STM32F103C8T6 两轮平衡车硬件平台（TB6612FNG + 25GA370 6V620RPM 编码电机 + MPU6050 + NRF24L01），采用 **ASW / RTE / BSW** 分层架构与 **MATLAB R2026a Simulink MBD** 开发离散 LQR 平衡控制。

## 目录结构

```text
lqr_study/
├── docs/
│   └── RTE_Interface_Spec.md   # ASW <-> RTE <-> BSW 完整信号接口表与标定量表
├── mbd/                        # MATLAB R2026a 纯应用层 MBD 工程
│   ├── dd/                     # Simulink Data Dictionary (.sldd) — 全部参数/总线/类型唯一真源
│   ├── model/                  # SWC 控制模型 (ASW_BalCtrl.slx) & MIL 非线性闭环仿真模型
│   ├── scripts/                # 离线脚本（物理建模算 LQR 写 .sldd / 建模型 / MIL 验算 / 一键生成代码）
│   └── codegen/                # 模型生成代码归档目录
└── stm32_fw/                   # Keil MDK 工程（基线：无注释版 09-遥控器控制平衡车+数据回传）
    ├── ASW/                    # 纯 Simulink 模型自动生成的 C99 代码（禁止手动修改）
    ├── RTE/                    # 运行时环境层（Rte_BalCtrl.h/.c），隔离 BSW 与 ASW
    ├── Hardware/               # BSW 外设驱动（Motor, PWM, Encoder, MPU6050, NRF24L01, OLED, Serial...）
    ├── System/                 # BSW 系统节拍（TIM1 1ms 基频 / 200Hz LQR 调度）
    ├── User/                   # BSW 主循环、遥控/蓝牙解析、VOFA+ 上报与中断调度
    └── Project.uvprojx
```

## 已确认实物与控制基准

| 项目 | 参数 | 备注 |
| :--- | :--- | :--- |
| 主控芯片 | STM32F103C8T6 (72 MHz, Cortex-M3 无 FPU) | Keil ARMCC V5 / C99，全单精度 `float` |
| 控制周期 | **200 Hz (`Ts = 0.005 s`)** | `TIM1` 1 ms 硬件中断分频 5 次触发 ASW `step()` |
| 电池供电 | 2S 18650 串联（标称 7.4~7.8 V，满电 8.4 V） | 无板载电压/电流采样 |
| 电机与驱动 | TB6612FNG (20 kHz PWM) + 6V 620RPM 有刷减速电机 | $N_{\text{gear}} = 2783/300 \approx 9.2767$，编码器 408.1733 CPR/轮圈 |
| 轮子半径 $R$ | **0.02815 m**（实测外径 56.3 mm） | |
| 车身尺寸 $H \times W$ | **0.130 m × 0.06173 m** | |
| 质心到轮轴高 $l$ | **~0.022 m**（粗测 22 mm） | 电机位于轴心附近，重心偏低 |
| 遥控器 | 原厂出厂固件（`00-遥控器测试程序` 协议） | 100 ms 周期，带 0.5 s 无线断联归零保护 |

## 分层设计原则

1. **ASW（纯软件无硬件依赖）**：100% 由 `ASW_BalCtrl.slx` + `.sldd` 生成，不含任何 STM32 外设寄存器或 `.m` 运行期依赖。
2. **RTE（契约层）**：统一维护 ASW 输入/输出数据结构与读写接口，BSW 与 ASW 之间禁止跨层直接访问全局变量。
3. **BSW（硬件抽象层）**：负责传感器读取、单位/极性归一化、PWM 输出、遥控/蓝牙通信、OLED 显示与 VOFA+ 波形发送。
