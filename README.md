# 36HM1503A4 步进电机 + BMI270 陀螺仪一体驱动板

基于 **STM32F103C8T6 + TMC2209 + BMI270** 的一体式静音步进电机驱动模组：Type-C 5V 供电一线通（板载升压 12V 驱动电机 + CH340N 串口调试），可根据陀螺仪左右倾角（Roll / Pitch / Yaw）平滑、静音地实时控制步进电机步数。

![整机实物联调](Hardware/real_system_rig.jpg)
![焊接实物近景](Hardware/real_pcb_closeup.jpg)
![PCB 3D 预览](Hardware/pcb_3d_preview.jpg)

---

## 一、适配步进电机型号与参数

- **电机型号**：**`36HM1503A4`（新款）** —— 36mm 圆形超薄两相四线混合式步进电机（NEMA 14 级）

| 参数项 | 规格数值 |
| :--- | :--- |
| 步距角（Step Angle） | `0.9° / STEP`（整步 400 步/圈，16 细分下 6400 步/圈 = `0.05625°/步`） |
| 额定相电流（Current） | `0.4 A / PHASE` |
| 相电阻（Resistance） | `10.5 Ω / PHASE` |
| 相电感（Inductance） | `10.4 mH / PHASE` |
| 额定相电压（Rated Voltage） | `4.2 V`（恒流斩波驱动推荐母线电压 `12V`） |
| 静力矩 / 定位力矩 | `9 N·cm` / `1.1 N·cm` |
| 机身长度 / 重量 | `21 mm` / `93 g` |
| 输出轴尺寸 | `Ø5 mm`（D 型扁轴 `4.5 ± 0.1 mm`） |

![36HM1503A4 电机实拍](Hardware/motor_36HM1503A4_photo.jpg)
![36HM1503A4 电气规格表](Hardware/motor_36HM1503A4_spec.jpg)

> **实测接线提醒**：不同批次 36 电机四根线色配对可能与旧规格书略有差异（常见 `黑+绿 / 红+蓝` 或 `黑+红 / 绿+蓝`）。如果通电后电机只在原位嗡嗡颤抖不转圈，说明 A/B 两相接交叉，**断电后对调端子中间两根线（`B+` 与 `A-`）** 即可正常转动；若需反转方向，只需对调同一相两根线（`A+`/`A-` 或 `B+`/`B-`）或在串口发送 `i`。

---

## 二、硬件电路设计

- **最终立创 EDA 原理图 PDF**：[Hardware/schematic_final.pdf](Hardware/schematic_final.pdf)
- **交互式原理图与外围 BOM（浏览器打开）**：[Hardware/schematic_interactive.html](Hardware/schematic_interactive.html)

### 核心芯片与供电架构

| 模块 | 器件型号 | 核心说明 |
| :--- | :--- | :--- |
| **USB 输入** | `TYPE-C 16P` (`LAIL-TYPE-C-16PIN-08-WT`) | 5V 供电 + USB 数据（`CC1/CC2` 独立 `5.1kΩ` 下拉，`DP1/DP2`、`DN1/DN2` 并联盲插） |
| **12V 升压** | `MT3608` (SOT-23-6) | 5V → **12.36V**（`L1=10µH ≥3A`，`D1=SS34`，`R3=100kΩ / R4=5.1kΩ`，`D2=SMAJ15A` TVS） |
| **3.3V 低噪稳压** | `ME6211C33M5G` (SOT-23-5) | 5V → **3.3V** 低噪声 LDO，独立供 STM32、BMI270 与 CH340N |
| **静音步进驱动** | `TMC2209-LA-T` (QFN-28) | StealthChop2 静音 16 细分（256 插值），`0.22Ω` 采样电阻，`VREF=1.03V (2.2k/1k)` 硬件锁死 `0.39A` 防烧电机；UART2 软件配 `0.36A` 运行 / `0.15A` 待机 |
| **6 轴陀螺仪** | `BMI270` (LGA-14) | 4 线高速 SPI1（4.5 MHz），开机自动加载博世官方 8192 字节配置文件，200 Hz 互补滤波 |
| **主控 MCU** | `STM32F103C8T6` (LQFP-48) | 8 MHz 外部晶振倍频至 72 MHz（带 HSI 自动兜底），20 kHz TIM3 定时器平滑加减速脉冲 |
| **USB 转串口** | `CH340N` (SOP-8) | 内置晶振，3.3V 同电平供电，直接经 Type-C 输出实时姿态与诊断日志（`115200 8N1`） |

### 主控引脚分配（STM32F103C8T6）

| 引脚 | 网络名 | 功能说明 |
| :--- | :--- | :--- |
| `PA0` | `TMC_STEP` | TMC2209 步进脉冲（TIM3 20 kHz 中断平滑发波） |
| `PA1` | `TMC_DIR` | TMC2209 方向控制 |
| `PA2` / `PA3` | `TMC_UART_TX` / `RX` | USART2 单线半双工串口（`TX` 串 `1kΩ` 接 `PDN_UART`） |
| `PB0` / `PB1` | `TMC_ENN` / `TMC_DIAG` | 使能控制（低有效，`10kΩ` 上拉）/ 堵转检测 |
| `PA4` ~ `PA7` | `IMU_CS/SCK/MISO/MOSI` | SPI1 连接 BMI270（`CSB` 上拉 `10kΩ`） |
| `PB10` | `IMU_INT1` | BMI270 数据中断输入 |
| `PA9` / `PA10` | `TX1` / `RX1` | USART1 交叉对接 CH340N（`115200 8N1`） |
| `PA13` / `PA14` | `SWDIO` / `SWCLK` | `H1` 4P ST-Link 烧录调试口 |

---

## 三、工程目录结构

```text
.
├── Hardware/                       # 原理图 PDF、3D 渲染图、交互式原理图、电机规格与实拍
├── Drivers/
│   ├── CMSIS/                      # STM32F10x 寄存器头文件与启动文件
│   └── BMI270/                     # BMI270 4 线 SPI 驱动 + 博世官方 8KB 配置文件
├── User/
│   ├── main.c                      # 主程序：200Hz 姿态融合 + 角度跟随 + 串口命令
│   ├── bsp_tmc2209.c / .h          # TMC2209 UART2 配置、寄存器自检与平滑加减速引擎
│   ├── bsp_spi1.c / .h             # SPI1 驱动
│   ├── bsp_usart1.c / .h           # USART1 与 printf 重定向
│   └── bsp_time.c / .h             # 72MHz 时钟配置与 SysTick 毫秒定时
├── Output/
│   ├── stepper_imu_f103.hex        # 已编译好的可直接烧录固件
│   └── stepper_imu_f103.bin
├── tools/
│   ├── imu_monitor.py              # 零依赖 Python 实时上位机服务（自动识别 CH340 端口）
│   ├── index.html                  # 3D 板卡姿态 + 虚拟步进表盘 + 实时示波器网页界面
│   └── 启动实时上位机.bat           # Windows 一键启动上位机
└── build.bat                       # Keil ARMCC 一键编译脚本
```

---

## 四、编译、烧录与调试使用

1. **烧录固件**：用 ST-Link 接板子顶部 `H1`（`SWC / SWD / GND`），直接烧录 `Output/stepper_imu_f103.hex`，烧完拔掉 ST-Link 并重插 Type-C 供电（带电机负载建议使用 5V/2A 电源或 USB 3.0 接口）。
   - **默认角度限幅**：`±15°`（1:1 跟随，`ANGLE_LIMIT_DEG = 15.0f`），板子左右倾斜超过 `±15°` 后电机稳稳保持在 `±15°`（`±267` 微步）不再继续转动，回到 `±15°` 内恢复实时跟随。
2. **重新编译**：修改 `User/` 下源码后，双击 `build.bat` 即可重新生成 `.hex` 与 `.bin`。
3. **串口实时指令（`115200 8N1`，也可直接在上位机点按钮）**：
   - `s`：**飞控式一键标零并保存到 Flash**（静止 0.5 秒平均采样，将当前姿态永久写入芯片 Flash 设为 `0°`，断电不丢失！）
   - `z`：临时把当前姿态与步数归零
   - `c`：静止 0.5 秒重新校准陀螺仪零偏（仅内存生效）
   - `1` / `2` / `3`：切换跟随轴为 **Roll（左右倾角，默认）** / **Pitch（前后倾角）** / **Yaw（水平转向）**（自动存 Flash）
   - `i`：翻转电机正反转方向（自动存 Flash）
   - `e`：使能 / 释放电机
   - `d`：读取并打印 TMC2209 内部诊断寄存器（`IOIN / GSTAT / DRV_STATUS`）
   - `t`：执行 `STEP` 引脚 `+15° → -15° → 0°` 自检测试
   - `v`：执行 TMC2209 内部 `VACTUAL` 慢速正反转测试
   - `m`：切换 `StealthChop2`（静音） / `SpreadCycle`（高启动力矩）模式
4. **实时 3D 上位机**：插上 Type-C 后双击 `tools/启动实时上位机.bat`，自动打开浏览器 `http://127.0.0.1:8765` 查看实时 3D 姿态、波形与电机步数映射。
