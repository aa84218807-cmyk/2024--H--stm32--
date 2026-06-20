# 2024电赛H题 — 智能小车

2024年全国大学生电子设计竞赛 H题（智能小车）完整解决方案。实现第二问（矩形路径）和第三/四问（对角线路径+多圈循环），PB4按键一键切换任务模式。

## 硬件平台

| 组件 | 型号 | 用途 |
|------|------|------|
| 主控 | STM32F103C8T6 (40MHz) | 控制算法 |
| 电机驱动 | TB6612FNG | 双路H桥驱动 |
| IMU | MPU6050 (I2C2) | 6轴姿态 |
| 编码器 | 光电编码器×2 | 左右轮测速 |
| 灰度传感器 | 8路串行模块 | 黑线循迹 |
| OLED | SSD1306 0.96寸 | 状态显示 |
| 串口 | USART2 (PA2/PA3) | 调试输出 |

## 引脚分配

```
STM32F103C8T6 引脚分配图：

        ┌─────────────────────────────┐
        │           STM32F103C8T6     │
        │                             │
  PA0 ──┤ TIM2_CH1   右电机PWM        │──→ TB6612 PWMB
  PA1 ──┤ TIM2_CH2   左电机PWM        │──→ TB6612 PWMA
  PA2 ──┤ USART2_TX  调试串口          │──→ USB转TTL RX
  PA3 ──┤ USART2_RX  调试串口          │──→ USB转TTL TX
  PA6 ──┤ TIM3_CH1   左编码器A         │──→ E1A
  PA7 ──┤ TIM3_CH2   左编码器B         │──→ E1B
  PA8 ──┤ TIM1_CH1   右编码器A         │──→ E2A
  PA9 ──┤ TIM1_CH2   右编码器B         │──→ E2B
        │                             │
  PB0 ──┤ GPIO_IN    灰度数据DAT       │──→ 传感器 DAT
  PB1 ──┤ GPIO_OUT   灰度时钟CLK       │──→ 传感器 CLK
  PB3 ──┤ GPIO_IN    启动按键          │──→ 按键(上拉)
  PB4 ──┤ GPIO_IN    任务切换          │──→ 按键(上拉)
  PB5 ──┤ EXTI       MPU6050中断       │──→ (预留)
  PB6 ──┤ I2C2_SCL   MPU6050时钟       │──→ MPU6050 SCL
  PB7 ──┤ I2C2_SDA   MPU6050数据       │──→ MPU6050 SDA
  PB8 ──┤ GPIO_OUT   OLED时钟          │──→ OLED SCL
  PB9 ──┤ GPIO_IO    OLED数据          │──→ OLED SDA
  PB12──┤ GPIO_OUT   左电机AIN1        │──→ TB6612 AIN1
  PB13──┤ GPIO_OUT   左电机AIN2        │──→ TB6612 AIN2
  PB14──┤ GPIO_OUT   右电机BIN1        │──→ TB6612 BIN1
  PB15──┤ GPIO_OUT   右电机BIN2        │──→ TB6612 BIN2
        │                             │
  PC13──┤ GPIO_OUT   板载LED           │──→ LED
        └─────────────────────────────┘
```

### TB6612FNG 电机驱动接线

| 电机 | IN1 | IN2 | PWM | 动作 |
|------|-----|-----|-----|------|
| 左电机 | PB12 (AIN1) | PB13 (AIN2) | PA1 (TIM2_CH2) | 正转/反转 |
| 右电机 | PB14 (BIN1) | PB15 (BIN2) | PA0 (TIM2_CH1) | 正转/反转 |

| IN1 | IN2 | 电机动作 |
|-----|-----|----------|
| HIGH | LOW | 正转 |
| LOW | HIGH | 反转 |
| HIGH | HIGH | 刹车 |
| LOW | LOW | 滑行 |

### MPU6050 接线

| 信号 | 引脚 | 说明 |
|------|------|------|
| SCL | PB6 | I2C2 时钟 |
| SDA | PB7 | I2C2 数据 |
| AD0 | GND | 地址 0x68 |
| VCC | 3.3V | 供电 |
| GND | GND | 接地 |

### 灰度传感器接线

| 信号 | 引脚 | 说明 |
|------|------|------|
| CLK | PB1 | 串行时钟输出 |
| DAT | PB0 | 串行数据输入 |
| VCC | 5V | 供电 |
| GND | GND | 接地 |

### OLED 接线

| 信号 | 引脚 | 说明 |
|------|------|------|
| SCL | PB8 | 软件I2C时钟 |
| SDA | PB9 | 软件I2C数据 |
| VCC | 3.3V | 供电 |
| GND | GND | 接地 |

## 软件架构

```
软件分层：
┌─────────────────────────────────────────┐
│           main.c (状态机+主循环)         │
├─────────────────────────────────────────┤
│  pid.c    │ motor.c  │ encoder.c        │
│  三级PID  │ 电机驱动 │ 编码器+OLED      │
├─────────────────────────────────────────┤
│  mpu6050.c│ filter.c │ gray_track.c     │
│  IMU驱动  │ 卡尔曼   │ 灰度循迹         │
├─────────────────────────────────────────┤
│  OLED.c   │ hmc5883l.c(已禁用)          │
│  显示驱动 │ 磁力计驱动                   │
├─────────────────────────────────────────┤
│        STM32 HAL (CubeMX生成)           │
└─────────────────────────────────────────┘
```

### 核心模块

| 文件 | 功能 |
|------|------|
| `Core/Src/main.c` | 主程序、六段状态机、初始化 |
| `code/headfile.h` | 统一头文件、赛道参数宏定义 |
| `code/pid.c` | 三级串级PID控制 (角度→角速率→速度) |
| `code/motor.c` | TB6612电机驱动 |
| `code/encoder.c` | 编码器测速、TIM4中断、OLED显示 |
| `code/mpu6050.c` | MPU6050六轴IMU驱动 |
| `code/filter.c` | 卡尔曼滤波、Mahony互补滤波 |
| `code/gray_track.c` | 8路灰度串行读取、PD循迹 |
| `code/OLED.c` | SSD1306 OLED驱动 |

### 三级串级PID

```
角度环 (外环)          角速率环 (内环)          速度环 (执行层)
航向偏差 → P×2.0 → 目标角速率 → P×5.0 → 速度差 → 增量式PID → PWM
(°)                  (°/s)                 (脉冲/10ms)
```

### Gain Scheduling

| 模式 | P | I | D | 用途 |
|------|---|---|---|------|
| 直行 | 0.5 | 0.3 | 0 | 柔和稳速 |
| 弯道 | 3.0 | 10.0 | 0 | 快速响应 |

## 状态机

### 任务二：矩形路径

```
State 0 (等待) → State 1 (A→B直行) → State 2 (B→C弧线) → State 3 (C→D直行) → State 4 (D→A弧线) → State 5 (停车)
```

### 任务三/四：对角线路径

```
State 0 (等待) → State 1 (A→C/B→D对角线) → State 2 (弧线) → State 3 (B→D/A→C对角线) → State 4 (弧线) → 循环/停车
```

**出弯三重保险**：时间锁(0.5s) + 连续丢线(50ms) + 累计转角(150°/122°) 同时满足才出弯。

## 编译与烧录

1. 打开 `MDK-ARM/dianji1.uvprojx`
2. 编译生成 `MDK-ARM/dianji1/dianji1.hex`
3. 连接 ST-Link V2 到 SWD 接口 (PA13/PA14)
4. 点击 Download 烧录

**编译信息**：Flash 21,748 bytes (31%) | RAM 1,952 bytes (30%)

## 调试

- **串口**：USART2 115200bps，printf输出调试信息
- **OLED**：4行实时显示（状态/航向/里程/速度）
- **按键**：PB3启动，PB4切换任务（仅等待状态有效）

## 关键参数

| 参数 | 值 | 说明 |
|------|-----|------|
| `TARGET_DIST_AB` | 5300 脉冲 | A→B直行距离 |
| `TARGET_DIST_DIAG` | 6784 脉冲 | 对角线距离 |
| `DIAG_YAW_AC` | 31.0° | A→C航向角 |
| `ARC_BASE_SPEED` | 18.0 | 弧线速度 |
| `STRAIGHT_BASE_SPEED` | 28.0 | 直行速度 |
| `exit_turn_deg` | 150°/122° | 出弯转角阈值 |

## 文件结构

```
2024电赛H题234题/
├── Core/                    # STM32 HAL框架 (CubeMX生成)
│   ├── Inc/                 # 头文件
│   └── Src/                 # 源文件 (main.c在其中)
├── code/                    # 用户业务代码
│   ├── headfile.h           # 统一头文件
│   ├── pid.h/c              # PID控制
│   ├── motor.h/c            # 电机驱动
│   ├── encoder.h/c          # 编码器
│   ├── mpu6050.h/c          # IMU
│   ├── filter.h/c           # 滤波器
│   ├── gray_track.h/c       # 灰度循迹
│   ├── hmc5883l.h/c         # 磁力计 (已禁用)
│   ├── OLED.h/c             # OLED驱动
│   └── OLED_Font.h          # 字模数据
├── Drivers/                 # ST官方HAL库
├── MDK-ARM/                 # Keil工程文件
├── dianji1.ioc              # CubeMX配置
└── README.md                # 本文档
```

## License

MIT License
