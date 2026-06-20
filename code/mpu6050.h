#ifndef __MPU6050_H__
#define __MPU6050_H__

#include "main.h"
#include "math.h"

/* 
 * 【当前选择】：0x68 << 1
 *   - MPU6050 的 7 位 I2C 地址在 AD0 引脚接地时为 0x68。由于 STM32 HAL 库的 
 *     HAL_I2C_Transmit/Receive 函数内部使用的是 8 位设备地址（前 7 位为地址，最后 1 位为读写位），
 *     所以这里必须左移 1 位，变成 0xD0 才能正常通信。
 * 【如果改写成别的值】：
 *   - 如果在硬件上把 MPU6050 的 AD0 引脚接到了 VCC(3.3V)，那么它的 7 位地址会变成 0x69。
 *     此时这里必须改写为 (0x69 << 1)，否则单片机在总线上寻址会直接超时（NACK），导致初始化失败。
 */
#define MPU6050_ADDR        (0x68 << 1)   //•AD0 接地：0x68  AD0 接电源：0x69

#define SMPLRT_DIV          0x19
#define CONFIG              0x1A
#define GYRO_CONFIG         0x1B
#define ACCEL_CONFIG        0x1C

#define ACCEL_XOUT_H        0x3B
#define ACCEL_XOUT_L        0x3C
#define ACCEL_YOUT_H        0x3D
#define ACCEL_YOUT_L        0x3E
#define ACCEL_ZOUT_H        0x3F
#define ACCEL_ZOUT_L        0x40

#define TEMP_OUT_H          0x41
#define TEMP_OUT_L          0x42

#define GYRO_XOUT_H         0x43
#define GYRO_XOUT_L         0x44
#define GYRO_YOUT_H         0x45
#define GYRO_YOUT_L         0x46
#define GYRO_ZOUT_H         0x47
#define GYRO_ZOUT_L         0x48

#define INT_ENABLE          0x38
#define PWR_MGMT_1          0x6B
#define PWR_MGMT_2          0x6C
#define WHO_AM_I            0x75

/*
 * 【旁路模式关键寄存器说明】：
 *   这两个寄存器配合，是在 .c 文件中打通 HMC5883L 通道的绝对核心。
 *   - USER_CTRL (0x6A): 用于控制 MPU6050 自身的内部总线。在连接外部磁力计并使用旁路时，
 *     必须保持该寄存器的第 5 位（I2C_MST_EN）为 0，即关闭 MPU6050 的主控模式。如果错写成开启，
 *     MPU6050 会和单片机抢夺辅助总线的控制权，导致磁力计直接失联。
 *   - INT_PIN_CFG (0x37): 引脚配置寄存器。在 .c 文件的初始化中，必须向它写入 0x02（将第 2 位 
 *     BYPASS_EN 置 1）。这就像合上了电子开关，让单片机的 I2C 信号可以直接穿透 MPU6050，
 *     从而在总线上直接读写 HMC5883L。如果错写成 0x00，旁路断开，磁力计将无法被单片机寻址。
 */
#define USER_CTRL    0x6A
#define INT_PIN_CFG  0x37

/*
 * 【当前选择】：0x09
 *   - 这是采样率分频值（Sample Rate Divider）。由于下方 CONFIG 选了 0x03，此时陀螺仪的内部
 *     基准输出频率被固定在 1kHz（1000Hz）。
 *   - 实际数据输出率计算公式为：$Sample\ Rate = \frac{1kHz}{1 + MPU6050\_SMPLRT\_DIV\_VALUE}$
 *   - 代入计算：$1000 / (1 + 9) = 100\text{Hz}$。这意味着 MPU6050 每秒向数据寄存器刷新 100 次新数据，
 *     即每 10ms 更新一帧姿态。
 * 【如果改写成别的值】：
 *   - 如果改写成 0x00：分频为 0，输出频率暴增到 1000Hz（每 1ms 刷新一次）。如果单片机在 while(1) 
 *     里高频读取它，会疯狂抢占 I2C 总线带宽，导致 CPU 开销过大，影响寻迹小车其他定时任务（如 PWM、编码器测速）。
 *   - 如果改写成 0x13（十进制 19）：输出频率降低到 50Hz（每 20ms 刷新一次）。对于动态行驶的线控寻迹车来说，
 *     20ms 的数据更新太慢了，会导致 PID 控制器拿到的角度存在严重滞后，小车极易在赛道上剧烈抖动、画龙甚至冲出轨道。
 */
#define MPU6050_SMPLRT_DIV_VALUE 0x09

/*
 * 【当前选择】：0x03
 *   - 这是数字低通滤波器（DLPF）的配置值。写入 0x03 代表选择“3号滤波档位”。
 *   - 在该档位下：陀螺仪内部硬件低通滤波带宽被限制在 42Hz（延迟 4.8ms），加速度计带宽限制在 44Hz（延迟 4.8ms）。
 *     同时，它将陀螺仪的时钟基准锁定为 1kHz，直接决定了上方分频公式的分子。
 * 【如果改写成别的值】：
 *   - 如果改写成 0x00：关闭数字低通滤波器，陀螺仪带宽飙升至 256Hz。虽然延迟降到了接近 0，但小车电机的机械震动、
 *     齿轮咬合产生的毛刺噪声会毫无保留地混入原始数据。读出来的加速度和角速度波形会布满密密麻麻的尖峰，
 *     这会导致你的卡尔曼滤波（Kalman）为了追踪这些噪声而剧烈波动，根本无法算出稳定的车体姿态。
 *   - 如果改写成 0x06：开启最大硬件滤波。带宽被死死压制在 5Hz。虽然读出来的数据异常平滑、漂亮，几乎没有任何震动毛刺，
 *     但是它引入了高达 18.6ms 的硬件数据延迟！这意味着你拿到的角度是小车近 20ms 之前的状态，控制严重滞后，
 *     小车为了纠偏会过度转向，引发控制系统震荡。
 */
#define MPU6050_CONFIG_VALUE 0x03

extern int16_t ax, ay, az, gx, gy, gz;
extern float roll_gyro, pitch_gyro, yaw_gyro;
extern float roll_acc, pitch_acc, yaw_acc;
extern float roll_Kalman, pitch_Kalman, yaw_Kalman;
extern float gyro_zero_z;

HAL_StatusTypeDef MPU6050_Write(uint8_t addr, uint8_t dat);
HAL_StatusTypeDef MPU6050_Read(uint8_t addr, uint8_t *dat);
HAL_StatusTypeDef MPU6050_ReadBytes(uint8_t addr, uint8_t *buf, uint16_t len);

HAL_StatusTypeDef MPU6050_Init(void);
HAL_StatusTypeDef MPU6050_GetData(void);
void calibrate_gyro(void);

#endif