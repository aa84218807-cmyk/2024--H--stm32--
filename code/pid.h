#ifndef __PID_H_
#define __PID_H_

#include "headfile.h"

// ⚠️ 结合咱们的硬件环境定义的宏
#define MAX_DUTY 1000  // 占空比极限，对应你 TIM2 的 ARR=1000
#define MAX_IOUT 500   // 积分限幅值，防止位置式PID发生“积分风饱和”

enum
{
    POSITION_PID = 0,  // 位置式
    DELTA_PID,         // 增量式
};

// 驱动模式：直行 / 弯道，不同模式用不同速度环参数
enum
{
    DRIVE_MODE_STRAIGHT = 0,  // 直行：柔和速度环
    DRIVE_MODE_CURVE,         // 弯道：暴躁速度环（灰度循迹用）
};

typedef struct
{
    float target;      // 目标速度 (比如 60 脉冲/10ms)
    float now;         // 当前速度 (10ms内读到的脉冲数)
    float error[3];    // 误差历史：[0]当前, [1]上次, [2]上上次
    
    float p, i, d;     // PID 参数
    
    float pout, dout, iout; // 内部计算过程量（方便调试）
    float out;         // 最终输出给电机的 PWM 值 (-1000 到 1000)
    
    uint8_t pid_mode;  // 运行模式：POSITION_PID 或 DELTA_PID
} pid_t;

// 函数声明
void pid_control();
void PID_Init(pid_t *pid, uint32_t mode, float p, float i, float d);
void pid_cal(pid_t *pid);
void pid_control();
void Set_Car_Speed(float speed_L, float speed_R);
void pidout_limit(pid_t*pid);
extern pid_t motorA;
extern pid_t motorB;
extern pid_t angle;
extern pid_t gyro_rate;   // ★ 陀螺仪角速率环（内环）
extern float yaw_rate;    // ★ 陀螺仪 Z 轴瞬时角速率（°/s）
extern uint8_t send_buf[8];
extern uint8_t drive_mode;

void PID_Set_Drive_Mode(uint8_t mode);
void speed_loop_execute(void);
#endif