#include "pid.h"
pid_t motorA;
pid_t motorB;
pid_t angle;
pid_t gyro_rate;          // ★ 陀螺仪角速率环（内环）
float yaw_rate;           // ★ 陀螺仪 Z 轴瞬时角速率（°/s）
// 定义一个 6 字节的数组作为"快递盒"
 uint8_t send_buf[8];
extern float target_yaw;
extern float yaw_Kalman;
extern float base_speed;
extern int16_t gz;          // MPU6050 陀螺仪 Z 轴原始值
extern float gyro_zero_z;   // 陀螺仪 Z 轴零偏
// 💡 增加了一个初始化函数，方便你在 main 函数里一句代码搞定配置
void datavision_send(void)
{
    // 这里不需要再定义数组了，直接装箱
    send_buf[0] = 0x03;
    send_buf[1] = 0xFC;
    send_buf[2] = (uint8_t)motorA.target;
    send_buf[3] = (uint8_t)motorA.now;
	send_buf[4] = (uint8_t)motorB.target;
    send_buf[5] = (uint8_t)motorB.now;
    send_buf[6] = 0xFC;
    send_buf[7] = 0x03;

    if(huart2.gState == HAL_UART_STATE_READY) 
    {
        HAL_UART_Transmit_IT(&huart2, send_buf, 8);
    }
}
void pidout_limit(pid_t*pid)
{
	 if(pid->out >= MAX_DUTY)    
        pid->out = MAX_DUTY;
    if(pid->out <= -MAX_DUTY)   // 以前这里是 0，现在改成 -MAX_DUTY
        pid->out = -MAX_DUTY;
}
void PID_Init(pid_t *pid, uint32_t mode, float p, float i, float d)
{
    pid->pid_mode = mode;
    pid->p = p;
    pid->i = i;
    pid->d = d;
    // ★ 全字段清零：防止增量式 PID 在垃圾值上累加，也保证 Gain Scheduling 切换安全
    pid->target = 0;
    pid->now    = 0;
    pid->out    = 0;
    pid->iout   = 0;
    pid->pout   = 0;
    pid->dout   = 0;
    pid->error[0] = 0;
    pid->error[1] = 0;
    pid->error[2] = 0;
}

// ★ Gain Scheduling：根据驱动模式切换速度环参数
uint8_t drive_mode = DRIVE_MODE_STRAIGHT;  // 默认直行模式

void PID_Set_Drive_Mode(uint8_t mode)
{
    drive_mode = mode;
    if (mode == DRIVE_MODE_STRAIGHT) {
        // 直行：柔和速度环，只作为基础稳速底座，不抢角度环的纠偏
        PID_Init(&motorA, DELTA_PID, 0.5f, 0.3f, 0.0f);
        PID_Init(&motorB, DELTA_PID, 0.5f, 0.3f, 0.0f);
    } else { // DRIVE_MODE_CURVE
        // 弯道：暴躁速度环，灰度循迹时提供强力抓地
        PID_Init(&motorA, DELTA_PID, 3.0f, 10.0f, 0.0f);
        PID_Init(&motorB, DELTA_PID, 3.0f, 10.0f, 0.0f);
    }
}

// 在 pid.c 中新增这个函数
void Set_Car_Speed(float speed_L, float speed_R)
{
    // 简单的赋值，更新 PID 结构体里的期望值
    motorA.target = speed_L;
    motorB.target = speed_R;
}
void pid_control()
{
    // ====== 第1级：角度环（外环）P-only ======
    // 输入：航向偏差（°）→ 输出：目标角速率（°/s）
    angle.target = target_yaw;
    angle.now = yaw_Kalman;

    float angle_err = angle.target - angle.now;
    while(angle_err > 180.0f)  angle_err -= 360.0f;
    while(angle_err < -180.0f) angle_err += 360.0f;
    angle.error[0] = angle_err;

    angle.pout = angle.p * angle.error[0];
    angle.out  = angle.pout;  // P-only

    // 目标角速率限幅 ±30 °/s
    if(angle.out > 30.0f)  angle.out = 30.0f;
    if(angle.out < -30.0f) angle.out = -30.0f;

    // ====== 第2级：陀螺仪角速率环（内环）P-only ★ 新增 ======
    // 输入：目标角速率 vs 实际角速率（°/s）→ 输出：速度差（脉冲/10ms）
    // ★ 陀螺仪 Z 轴右手定则：CCW=正；航向罗盘惯例：CW=正 → 取反统一为 CW=正
    yaw_rate = -((float)gz - gyro_zero_z) / 13.667f;  // ★ 16.4÷(180/150) 比例校正

    gyro_rate.target = angle.out;
    gyro_rate.now    = yaw_rate;
    gyro_rate.error[0] = gyro_rate.target - gyro_rate.now;

    gyro_rate.pout = gyro_rate.p * gyro_rate.error[0];
    gyro_rate.out  = gyro_rate.pout;  // P-only

    // 速度差限幅 ±15（base_speed=15，15+15=30 / 15-15=0 已经够极限了）
    if(gyro_rate.out > 25.0f)  gyro_rate.out = 25.0f;
    if(gyro_rate.out < -25.0f) gyro_rate.out = -25.0f;

    Set_Car_Speed(base_speed + gyro_rate.out, base_speed - gyro_rate.out);

    // ====== 第3级：速度环（增量式 PID）====== 不变
    speed_loop_execute();
}

/**
 * @brief  执行速度环 + 电机输出（供弧线循迹复用）
 *         假设 motorA.target / motorB.target 已由调用者设置好
 */
void speed_loop_execute(void)
{
    motorA.now = speed_now_left;
    motorB.now = speed_now_right;
    pid_cal(&motorA);
    pid_cal(&motorB);
    pidout_limit(&motorA);
    pidout_limit(&motorB);
    Motor_Left((int)motorA.out);
    Motor_Right((int)motorB.out);
}



void pid_cal(pid_t *pid)
{
    // 1. 计算当前偏差 (目标 - 实际)
    pid->error[0] = pid->target - pid->now;

    // 2. 核心计算
    if(pid->pid_mode == DELTA_PID)  // 【增量式】
    {
        pid->pout = pid->p * (pid->error[0] - pid->error[1]);
        pid->iout = pid->i * pid->error[0];
        pid->dout = pid->d * (pid->error[0] - 2 * pid->error[1] + pid->error[2]);
        
        // 增量式是累加到原有的 out 上
        pid->out += pid->pout + pid->iout + pid->dout; 
    }
    else if(pid->pid_mode == POSITION_PID)  // 【位置式】
    {
        pid->pout = pid->p * pid->error[0];
        
        // 位置式的 i 是一直累加的
        pid->iout += pid->i * pid->error[0];
        
        // ⚠️ 极其关键的手术：积分抗饱和限幅！
        if(pid->iout > MAX_IOUT)  pid->iout = MAX_IOUT;
        if(pid->iout < -MAX_IOUT) pid->iout = -MAX_IOUT;
        
        pid->dout = pid->d * (pid->error[0] - pid->error[1]);
        
        // 位置式是直接算出绝对值
        pid->out = pid->pout + pid->iout + pid->dout;
    }

    // 3. 记录前两次偏差，给下一次 10ms 准备
    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];

    // 4. ⚠️ 极其关键的手术：双向输出限幅！(支持刹车和倒车)
//    if(pid->out >= MAX_DUTY)    
//        pid->out = MAX_DUTY;
//    if(pid->out <= -MAX_DUTY)   // 以前这里是 0，现在改成 -MAX_DUTY
//        pid->out = -MAX_DUTY;
}
