#include "headfile.h"
// 参数直接传入带有正负号的 PWM 值（范围 -100 到 100）
void Motor_Left(int pwm) 
{
    // 1. 绝对的满幅限制（保护硬件）
    if (pwm > 1000)  pwm = 1000;
    if (pwm < -1000) pwm = -1000;

    // 2. 解析正负号，自动分配方向和绝对值
    if (pwm >= 0) 
    {
        // 正转
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
        TIM2->CCR2 = pwm; // 正数直接给
    }
    else 
    {
        // 反转
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
        TIM2->CCR2 = -pwm; // 核心：加上负号，把负数变成正数（绝对值）塞进寄存器
    }
}

// 右轮同理
void Motor_Right(int pwm) 
{
    if (pwm > 1000)  pwm = 1000;
    if (pwm < -1000) pwm = -1000;

    if (pwm >= 0) 
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
        TIM2->CCR1 = pwm;
    }
    else 
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
        TIM2->CCR1 = -pwm;
    }
}

void while_motor()
{
	Motor_Left(200);
	Motor_Right(200);
}