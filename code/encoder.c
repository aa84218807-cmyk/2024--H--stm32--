#include "headfile.h"
volatile int speed_now_left = 0;
volatile int speed_now_right = 0;
char text[18];
uint8_t print_flag = 0;
volatile uint8_t flag_10ms = 0;

// 引用 main.c 中的状态机变量（oled_show 需要显示）
extern uint8_t  state;
extern uint8_t  task_mode;
extern float    target_yaw;
extern int32_t  dist_L;
extern int32_t  dist_R;
extern uint8_t  lap_count;
extern int32_t  display_target_dist;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance == TIM4)
    {
        // ★ 只在中断里做编码器读数，I2C 和浮点运算全部搬到主循环
        speed_now_left  = (int16_t)TIM3->CNT;
        speed_now_right = (int16_t)TIM1->CNT;
        TIM3->CNT = 0;
        TIM1->CNT = 0;

        flag_10ms = 1;
    }
}

void oled_show(void)
{
    // ---- Line 1: 任务 + 状态 ----
    if(task_mode == 0)
    {
        if(state == 0)
            OLED_ShowString(1, 1, "T2:Wait PB3  ");
        else if(state == 1)
            OLED_ShowString(1, 1, "T2:Str A->B  ");
        else if(state == 2)
            OLED_ShowString(1, 1, "T2:Arc B->C  ");
        else if(state == 3)
            OLED_ShowString(1, 1, "T2:Str C->D  ");
        else if(state == 4)
            OLED_ShowString(1, 1, "T2:Arc D->A  ");
        else
            OLED_ShowString(1, 1, "T2:ARRIVED!  ");
    }
    else
    {
        char line1[17];
        uint8_t lap = (state == 0 || state == 5) ? lap_count : (lap_count + 1);
        if(state == 0)
            sprintf(line1, "T3:Wait PB3   ");
        else if(state == 1)
            sprintf(line1, "T3:L%d DiagA>C", lap);
        else if(state == 2)
            sprintf(line1, "T3:L%d Arc C>B", lap);
        else if(state == 3)
            sprintf(line1, "T3:L%d DiagB>D", lap);
        else if(state == 4)
            sprintf(line1, "T3:L%d Arc D>A", lap);
        else
            sprintf(line1, "T3:L%d ARRIVED!", lap);
        OLED_ShowString(1, 1, line1);
    }

    // ---- Line 2: 航向 + 误差 ----
    OLED_ShowString(2, 1, "Y:");
    sprintf(text, "%-4.0f", yaw_Kalman);
    OLED_ShowString(2, 3, text);
    // 直行/对角线段显示航向误差
    if(state == 1 || state == 3) {
        float err = target_yaw - yaw_Kalman;
        while(err >  180.0f) err -= 360.0f;
        while(err < -180.0f) err += 360.0f;
        sprintf(text, "E:%-4.0f", err);
        OLED_ShowString(2, 9, text);
    }

    // ---- Line 3: 里程 / 目标 ----
    int32_t d_avg = (dist_L + dist_R) / 2;
    sprintf(text, "D:%ld/%ld", d_avg, display_target_dist);
    OLED_ShowString(3, 1, text);

    // ---- Line 4: 左右轮实时速度 ----
    OLED_ShowString(4, 1, "L:");
    sprintf(text, "%-3d", speed_now_left);
    OLED_ShowString(4, 3, text);
    OLED_ShowString(4, 8, "R:");
    sprintf(text, "%-3d", speed_now_right);
    OLED_ShowString(4, 10, text);
}

