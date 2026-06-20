/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (Integrated with New MPU6050 Driver)
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "headfile.h"
#include "mpu6050.h"  // 引入你重写的 6050 头文件
#include <stdio.h>    // printf 打印必备标准库
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ARC_BASE_SPEED      18.0f   // 弧线循迹基础速度
#define STRAIGHT_BASE_SPEED 28.0f   // 直行基础速度
#define STRAIGHT_SLOW_SPEED 20.0f   // 入弯减速区速度
#define MAX_LOST_FRAMES        5       // 连续丢线帧数阈值（50ms）
#define ARC_ENTRY_LOCK_TIME    50      // 入弯时间锁：0.5s 内禁止出弯
#define MAX_ARC_TIME           1000    // 弧线总超时 10s
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// 因为新驱动采用全局变量管理数据，我们在 main.c 中用 extern 声明它们，以便 printf 调用
extern int16_t ax, ay, az, gx, gy, gz;
extern float gyro_zero_z;
extern float roll_Kalman, pitch_Kalman, yaw_Kalman;

// ====== 三段式状态机（全局变量，供 encoder.c 引用） ======
uint8_t state = 0;               // 0=等待出发  1=直走中  2=到达停车
float target_yaw = 0.0f;         // 锁定的出发航向
int32_t dist_L = 0;              // 左轮累计脉冲
int32_t dist_R = 0;              // 右轮累计脉冲
float base_speed = 30.0f;        // 直行基础速度
float yaw_filtered = 0.0f;       // yaw 低通滤波值（消除电机振动噪声）

// ====== 按键状态变量（全局） ======
uint8_t b2_state = 0;
uint8_t b2_last_state = 1;
uint8_t b3_last = 1;             // PB3 上一帧状态（下降沿检测）
uint8_t oled_cnt = 0;

// ====== PB3 按下后 2 秒倒计时（非阻塞） ======
uint8_t  countdown_active = 0;   // 倒计时进行中
uint16_t countdown_cnt    = 0;   // 10ms 计数器，200 = 2 秒

// ====== 弧线循迹状态变量 ======
uint8_t  lost_line_count = 0;    // 连续丢线帧数
uint16_t arc_timer       = 0;    // 弧线内部计时器（10ms/帧）
float    arc_entry_yaw   = 0.0f; // 入弯时的航向角（用于校验转弯是否完成）
	uint16_t beep_timer      = 0;    // 蜂鸣器非阻塞计时（10ms/帧）

	// ====== 任务三全局变量 ======
	uint8_t task_mode           = 0;    // 0=任务二(矩形)  1=任务三(对角线)
	uint8_t pivot_done          = 1;    // 原地瞄准完成标志
	int32_t display_target_dist = 5300; // OLED 显示用的目标距离
	uint8_t  lap_count          = 0;    // 任务四圈数计数
		uint8_t  recalib_step       = 255;  // 255=不活跃, 0~9=采样中, 10=完成
		float    recalib_sum        = 0.0f; // 陀螺 Z 轴采样累加
//uint32_t Last_Tick = 0; // 软件定时器打卡记录本
//uint8_t mpu_data_ready_flag = 0;
//void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
//{
// if (GPIO_Pin == GPIO_PIN_5) // 🐽 判断是不是 5 号引脚被拉高了
// {
//  
// 
// // 如果是博主的逻辑，这里可以立个Flag给 while(1) 去打印
// mpu_data_ready_flag = 1; 
// }
//}
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  printf("MCU is Alive!\r\n"); // 加在最前面！
  OLED_Init();
  OLED_Clear();
  //OLED_ShowChar(1, 1, 'A');
  //OLED_ShowString(1, 3, "HelloWorld!");
  //OLED_ShowNum(2, 1, 12345, 5);
  //OLED_ShowSignedNum(2, 7, -66, 2);
  //OLED_ShowHexNum(3, 1, 0xAA55, 4);
  //LED_ShowBinNum(4, 1, 0xAA55, 16);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  TIM2->PSC = 4-1;
  TIM2->ARR = 1000-1;
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  HAL_TIM_Base_Start_IT(&htim4);
  PID_Init(&angle,POSITION_PID,2.0,0,0);        // 角度环 P-only（输出=目标角速率 °/s）
	  PID_Init(&gyro_rate,POSITION_PID,5.0,0,0);  // 角速率环 P-only（输出=速度差）
  PID_Set_Drive_Mode(DRIVE_MODE_STRAIGHT);     // ★ 直行速度环（P=0.5, I=0.3）
  //HAL_UART_Transmit_IT(&huart2, send_buf, 8);
  if (MPU6050_Init() == HAL_OK)
  {
      printf("MPU6050 Init SUCCESS! (bypass enabled)\r\n");
	      calibrate_gyro();
  }
  else
  {
      printf("MPU6050 Init FAILED! Check wiring.\r\n");
  }

  // ★ 纯六轴方案：暂不初始化磁力计
  // if (HMC5883L_Init() == HAL_OK)
  // {
  //     printf("HMC5883L Init SUCCESS!\r\n");
  // }
  // else
  // {
  //     printf("HMC5883L Init FAILED!\r\n");
  // }
  

  //Last_Tick = HAL_GetTick(); // 记录进入死循环前的初始时间
  
  //Set_Car_Speed(50,40);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* ---- 10ms 定时处理（原 ISR 中 I2C/浮点逻辑全部搬迁至此） ---- */
    if(flag_10ms)
    {
        flag_10ms = 0;

        // 1. 传感器数据采集（★ 纯六轴方案：暂用 MPU6050，不用磁力计）
        MPU6050_GetData();
        // HMC5883L_GetData();      // ★ 注释掉：电机干扰磁力计，改用纯陀螺积分
        // HMC5883L_CalcYaw();

        // 2. 陀螺仪积分
        roll_gyro  += (float)gx / 16.4f * 0.01f;
        pitch_gyro += (float)gy / 16.4f * 0.01f;
        yaw_gyro   += -((float)gz - gyro_zero_z) / 13.667f * 0.01f;  // ★ 16.4÷(180/150) 比例校正

        // 3. 加速度计解算姿态
        roll_acc  =  atan((float)ay / (float)az) * 57.296f;
        pitch_acc = -atan((float)ax / (float)az) * 57.296f;

        // 4. 卡尔曼滤波（roll/pitch 保留磁力计无关，不受影响）
        roll_Kalman  = Kalman_Filter(&KF_Roll,  roll_acc,  (float)gx / 16.4f);
        pitch_Kalman = Kalman_Filter(&KF_Pitch, pitch_acc, (float)gy / 16.4f);
        // ★ 纯六轴方案：航向直接用陀螺仪积分，不用卡尔曼+磁力计
        //     短时直行（<5s）陀螺漂移 < 0.5°，完全够用
        yaw_Kalman = yaw_gyro;

        // 5. 控制算法（六段式状态机：第⑵题）
        // ================================================================
        // State 0: 等待出发
        // ================================================================
        if(state == 0)
        {
            if(countdown_active)
            {
                countdown_cnt++;
                if(countdown_cnt >= 200)
                {
                    countdown_active = 0;
                    yaw_gyro     = 0.0f;
                    yaw_filtered = 0.0f;
                    if(task_mode == 0) {
                        target_yaw   = 0.0f;
                        display_target_dist = TARGET_DIST_AB;
                    } else {
                        target_yaw   = DIAG_YAW_AC;
                        pivot_done   = 0;
                        lap_count    = 0;
                        display_target_dist = TARGET_DIST_DIAG;
                    }
                    PID_Set_Drive_Mode(DRIVE_MODE_STRAIGHT);
                    state        = 1;
                    beep_timer   = 10;
                }
            }
        }
        // ================================================================
        // State 1: 直行 A→B（航向 0°）
        // ================================================================
        else if(state == 1)
        {
            if(task_mode == 0)
            {
                // 里程累加
                dist_L += (speed_now_left  >= 0) ? speed_now_left  : -speed_now_left;
                dist_R += (speed_now_right >= 0) ? speed_now_right : -speed_now_right;
                int32_t dist_avg = (dist_L + dist_R) / 2;

                // 每帧读取灰度，为"见线转弯"做准备
                uint8_t raw = gray_serial_read();
                int s1 = ((raw>>0)&1)?0:1, s2 = ((raw>>1)&1)?0:1, s3 = ((raw>>2)&1)?0:1, s4 = ((raw>>3)&1)?0:1;
                int s5 = ((raw>>4)&1)?0:1, s6 = ((raw>>5)&1)?0:1, s7 = ((raw>>6)&1)?0:1, s8 = ((raw>>7)&1)?0:1;
                int active = s1+s2+s3+s4+s5+s6+s7+s8;

                // ★ 双重确认：里程 ≥ 90% 且灰度踩到黑线 → 进弯道
                if ((dist_avg >= TARGET_DIST_AB * 0.9f && active > 0) ||
                     dist_avg >= TARGET_DIST_AB * 1.3f)
                {
                    beep_timer = 20;
                    state = 2;
                    dist_L = 0; dist_R = 0;
                    PID_Set_Drive_Mode(DRIVE_MODE_CURVE);
                    track_reset();
                    lost_line_count = 0;
                    arc_timer = 0;
                    arc_entry_yaw = yaw_Kalman;
                    Set_Car_Speed(ARC_BASE_SPEED, ARC_BASE_SPEED);
                }
                else
                {
                    if (dist_avg >= TARGET_DIST_AB * 0.9f)
                        base_speed = STRAIGHT_SLOW_SPEED;
                    else
                        base_speed = STRAIGHT_BASE_SPEED;
                    pid_control();
                }
            }
            else  // task_mode == 1: A→C 对角线盲驶
            {
                // ====== A 点停顿复位（多圈防漂） ======
                if(recalib_step < GYRO_RECALIB_SAMPLES)
                {
                    // 静止 100ms，让车从弧线惯性中稳定下来
                    recalib_step++;
                    Set_Car_Speed(0, 0);
                    speed_loop_execute();
                }
                else
                {
                    if(recalib_step == GYRO_RECALIB_SAMPLES)
                    {
                        // ★ 只复位航向，不动零偏！
                        yaw_gyro    = YAW_AT_A_REF;
                        yaw_Kalman  = YAW_AT_A_REF;
                        recalib_step = 255;
                    }
                    // ====== Pivot 原地瞄准 ======
                    if(!pivot_done)
                {
                    float yaw_err = target_yaw - yaw_Kalman;
                    while(yaw_err >  180.0f) yaw_err -= 360.0f;
                    while(yaw_err < -180.0f) yaw_err += 360.0f;
                    if(yaw_err > PIVOT_THRESHOLD || yaw_err < -PIVOT_THRESHOLD)
                    {
                        base_speed = 0.0f;  // 原地坦克转向
                        pid_control();
                    }
                    else
                    {
                        pivot_done = 1;
                        dist_L = 0; dist_R = 0;  // 瞄准完成，清零里程
                    }
                }
                else
                {
                    // 里程累加
                    dist_L += (speed_now_left  >= 0) ? speed_now_left  : -speed_now_left;
                    dist_R += (speed_now_right >= 0) ? speed_now_right : -speed_now_right;
                    int32_t dist_avg = (dist_L + dist_R) / 2;

                    uint8_t raw = gray_serial_read();
                    int s1 = ((raw>>0)&1)?0:1, s2 = ((raw>>1)&1)?0:1, s3 = ((raw>>2)&1)?0:1, s4 = ((raw>>3)&1)?0:1;
                    int s5 = ((raw>>4)&1)?0:1, s6 = ((raw>>5)&1)?0:1, s7 = ((raw>>6)&1)?0:1, s8 = ((raw>>7)&1)?0:1;
                    int active = s1+s2+s3+s4+s5+s6+s7+s8;

                    // ★ 85% 阈值到达 C 点
                    if ((dist_avg >= TARGET_DIST_DIAG * 0.85f && active > 0) ||
                         dist_avg >= TARGET_DIST_DIAG * 1.3f)
                    {
                        beep_timer = 20;
                        state = 2;
                        dist_L = 0; dist_R = 0;
                        PID_Set_Drive_Mode(DRIVE_MODE_CURVE);
                        track_reset();
                        lost_line_count = 0;
                        arc_timer = 0;
                        arc_entry_yaw = yaw_Kalman;
                        Set_Car_Speed(ARC_BASE_SPEED, ARC_BASE_SPEED);
                    }
                    else
                    {
                        if (dist_avg >= TARGET_DIST_DIAG * 0.85f)
                            base_speed = STRAIGHT_SLOW_SPEED;
                        else
                            base_speed = STRAIGHT_BASE_SPEED;
                        pid_control();
                    }
                }
                }
            }
        }
        // ================================================================
        // State 2: 弧线 B→C（半圆掉头 180°）
        // ================================================================
        else if(state == 2)
        {
            int active = track(ARC_BASE_SPEED);
            if (active > 0)
            {
                lost_line_count = 0;
                speed_loop_execute();
            }
            else
            {
                lost_line_count++;
                speed_loop_execute();  // 维持最后的目标速度滑行
                // ★ 出弯三条件：时间锁 + 连续丢线 + 累计转弯 ≥ 150°
                float turn_deg = yaw_Kalman - arc_entry_yaw;
                if (turn_deg >  180.0f) turn_deg -= 360.0f;
                if (turn_deg < -180.0f) turn_deg += 360.0f;
                turn_deg = (turn_deg > 0) ? turn_deg : -turn_deg;  // 取绝对值
                float exit_turn_deg = (task_mode == 0) ? 150.0f : ARC_TURN_DEG_MODE1;
                if (arc_timer > ARC_ENTRY_LOCK_TIME &&
                    lost_line_count >= MAX_LOST_FRAMES &&
                    turn_deg >= exit_turn_deg)
                {
                    beep_timer = 30;  // 经过 C 点：响300ms
                    state = 3;
                    dist_L = 0; dist_R = 0;
                    if(task_mode == 0) {
                        target_yaw = 180.0f;
                    } else {
                        target_yaw = DIAG_YAW_BD;
                        pivot_done = 0;
                        display_target_dist = TARGET_DIST_DIAG;
                    }
                    PID_Set_Drive_Mode(DRIVE_MODE_STRAIGHT);
                }
            }
            arc_timer++;
            if (arc_timer >= MAX_ARC_TIME)
            {
                beep_timer = 30;  // 经过 C 点（超时强制）
                state = 3;
                dist_L = 0; dist_R = 0;
                if(task_mode == 0) {
                    target_yaw = 180.0f;
                } else {
                    target_yaw = DIAG_YAW_BD;
                    pivot_done = 0;
                    display_target_dist = TARGET_DIST_DIAG;
                }
                PID_Set_Drive_Mode(DRIVE_MODE_STRAIGHT);
            }
        }
        // ================================================================
        // State 3: 直行 C→D（航向 180°）
        // ================================================================
        else if(state == 3)
        {
            if(task_mode == 0)
            {
                dist_L += (speed_now_left  >= 0) ? speed_now_left  : -speed_now_left;
                dist_R += (speed_now_right >= 0) ? speed_now_right : -speed_now_right;
                int32_t dist_avg = (dist_L + dist_R) / 2;

                uint8_t raw = gray_serial_read();
                int s1 = ((raw>>0)&1)?0:1, s2 = ((raw>>1)&1)?0:1, s3 = ((raw>>2)&1)?0:1, s4 = ((raw>>3)&1)?0:1;
                int s5 = ((raw>>4)&1)?0:1, s6 = ((raw>>5)&1)?0:1, s7 = ((raw>>6)&1)?0:1, s8 = ((raw>>7)&1)?0:1;
                int active = s1+s2+s3+s4+s5+s6+s7+s8;

                if ((dist_avg >= TARGET_DIST_CD * 0.9f && active > 0) ||
                     dist_avg >= TARGET_DIST_CD * 1.3f)
                {
                    beep_timer = 20;
                    state = 4;
                    dist_L = 0; dist_R = 0;
                    PID_Set_Drive_Mode(DRIVE_MODE_CURVE);
                    track_reset();
                    lost_line_count = 0;
                    arc_timer = 0;
                    arc_entry_yaw = yaw_Kalman;
                    Set_Car_Speed(ARC_BASE_SPEED, ARC_BASE_SPEED);
                }
                else
                {
                    if (dist_avg >= TARGET_DIST_CD * 0.9f)
                        base_speed = STRAIGHT_SLOW_SPEED;
                    else
                        base_speed = STRAIGHT_BASE_SPEED;
                    pid_control();
                }
            }
            else  // task_mode == 1: B→D 对角线盲驶
            {
                // ====== Pivot 原地瞄准 ======
                if(!pivot_done)
                {
                    float yaw_err = target_yaw - yaw_Kalman;
                    while(yaw_err >  180.0f) yaw_err -= 360.0f;
                    while(yaw_err < -180.0f) yaw_err += 360.0f;
                    if(yaw_err > PIVOT_THRESHOLD || yaw_err < -PIVOT_THRESHOLD)
                    {
                        base_speed = 0.0f;  // 原地坦克转向
                        pid_control();
                    }
                    else
                    {
                        pivot_done = 1;
                        dist_L = 0; dist_R = 0;  // 瞄准完成，清零里程
                    }
                }
                else
                {
                    // 里程累加
                    dist_L += (speed_now_left  >= 0) ? speed_now_left  : -speed_now_left;
                    dist_R += (speed_now_right >= 0) ? speed_now_right : -speed_now_right;
                    int32_t dist_avg = (dist_L + dist_R) / 2;

                    uint8_t raw = gray_serial_read();
                    int s1 = ((raw>>0)&1)?0:1, s2 = ((raw>>1)&1)?0:1, s3 = ((raw>>2)&1)?0:1, s4 = ((raw>>3)&1)?0:1;
                    int s5 = ((raw>>4)&1)?0:1, s6 = ((raw>>5)&1)?0:1, s7 = ((raw>>6)&1)?0:1, s8 = ((raw>>7)&1)?0:1;
                    int active = s1+s2+s3+s4+s5+s6+s7+s8;

                    // ★ 85% 阈值到达 D 点
                    if ((dist_avg >= TARGET_DIST_DIAG * 0.85f && active > 0) ||
                         dist_avg >= TARGET_DIST_DIAG * 1.3f)
                    {
                        beep_timer = 20;
                        state = 4;
                        dist_L = 0; dist_R = 0;
                        PID_Set_Drive_Mode(DRIVE_MODE_CURVE);
                        track_reset();
                        lost_line_count = 0;
                        arc_timer = 0;
                        arc_entry_yaw = yaw_Kalman;
                        Set_Car_Speed(ARC_BASE_SPEED, ARC_BASE_SPEED);
                    }
                    else
                    {
                        if (dist_avg >= TARGET_DIST_DIAG * 0.85f)
                            base_speed = STRAIGHT_SLOW_SPEED;
                        else
                            base_speed = STRAIGHT_BASE_SPEED;
                        pid_control();
                    }
                }
            }
        }
        // ================================================================
        // State 4: 弧线 D→A（半圆掉头 180°）
        // ================================================================
        else if(state == 4)
        {
            int active = track(ARC_BASE_SPEED);
            if (active > 0)
            {
                lost_line_count = 0;
                speed_loop_execute();
            }
            else
            {
                lost_line_count++;
                speed_loop_execute();
                // ★ 出弯三条件：时间锁 + 连续丢线 + 累计转弯
                float turn_deg = yaw_Kalman - arc_entry_yaw;
                if (turn_deg >  180.0f) turn_deg -= 360.0f;
                if (turn_deg < -180.0f) turn_deg += 360.0f;
                turn_deg = (turn_deg > 0) ? turn_deg : -turn_deg;
                float exit_turn_deg = (task_mode == 0) ? 150.0f : ARC_TURN_DEG_MODE1;
                if (arc_timer > ARC_ENTRY_LOCK_TIME &&
                    lost_line_count >= MAX_LOST_FRAMES &&
                    turn_deg >= exit_turn_deg)
                {
                    beep_timer = 50;
                    // ★ 任务三多圈：不碰 yaw，靠 pivot 自适应每圈的物理偏角
                    if(task_mode == 1) {
                        lap_count++;
                        if(lap_count < TASK4_MAX_LAPS) {
                            recalib_step = 0;
                            recalib_sum  = 0.0f;
                            state = 1;
                            dist_L = 0; dist_R = 0;
                            target_yaw = DIAG_YAW_AC;
                            pivot_done = 0;
                            display_target_dist = TARGET_DIST_DIAG;
                            PID_Set_Drive_Mode(DRIVE_MODE_STRAIGHT);
                        } else {
                            state = 5;
                        }
                    } else {
                        state = 5;
                    }
                }
            }
            arc_timer++;
            if (arc_timer >= MAX_ARC_TIME)
            {
                beep_timer = 50;
                if(task_mode == 1) {
                    lap_count++;
                    if(lap_count < TASK4_MAX_LAPS) {
                            recalib_step = 0;
                            recalib_sum  = 0.0f;
                        state = 1;
                        dist_L = 0; dist_R = 0;
                        target_yaw = DIAG_YAW_AC;
                        pivot_done = 0;
                        display_target_dist = TARGET_DIST_DIAG;
                        PID_Set_Drive_Mode(DRIVE_MODE_STRAIGHT);
                    } else {
                        state = 5;
                    }
                } else {
                    state = 5;
                }
            }
        }
        // ================================================================
        // State 5: 到达停车
        // ================================================================
        else if(state == 5)
        {
            Set_Car_Speed(0, 0);
            Motor_Left(0);
            Motor_Right(0);
        }

        // 蜂鸣器暂时关闭
        // if (beep_timer > 0) {
        //     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET);
        //     beep_timer--;
        // } else {
        //     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);
        // }

        // OLED 每 100ms 刷新一次（人眼够了）
        oled_cnt++;
        if(oled_cnt >= 10)
        {
            oled_cnt = 0;
            oled_show();
        }

        print_flag = 1;
    }

    /* ---- 按键：任务切换（PB4） ---- */
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_RESET)
    {
        HAL_Delay(20);
        if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_RESET)
        {
            if(state == 0) {  // 只在等待状态允许切换任务
                task_mode = !task_mode;
                // 更新 OLED 显示的目标距离
                display_target_dist = (task_mode == 0) ? TARGET_DIST_AB : TARGET_DIST_DIAG;
                OLED_Clear();
            }
            while(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_RESET);
        }
    }

    /* ---- 按键：锁定航向出发（PB3） ---- */
    // 只在"等待出发"状态才响应，防止行驶中误触
    if(state == 0)
    {
        uint8_t b3_now = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);
        // 下降沿检测：上次高→这次低 = 按下
        if(b3_last == 1 && b3_now == GPIO_PIN_RESET)
        {
            HAL_Delay(20);  // 去抖
            if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_RESET)
            {
                countdown_active = 1;       // ★ 激活 2 秒倒计时
                countdown_cnt    = 0;       // ★ 从 0 开始计数
                dist_L = 0;                 // 清零里程
                dist_R = 0;
                while(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_RESET);  // 等松手
            }
        }
        b3_last = b3_now;  // 记住这一帧，下一帧做下降沿比较
    }

    /* ---- 串口打印 ---- */
    if(print_flag == 1)
    {
        print_flag = 0;
        //printf("roll=%.2f pitch=%.2f yaw=%.2f\r\n", roll_Kalman, pitch_Kalman, yaw_Kalman);
        //printf("hmc_x=%d hmc_y=%d yaw=%.2f\r\n", hmc_x, hmc_y, yaw_hmc);
    }
      //OLED_ShowString(3, 1, "Check SCL/SDA...");
      // HAL_Delay(500);
      //while_motor();
      //while_mpu();
      // while_encoder();
      //track();
//    HAL_Delay(5);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL5;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* 重定向标准库 printf 到串口2 (USART2) */
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif

int fputc(int ch, FILE *f)
{
    // 将数据通过 huart2 句柄一个字节一个字节发出去
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 0xFFFF);
    return ch;
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
      
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
