#ifndef _headfile_h
#define _headfile_h
#include "stdio.h"
#include "string.h"
#include "stdint.h"
#include "main.h"
#include "tim.h"
#include "gpio.h"
#include "motor.h"
#include "OLED.h"
#include "encoder.h"
#include "pid.h"
#include "gray_track.h"
#include "usart.h"
#include "math.h"
#include "i2c.h"
#include "mpu6050.h"
#include "hmc5883l.h"
#include "filter.h"

// ====== 第⑵题赛道参数 ======
#define TARGET_DIST_AB         5300    // A→B 直行距离
#define TARGET_DIST_CD         5300    // C→D 直行距离

// ====== 第⑶题对角线参数 ======
#define TARGET_DIST_DIAG       6784    // A→C / B→D 对角线距离 (128cm * 53脉冲/cm)
#define DIAG_YAW_AC            31.0f   // A→C 航向角 (实测 36~38°)
#define DIAG_YAW_BD            -211.0f // B→D 航向角 (-180°-36°, 即 144° 的等效负角)
#define PIVOT_THRESHOLD        20.0f   // 原地瞄准误差阈值 (°)
#define ARC_TURN_DEG_MODE1     122.0f  // 任务三出弯累计转角阈值 (°)
#define GYRO_RECALIB_SAMPLES  10      // 原地重校准采样次数 (10次×10ms=100ms)
#define YAW_AT_A_REF          -22.0f  // A点物理航向参考值 (用户实测-20°~-25°)
#define TASK4_MAX_LAPS        4       // 任务四圈数
#endif
