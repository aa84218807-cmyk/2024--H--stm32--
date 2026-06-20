#ifndef __HMC5883L_H__
#define __HMC5883L_H__

#include "main.h"
#include "math.h"

/* QMC5883P I2C 地址 */
#define QMC5883P_ADDR        (0x2C << 1)

/* 寄存器 */
#define QMC5883P_X_LSB       0x01
#define QMC5883P_X_MSB       0x02
#define QMC5883P_Y_LSB       0x03
#define QMC5883P_Y_MSB       0x04
#define QMC5883P_Z_LSB       0x05
#define QMC5883P_Z_MSB       0x06
#define QMC5883P_CTRL1       0x0A
#define QMC5883P_CTRL2       0x0B
#define QMC5883P_AXIS_SIGN   0x29

/* CTRL1: OSR=4x, ±8G, 100Hz, Continuous */
#define QMC5883P_CTRL1_VALUE    0x9B
/* CTRL2: 禁用中断引脚 */
#define QMC5883P_CTRL2_VALUE    0x01
/* AXIS_SIGN: 默认方向 */
#define QMC5883P_AXIS_SIGN_VALUE  0x06

/* 全局变量 */
extern int16_t hmc_x, hmc_y, hmc_z;
extern float yaw_hmc;
extern int16_t qmc_x_offset, qmc_y_offset;

/* 函数声明 */
HAL_StatusTypeDef QMC5883P_Init(void);
HAL_StatusTypeDef QMC5883P_GetData(void);
void QMC5883P_CalcYaw(void);
void QMC5883P_Calibrate(void);

/* 兼容旧函数名 */
#define HMC5883L_Init        QMC5883P_Init
#define HMC5883L_GetData     QMC5883P_GetData
#define HMC5883L_CalcYaw     QMC5883P_CalcYaw
#define HMC5883L_Calibrate   QMC5883P_Calibrate

#endif
