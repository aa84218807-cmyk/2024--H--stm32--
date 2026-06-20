#include "hmc5883l.h"
#include "i2c.h"

int16_t hmc_x, hmc_y, hmc_z;
float yaw_hmc;
int16_t qmc_x_offset = -1333, qmc_y_offset = -1797;



/* ---- 底层 I2C ---- */

static HAL_StatusTypeDef QMC5883P_Write(uint8_t addr, uint8_t dat)
{
    return HAL_I2C_Mem_Write(&hi2c2, QMC5883P_ADDR,
                             addr, I2C_MEMADD_SIZE_8BIT, &dat, 1, 100);
}

static HAL_StatusTypeDef QMC5883P_ReadBytes(uint8_t addr, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c2, QMC5883P_ADDR,
                            addr, I2C_MEMADD_SIZE_8BIT, buf, len, 100);
}

/* ---- 初始化 ---- */

HAL_StatusTypeDef QMC5883P_Init(void)
{
    HAL_Delay(10);

    if (QMC5883P_Write(QMC5883P_AXIS_SIGN, QMC5883P_AXIS_SIGN_VALUE) != HAL_OK)
        return HAL_ERROR;
    if (QMC5883P_Write(QMC5883P_CTRL1, QMC5883P_CTRL1_VALUE) != HAL_OK)
        return HAL_ERROR;
    if (QMC5883P_Write(QMC5883P_CTRL2, QMC5883P_CTRL2_VALUE) != HAL_OK)
        return HAL_ERROR;

    return HAL_OK;
}

/* ---- 读三轴数据（小端序，顺序 X→Y→Z）---- */

HAL_StatusTypeDef QMC5883P_GetData(void)
{
    uint8_t buf[6];

    if (QMC5883P_ReadBytes(QMC5883P_X_LSB, buf, 6) != HAL_OK)
        return HAL_ERROR;

    hmc_x = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    hmc_y = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    hmc_z = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);

    return HAL_OK;
}

/* ---- 算航向角（自动扣除硬铁偏置）---- */

void QMC5883P_CalcYaw(void)
{
    float mx = (float)(hmc_x - qmc_x_offset);
    float my = (float)(hmc_y - qmc_y_offset);
    yaw_hmc = atan2f(my, mx) * 57.29578f + 180.0f;
    if (yaw_hmc < 0.0f)      yaw_hmc += 360.0f;
    if (yaw_hmc >= 360.0f)   yaw_hmc -= 360.0f;
}

/* ---- 硬铁校准（按键触发，一次约8秒，偏移量自动生效）---- */

void QMC5883P_Calibrate(void)
{
    int16_t x_min = 32767,  x_max = -32768;
    int16_t y_min = 32767,  y_max = -32768;
    int16_t z_min = 32767,  z_max = -32768;
    uint16_t valid_samples = 0;

    printf("\r\n=== Mag Calibration Mode ===\r\n");
    printf("Rotate the car slowly 360+ degrees on a flat surface...\r\n");
    HAL_Delay(1000);

    while (valid_samples < 800)
    {
        if (QMC5883P_GetData() == HAL_OK)
        {
            if (hmc_x < x_min) x_min = hmc_x;
            if (hmc_x > x_max) x_max = hmc_x;
            if (hmc_y < y_min) y_min = hmc_y;
            if (hmc_y > y_max) y_max = hmc_y;
            if (hmc_z < z_min) z_min = hmc_z;
            if (hmc_z > z_max) z_max = hmc_z;
            valid_samples++;
        }
        if (valid_samples % 80 == 0)
            printf(".");
        HAL_Delay(10);
    }

    qmc_x_offset = (x_max + x_min) / 2;
    qmc_y_offset = (y_max + y_min) / 2;

    printf("\r\nCalibration done!\r\n");
    printf("qmc_x_offset = %d\r\n", qmc_x_offset);
    printf("qmc_y_offset = %d\r\n", qmc_y_offset);
    printf("Offsets applied.\r\n");

    int16_t qmc_z_offset = (z_max + z_min) / 2;
    printf("Z offset (spare): %d\r\n", qmc_z_offset);

    // ====== 磁力计校准：OLED 显示偏移量（需时取消注释） ======
    //{
    //    char buf[17];
    //    OLED_Clear();
    //    OLED_ShowString(1, 1, "Calibration OK!");
    //    sprintf(buf, "Xo: %d", qmc_x_offset);
    //    OLED_ShowString(2, 1, buf);
    //    sprintf(buf, "Yo: %d", qmc_y_offset);
    //    OLED_ShowString(3, 1, buf);
    //    OLED_ShowString(4, 1, "Write down & save");
    //    HAL_Delay(5000);
    //}
}
