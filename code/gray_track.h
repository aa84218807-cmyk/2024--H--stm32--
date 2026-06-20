/**
 * @file    gray_track.h
 * @brief   感为八路智能灰度传感器 — 串行模式驱动 & PD 循迹控制
 *
 * 硬件连线：
 *   CLK (PB1) : MCU 推挽输出 → 传感器时钟
 *   DAT (PB0) : MCU 上拉输入 ← 传感器数据（开漏，需内部上拉）
 *
 * 通讯协议摘要：
 *   串行模式，类 74HC165 移位寄存器时序
 *   - CLK 高电平期间：传感器向 DAT 写入数据（需 ≥5µs）
 *   - CLK 低电平期间：MCU 读取 DAT（无延时要求）
 *   - 一帧 8 bits，先读探头 1（最左），后读探头 8（最右）
 *   - 读完一帧后 CLK 必须拉低 >1ms，传感器自动归零复位
 *   - 输出电平：0 = 黑线（压线），1 = 白纸
 */

#ifndef __GRAY_TRACK_H_
#define __GRAY_TRACK_H_

#include "main.h"

// ---- 微秒级延时（SysTick 忙等待）--------------------------------
void Delay_us(uint32_t nus);   // 微秒延时，自动适配 SystemCoreClock
void Delay_ms(uint32_t nms);   // 毫秒延时

// ---- 传感器读取 ------------------------------------------------
/**
 * @brief  串行读取 8 路灰度传感器
 * @return uint8_t  原始数据，bit0=探头1（最左），bit7=探头8（最右）
 *                   0 = 检测到黑线（压线），1 = 白纸（未压线）
 * @note   时序要求见本文件头部注释
 */
uint8_t gray_serial_read(void);

// ---- 循迹控制 --------------------------------------------------
/**
 * @brief  PD 循迹控制（8 路加权平均 + 差速转向）
 * @param  base_speed  基础巡航速度（编码器脉冲/10ms）
 * @return int         压线探头数（1~8），0 表示全白丢线
 * @note   每 10ms 调用一次（放在 flag_10ms 块中）
 *         内部流程：读传感器 → 反转逻辑 → 加权平均求偏差
 *         → PD 算转向量 → 低通滤波 → 输出左右轮目标速度
 */
int  track(float base_speed);
void track_reset(void);   // 重置 PD 历史值（进入弯道前调用）

#endif
