/**
 * @file    gray_track.c
 * @brief   八路灰度传感器串行驱动 + PD 循迹控制
 *
 * 文件结构：
 *   1. Delay_us / Delay_ms    — 微秒级延时（串行协议依赖）
 *   2. gray_serial_read()     — 串行读取 8 路灰度原始数据
 *   3. track()                — PD 循迹算法（加权平均 + 差速转向）
 */

#include "headfile.h"

// ================================================================
// 1. 微秒级延时（基于 SysTick 计数器忙等待）
//    SysTick 以 SystemCoreClock 频率递减，1ms reload 一次
//    例：SystemCoreClock=40MHz → reload=40000 → 每 µs=40 个 tick
//    串行协议需要 ≥5µs 延时，必须用微秒函数而不能用 HAL_Delay
// ================================================================

void Delay_us(uint32_t nus)
{
    uint32_t factor = SystemCoreClock / 1000000;  // 每 µs 对应多少个 SysTick 计数
    uint32_t delays = nus * factor;               // 目标延时需要的总计数
    uint32_t startval = SysTick->VAL;             // 当前 SysTick 计数器值（递减中）
    uint32_t tickn = HAL_GetTick();               // 当前 1ms 节拍编号

    if (delays > startval) {
        // 延时跨越当前 tick 边界 → 先等到下一个 tick，再在下一个周期里等
        while (HAL_GetTick() == tickn);                      // 等 tick 跳变
        uint32_t wait = (SystemCoreClock / 1000) + startval - delays;
        while (wait < SysTick->VAL);                          // 在下一个周期里倒计时
    } else {
        // 延时在当前 tick 内就能完成
        uint32_t wait = startval - delays;
        while (wait < SysTick->VAL && HAL_GetTick() == tickn);// 倒计时，不跨 tick
    }
}

void Delay_ms(uint32_t nms)
{
    Delay_us(nms * 1000);
}

//
// ================================================================
// 2. 串行读取 8 路灰度传感器
//
//    引脚：
//      PB1 (CLK) — 推挽输出，MCU 发出时钟
//      PB0 (DAT) — 上拉输入，读取传感器数据（传感器为开漏输出）
//
//    协议（手册 "高电平写，低电平读"）：
//      ① CLK 拉低 → 传感器把当前位放到 DAT 上
//      ② MCU 立刻读 DAT（低电平无延时要求）
//      ③ CLK 拉高 → 传感器内部锁存、移位，准备下一位（需 ≥5µs）
//      ④ 重复 8 次，读完探头1到探头8
//      ⑤ CLK 保持低电平 → 主循环 ≥10ms 间隔触发自动归零复位
//
//    返回数据：
//      bit0 = 探头1（最左），bit7 = 探头8（最右）
//      bit=0 → 检测到黑线（压线），bit=1 → 白纸
//
//    耗时估算：8 × 5µs ≈ 40µs（对 10ms 主循环可忽略）
// ================================================================

uint8_t gray_serial_read(void)
{
    uint8_t ret = 0;  // 用来装 8 个 bit，先全部初始化为 0

    for (uint8_t i = 0; i < 8; i++) {
        // ---- 第一步：拉低 CLK，传感器输出第 i 位数据到 DAT ----
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

        // 手册规定低电平无延时约束，直接读取
        // 读到高电平（GPIO_PIN_SET）→ 白纸 → ret 对应位设为 1
        // 读到低电平（GPIO_PIN_RESET）→ 黑线 → ret 对应位保持 0
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_SET)
            ret |= (1 << i);   // 把第 i 位（LSB 先行）置 1

        // ---- 第二步：拉高 CLK，传感器锁存并准备下一位数据 ----
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
        Delay_us(5);           // 手册要求高电平维持 ≥5µs
    }

    // ---- 第三步：读完 8 位后拉低 CLK，让传感器自动归零 ----
    // 传感器内部有 1ms 定时器，CLK 持续低电平超过 1ms 自动复位指针到第 0 位
    // 主循环 10ms 间隔天然满足 >1ms，只需确保此时 CLK 是低电平
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

    return ret;
}

// ================================================================
// 3. PD 循迹控制（8 路加权平均 + 差速转向）
//
//    整体流程（每 10ms 调用一次）：
//      传感器原始数据 → 反转逻辑 → 加权平均 → PD 算转向量
//      → 低通滤波消抖 → 左右轮目标速度 → 交给 pid_control() 执行
//
//    加权平均原理：
//      给每个探头分配一个位置权重，以小车中轴线为零点。
//      左边探头权重为负，右边为正，距离中心越远绝对值越大。
//      用"探头是否压线"作为开关，加权求和后除以压线探头数，
//      得到一个带小数的连续偏差值，比简单的"左/中/右"三值判断精确很多。
//
//    探头布局与权重映射：
//      探头:   1      2      3      4    |    5      6      7      8
//      权重:  -3.5  -2.5  -1.5  -0.5   |   0.5    1.5    2.5    3.5
//             ← 线偏左，error < 0 →      |      ← 线偏右，error > 0 →
//
//    举例：
//      - 只有探头4压在黑线上 → error = -0.5 → 车右转
//      - 探头4和5都在线上   → error =  0.0 → 居中直行
//      - 只有探头6压在黑线上 → error =  1.5 → 车左转
//      - 全部在白纸上       → active_count=0 → 刹车
// ================================================================

// 静态变量：跨帧记住上一帧的状态（PD 的 D 项和低通滤波都需要历史值）
static float last_error       = 0.0f;  // 上一帧的加权偏差（给 D 项用）
static float last_smooth_turn = 0.0f;  // 上一帧的平滑转向量（给低通滤波用）

void track_reset(void)
{
    last_error       = 0.0f;
    last_smooth_turn = 0.0f;
}

int track(float base_speed)
{
    // ------- 1. 可调参数 -------
    // base_speed: 由调用者传入（弧线循迹速度）
    // Kp:         比例系数，偏差越大转向越猛
    // Kd:         微分系数，抑制震荡，偏差变化越快阻尼越大
    // filter_k:   低通滤波系数（0~1），越小越平滑但响应越迟钝
    float Kp         = 4.8f;
    float Kd         = 1.0f;
    float filter_k   = 0.3f;

    // ------- 2. 读取 8 路传感器，逻辑反转 -------
    // 传感器原始数据：bit=0 表示黑线（压线），bit=1 表示白纸
    // 反转后：s=1 表示压线（黑），s=0 表示未压线（白）
    // 这样做是为了让后面的加权平均和 active_count 语义正确
    uint8_t raw = gray_serial_read();       // raw: bit0(LSB)=探头1 ... bit7=探头8
    int s1 = ((raw >> 0) & 1) ? 0 : 1;     // 探头1（最左）
    int s2 = ((raw >> 1) & 1) ? 0 : 1;     // 探头2
    int s3 = ((raw >> 2) & 1) ? 0 : 1;     // 探头3
    int s4 = ((raw >> 3) & 1) ? 0 : 1;     // 探头4
    int s5 = ((raw >> 4) & 1) ? 0 : 1;     // 探头5
    int s6 = ((raw >> 5) & 1) ? 0 : 1;     // 探头6
    int s7 = ((raw >> 6) & 1) ? 0 : 1;     // 探头7
    int s8 = ((raw >> 7) & 1) ? 0 : 1;     // 探头8（最右）

    // ------- 3. 全白保护 -------
    // 如果一个探头都没压线 → 小车完全脱离赛道 → 立即刹车
    int active_count = s1 + s2 + s3 + s4 + s5 + s6 + s7 + s8;
    if (active_count == 0) {
        return 0;  // 全白丢线，由调用者决定如何处理
    }

    // ------- 4. 加权平均求偏差 -------
    // 每个探头乘以它在小车上的位置权重，求和后除以压线探头数
    // 结果是一个连续值，表示黑线偏离小车中心的"程度和方向"
    float sum_weights =
        (s1 * -3.5f) + (s2 * -2.5f) + (s3 * -1.5f) + (s4 * -0.5f) +
        (s5 *  0.5f) + (s6 *  1.5f) + (s7 *  2.5f) + (s8 *  3.5f);

    float error = sum_weights / active_count;  // 归一化，防止压线数不同导致误差尺度变化

    // ------- 5. PD 计算转向量 -------
    // P 项（比例）：偏差 × Kp，线越偏转向越大
    // D 项（微分）：偏差变化量 × Kd，抑制震荡，给转向加"阻尼感"
    float raw_turn = (error * Kp) + ((error - last_error) * Kd);
    last_error = error;                        // 记住本次偏差，下一帧 D 项要用

    // ------- 6. 一阶低通滤波消抖 -------
    // 把本次计算的 turn 和上次平滑后的 turn 按比例混合
    // filter_k=0.3 表示本次占 30%，历史占 70%，像弹簧一样平滑过渡
    float smooth_turn = (last_smooth_turn * (1.0f - filter_k)) + (raw_turn * filter_k);
    last_smooth_turn = smooth_turn;            // 记住本次平滑值

    // ------- 7. 差速输出 -------
    // 左轮 = base + turn（turn>0 时左轮快 → 右转修正）
    // 右轮 = base - turn（turn>0 时右轮慢 → 配合右转）
    // turn<0 时反过来，左慢右快 → 左转修正
    Set_Car_Speed(base_speed + smooth_turn, base_speed - smooth_turn);
    return active_count;
}
