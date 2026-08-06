/**
 * @file c615_simple.h
 * @brief RoboMaster C615 双路电调的最简百分比油门驱动。
 *
 * 适用硬件：
 *   - 左摩擦轮：PE9  / TIM1_CH1；
 *   - 右摩擦轮：PE13 / TIM1_CH3。
 *
 * 普通使用者只需要：
 *   1. 在 CubeMX 中配置 TIM1_CH1 和 TIM1_CH3 为 PWM；
 *   2. 调用 C615Simple_Init()；
 *   3. 用 C615Simple_SetPercent() 设置 0～100% 油门；
 *   4. 用 C615Simple_Stop() 或 C615Simple_StopAll() 停止电机。
 *
 * 本驱动不包含遥控器、快照、计数器、诊断、RTOS 或模块间通信。
 */

#ifndef C615_SIMPLE_H
#define C615_SIMPLE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================= 用户可修改参数 ========================= */

/** C615 最小命令脉宽，单位 us。通常对应停止。 */
#define C615_SIMPLE_MIN_PULSE_US       1000U

/** C615 最大命令脉宽，单位 us。 */
#define C615_SIMPLE_MAX_PULSE_US       2000U

/** 上电后保持最小油门、等待电调解锁的时间，单位 ms。 */
#define C615_SIMPLE_ARMING_DELAY_MS    3000U

/* ========================= 电机编号 ========================= */

/** 两只摩擦轮电机的逻辑名称。 */
typedef enum
{
    C615_SIMPLE_LEFT = 0,   /**< 左摩擦轮：PE9 / TIM1_CH1。 */
    C615_SIMPLE_RIGHT       /**< 右摩擦轮：PE13 / TIM1_CH3。 */
} C615SimpleMotor;

/**
 * @brief 初始化两路 C615 PWM，并等待电调完成解锁。
 *
 * @return
 *   - true：TIM1_CH1 和 TIM1_CH3 均启动成功；
 *   - false：任一 PWM 通道启动失败。
 *
 * @note
 *   调用前必须先执行 MX_TIM1_Init()。
 *   本函数会阻塞约 C615_SIMPLE_ARMING_DELAY_MS，返回后两路仍保持停止。
 */
bool C615Simple_Init(void);

/**
 * @brief 设置一只摩擦轮电机的油门百分比。
 *
 * @param motor   左电机或右电机。
 * @param percent 油门百分比，合法范围 0～100。
 *
 * @return
 *   - true：参数合法，PWM 已更新；
 *   - false：驱动未初始化、motor 非法或 percent 大于 100。
 *
 * @note
 *   percent 是“命令行程百分比”，不是实际转速、功率或电流。
 *   例如 10 表示把 1000～2000 us 行程推进 10%，即输出约 1100 us。
 */
bool C615Simple_SetPercent(C615SimpleMotor motor, uint8_t percent);

/**
 * @brief 同时设置左右两只摩擦轮电机的油门百分比。
 *
 * @param left_percent  左电机油门，范围 0～100。
 * @param right_percent 右电机油门，范围 0～100。
 *
 * @return true 表示两路均设置成功；false 表示参数非法或未初始化。
 */
bool C615Simple_SetBothPercent(uint8_t left_percent,
                               uint8_t right_percent);

/**
 * @brief 停止指定电机。
 *
 * @param motor 左电机或右电机。
 *
 * @note
 *   停止表示继续输出 C615_SIMPLE_MIN_PULSE_US，
 *   不会关闭 TIM，也不会切断电调动力电源。
 */
void C615Simple_Stop(C615SimpleMotor motor);

/**
 * @brief 停止左右两只电机。
 *
 * @note
 *   两路都会回到最小命令脉宽，PWM 仍持续输出。
 */
void C615Simple_StopAll(void);

#ifdef __cplusplus
}
#endif

#endif /* C615_SIMPLE_H */
