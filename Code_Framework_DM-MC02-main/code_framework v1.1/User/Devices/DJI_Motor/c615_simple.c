/**
 * @file c615_simple.c
 * @brief RoboMaster C615 双路电调最简驱动实现。
 *
 * 硬件映射：
 *   - C615_SIMPLE_LEFT  -> htim1 / TIM_CHANNEL_1 / PE9；
 *   - C615_SIMPLE_RIGHT -> htim1 / TIM_CHANNEL_3 / PE13。
 *
 * TIM1 必须配置为 1 MHz 计数频率：
 *   1 个 CCR 计数 = 1 us。
 *
 * 本文件只完成：初始化、百分比转脉宽、写 CCR、停止。
 */

#include "c615_simple.h"
#include "tim.h"

/** 驱动是否已完成初始化。 */
static uint8_t s_c615_initialized;

/**
 * @brief 根据电机编号取得对应的 TIM1 通道。
 *
 * @param motor 左电机或右电机。
 * @param out_channel 输出 HAL TIM 通道常量。
 *
 * @return true 表示编号合法；false 表示参数非法。
 */
static bool C615Simple_GetTimChannel(C615SimpleMotor motor,
                                     uint32_t *out_channel)
{
    if (out_channel == 0)
    {
        return false;
    }

    if (motor == C615_SIMPLE_LEFT)
    {
        *out_channel = TIM_CHANNEL_1;
        return true;
    }

    if (motor == C615_SIMPLE_RIGHT)
    {
        *out_channel = TIM_CHANNEL_3;
        return true;
    }

    return false;
}

/**
 * @brief 把 0～100% 油门线性转换为 PWM 高电平宽度。
 *
 * @param percent 油门百分比，范围 0～100。
 *
 * @return PWM 高电平宽度，单位 us。
 *
 * 映射示例：
 *   0%   -> 1000 us
 *   10%  -> 1100 us
 *   50%  -> 1500 us
 *   100% -> 2000 us
 */
static uint16_t C615Simple_PercentToPulse(uint8_t percent)
{
    uint32_t pulse_range;
    uint32_t pulse_us;

    pulse_range = C615_SIMPLE_MAX_PULSE_US - C615_SIMPLE_MIN_PULSE_US;
    pulse_us = C615_SIMPLE_MIN_PULSE_US +
               (pulse_range * (uint32_t)percent) / 100U;

    return (uint16_t)pulse_us;
}

/**
 * @brief 把指定脉宽写入对应 TIM1 比较寄存器。
 *
 * @param motor    左电机或右电机。
 * @param pulse_us PWM 高电平宽度，单位 us。
 *
 * @return true 表示写入成功；false 表示电机编号非法。
 */
static bool C615Simple_WritePulse(C615SimpleMotor motor,
                                  uint16_t pulse_us)
{
    uint32_t channel;

    if (!C615Simple_GetTimChannel(motor, &channel))
    {
        return false;
    }

    __HAL_TIM_SET_COMPARE(&htim1, channel, pulse_us);
    return true;
}

/**
 * @brief 初始化两路 PWM，并让 C615 在最小油门下完成解锁。
 */
bool C615Simple_Init(void)
{
    s_c615_initialized = 0U;

    /* 先写最小脉宽，再启动PWM，避免启动瞬间出现非零油门。 */
    __HAL_TIM_SET_COMPARE(&htim1,
                          TIM_CHANNEL_1,
                          C615_SIMPLE_MIN_PULSE_US);
    __HAL_TIM_SET_COMPARE(&htim1,
                          TIM_CHANNEL_3,
                          C615_SIMPLE_MIN_PULSE_US);

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
    {
        return false;
    }

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK)
    {
        /* 第二路启动失败时关闭第一路，避免只启动了一半。 */
        (void)HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
        return false;
    }

    /* 保持最小油门，等待两只电调完成上电识别和解锁。 */
    HAL_Delay(C615_SIMPLE_ARMING_DELAY_MS);

    s_c615_initialized = 1U;
    C615Simple_StopAll();
    return true;
}

/**
 * @brief 设置一只电机的百分比油门并立即更新 CCR。
 */
bool C615Simple_SetPercent(C615SimpleMotor motor, uint8_t percent)
{
    if (s_c615_initialized == 0U)
    {
        return false;
    }

    if (percent > 100U)
    {
        return false;
    }

    return C615Simple_WritePulse(motor,
                                 C615Simple_PercentToPulse(percent));
}

/**
 * @brief 同时设置左右两路油门。
 */
bool C615Simple_SetBothPercent(uint8_t left_percent,
                               uint8_t right_percent)
{
    if (s_c615_initialized == 0U)
    {
        return false;
    }

    if ((left_percent > 100U) || (right_percent > 100U))
    {
        return false;
    }

    if (!C615Simple_SetPercent(C615_SIMPLE_LEFT, left_percent))
    {
        return false;
    }

    return C615Simple_SetPercent(C615_SIMPLE_RIGHT, right_percent);
}

/**
 * @brief 让指定电机回到最小油门。
 */
void C615Simple_Stop(C615SimpleMotor motor)
{
    if (s_c615_initialized == 0U)
    {
        return;
    }

    (void)C615Simple_WritePulse(motor, C615_SIMPLE_MIN_PULSE_US);
}

/**
 * @brief 让左右两只电机都回到最小油门。
 */
void C615Simple_StopAll(void)
{
    if (s_c615_initialized == 0U)
    {
        return;
    }

    (void)C615Simple_WritePulse(C615_SIMPLE_LEFT,
                                C615_SIMPLE_MIN_PULSE_US);
    (void)C615Simple_WritePulse(C615_SIMPLE_RIGHT,
                                C615_SIMPLE_MIN_PULSE_US);
}
