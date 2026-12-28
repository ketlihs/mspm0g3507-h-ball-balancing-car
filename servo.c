/**
 * @file servo.c
 * @brief H题平衡杆舵机驱动实现
 *
 * 复用用户已在 09_PWM_SERVO 工程验证过的 TIMG7 PWM 方案:
 *   BUSCLK(80MHz) / 8 / (99+1) = 100kHz, period=2000 -> 50Hz
 * 本工程将该通道从 PA27(已被灰度ADC占用)迁移到空闲的 PA18。
 */
#include "servo.h"

static float servo_current_angle = SERVO_NEUTRAL_ANGLE;

static uint16_t servo_angle_to_ticks(float angle_deg)
{
    float ticks;

    if (angle_deg < SERVO_ANGLE_MIN) angle_deg = SERVO_ANGLE_MIN;
    if (angle_deg > SERVO_ANGLE_MAX) angle_deg = SERVO_ANGLE_MAX;

    /* 0°->50, 180°->250, 线性映射 */
    ticks = (float)SERVO_PULSE_MIN_TICKS +
            (angle_deg / (SERVO_ANGLE_MAX - SERVO_ANGLE_MIN)) *
            (float)(SERVO_PULSE_MAX_TICKS - SERVO_PULSE_MIN_TICKS);

    if (ticks < SERVO_PULSE_MIN_TICKS) ticks = (float)SERVO_PULSE_MIN_TICKS;
    if (ticks > SERVO_PULSE_MAX_TICKS) ticks = (float)SERVO_PULSE_MAX_TICKS;

    return (uint16_t)(ticks + 0.5f);
}

void servo_init(void)
{
    /* SYSCFG_DL_SERVO_init() 已在 SYSCFG_DL_init() 中完成时钟/引脚/CC 配置 */
    DL_Timer_startCounter(SERVO_INST);
    servo_current_angle = SERVO_NEUTRAL_ANGLE;
    DL_Timer_setCaptureCompareValue(SERVO_INST, SERVO_PULSE_MID_TICKS, GPIO_SERVO_C1_IDX);
}

void servo_set_angle(float angle_deg)
{
    uint16_t ticks = servo_angle_to_ticks(angle_deg);

    servo_current_angle = angle_deg;
    DL_Timer_setCaptureCompareValue(SERVO_INST, ticks, GPIO_SERVO_C1_IDX);
}

void servo_set_tilt(float tilt_deg)
{
    servo_set_angle(SERVO_NEUTRAL_ANGLE + tilt_deg);
}

void servo_to_neutral(void)
{
    servo_set_angle(SERVO_NEUTRAL_ANGLE);
}

float servo_get_angle(void)
{
    return servo_current_angle;
}
