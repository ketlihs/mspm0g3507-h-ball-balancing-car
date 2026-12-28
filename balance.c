/**
 * @file balance.c
 * @brief H题平衡杆 PID 闭环实现
 *
 * 控制律 (10ms 周期):
 *   tilt = Kp*e + Ki*∫e + Kd*(e - e_last)
 *          + Kff_accel * car_accel     // 抵消小车加减速惯性扰动
 *          + Kff_roll  * car_roll      // 抵消转弯/侧倾扰动
 *   servo_angle = 90° + tilt * BALANCE_SERVO_DIR
 *
 * 保护:
 *   - 积分限幅抗饱和
 *   - 倾角限幅防止舵机打到底
 *   - 丢球超时后缓慢回中位, 避免钢球冲出轨道
 */
#include "balance.h"
#include "servo.h"
#include "tracking_params.h"

static float balance_integral = 0.0f;
static float balance_last_error = 0.0f;
static float balance_last_tilt = 0.0f;
static int   balance_last_ball_error = 0;
static uint16_t balance_lost_ms = 0;
static uint8_t  balance_active = 0;

static float balance_clamp(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void balance_reset(void)
{
    balance_integral = 0.0f;
    balance_last_error = 0.0f;
    balance_last_tilt = 0.0f;
    balance_last_ball_error = 0;
    balance_lost_ms = 0;
    balance_active = 0;
    servo_to_neutral();
}

float balance_update(int ball_error, uint8_t ball_found, float car_accel, float car_roll)
{
    float e = (float)ball_error;
    float proportional;
    float derivative;
    float feedforward;
    float tilt;
    const float dt = BALANCE_CONTROL_PERIOD_MS / 1000.0f;

    balance_last_ball_error = ball_error;

    if (!ball_found) {
        /* 丢球保护: 超时后积分清零、倾角缓慢回中位 */
        if (balance_lost_ms < 0xFFFFU) {
            balance_lost_ms += BALANCE_CONTROL_PERIOD_MS;
        }
        if (balance_lost_ms >= BALANCE_LOST_TIMEOUT_MS) {
            balance_active = 0;
            balance_integral = 0.0f;
            balance_last_error = 0.0f;
            balance_last_tilt -= BALANCE_NEUTRAL_RETURN_STEP;
            if (balance_last_tilt < 0.0f) balance_last_tilt = 0.0f;
            servo_set_tilt(balance_last_tilt * BALANCE_SERVO_DIR);
            return servo_get_angle();
        }
        /* 短暂丢球(<=超时): 保持上一倾角, 不积分, 避免误动作 */
        servo_set_tilt(balance_last_tilt * BALANCE_SERVO_DIR);
        return servo_get_angle();
    }

    balance_lost_ms = 0;
    balance_active = 1;

    /* PID 三项 */
    balance_integral += e * dt;
    balance_integral = balance_clamp(balance_integral,
                                     -BALANCE_INTEGRAL_MAX, BALANCE_INTEGRAL_MAX);

    proportional = BALANCE_KP * e;
    derivative   = BALANCE_KD * (e - balance_last_error) / dt;
    balance_last_error = e;

    /* 前馈: 加减速与侧倾扰动, 提前给倾角补偿以抑制钢球惯性滚动 */
    feedforward = BALANCE_KFF_ACCEL * car_accel * BALANCE_FF_ACCEL_DIR
                + BALANCE_KFF_ROLL  * car_roll;

    tilt = proportional + BALANCE_KI * balance_integral + derivative + feedforward;
    tilt = balance_clamp(tilt, -BALANCE_TILT_MAX, BALANCE_TILT_MAX);

    /* 倾角变化率限幅, 防止舵机突变把钢球甩出 */
    {
        float max_step = BALANCE_TILT_SLEW_RATE * dt;
        tilt = balance_clamp(tilt,
                             balance_last_tilt - max_step,
                             balance_last_tilt + max_step);
    }
    balance_last_tilt = tilt;

    servo_set_tilt(tilt * BALANCE_SERVO_DIR);
    return servo_get_angle();
}

int balance_get_ball_error(void)
{
    return balance_last_ball_error;
}

float balance_get_tilt(void)
{
    return balance_last_tilt;
}

uint8_t balance_is_active(void)
{
    return balance_active;
}
