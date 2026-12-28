/**
 * @file servo.h
 * @brief H题平衡杆舵机驱动 (TIMG7.CCP1 / PA18, 50Hz PWM)
 *
 * 舵机控制信号: 50Hz (20ms周期), 脉宽 0.5ms~2.5ms 对应 0°~180°。
 * TIMG7 时钟 100kHz (10us/tick), 周期 2000 tick = 20ms。
 *   0°   -> 50 tick  (0.5ms)
 *   90°  -> 150 tick (1.5ms, 中位, 平衡轨道水平)
 *   180° -> 250 tick (2.5ms)
 *
 * 引脚 PA18 (IOMUX_PINCM40_PF_TIMG7_CCP1) 由 SysConfig 配置,
 * 与循迹/电机/ADC/MPU6050/OLED/UART 所用引脚均无冲突。
 */
#ifndef SERVO_H
#define SERVO_H

#include "ti_msp_dl_config.h"

#define SERVO_PWM_PERIOD_TICKS   2000U    /* 100kHz * 20ms = 2000 */
#define SERVO_PULSE_MIN_TICKS    50U      /* 0.5ms  -> 0° */
#define SERVO_PULSE_MID_TICKS    150U     /* 1.5ms  -> 90° (中位) */
#define SERVO_PULSE_MAX_TICKS    250U     /* 2.5ms  -> 180° */
#define SERVO_NEUTRAL_ANGLE      90.0f    /* 平衡杆水平对应的舵机角度 */
#define SERVO_ANGLE_MIN          0.0f
#define SERVO_ANGLE_MAX          180.0f

/**
 * @brief 舵机初始化: 启动 TIMG7 并输出中位(90°)
 */
void servo_init(void);

/**
 * @brief 设置舵机角度 (0°~180°, 自动限幅)
 * @param angle_deg 目标角度, 90° 为平衡轨道水平中位
 */
void servo_set_angle(float angle_deg);

/**
 * @brief 设置平衡杆相对中位的倾角
 * @param tilt_deg 相对水平的倾角(度), 正值/负值方向由机械安装决定
 */
void servo_set_tilt(float tilt_deg);

/**
 * @brief 舵机回中位 (平衡杆水平)
 */
void servo_to_neutral(void);

/**
 * @brief 获取当前舵机角度
 */
float servo_get_angle(void);

#endif /* SERVO_H */
