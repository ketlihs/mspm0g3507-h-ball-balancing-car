/**
 * @file balance.h
 * @brief H题平衡杆(摆杆倾角调节机构) PID 闭环控制
 *
 * 控制结构 (与简历口径一致):
 *   主反馈: MaixCam 识别的钢球位置偏差 ball_error (正=钢球偏右)
 *   前馈项: 小车加减速/转弯引起的惯性扰动, 由编码器速度差分与 MPU6050 横滚角估计
 *   闭环输出: 舵机目标倾角 -> 舵机角度, 动态调节轨道倾角抵消扰动,
 *             把钢球维持在轨道目标位置附近。
 *
 * 物理方向约定:
 *   ball_error > 0 表示钢球在轨道中心右侧, 需要抬高轨道右端(或降低左端)
 *   使钢球向左滚回中心; 具体方向由 BALANCE_SERVO_DIR 符号切换 (+1/-1)。
 *   BALANCE_FF_ACCEL_DIR 同理用于加减速前馈方向切换。
 */
#ifndef BALANCE_H
#define BALANCE_H

#include <stdint.h>

/**
 * @brief 复位平衡控制器状态 (积分/微分/丢球计时清零, 舵机回中位)
 */
void balance_reset(void);

/**
 * @brief 平衡杆单周期控制 (建议 10ms 周期调用, 与循迹同频)
 *
 * @param ball_error   钢球相对轨道中心的偏差 (MaixCam, 单位像素, 正=偏右)
 * @param ball_found   1=MaixCam 识别到钢球, 0=丢球
 * @param car_accel    小车纵向加速度估计 (mm/s^2, 正=加速)
 * @param car_roll     MPU6050 横滚角 (deg, 用于侧倾扰动前馈, 可为 0)
 * @return 当前舵机目标角度 (deg, 90° 为中位)
 */
float balance_update(int ball_error, uint8_t ball_found, float car_accel, float car_roll);

/**
 * @brief 获取当前钢球位置误差 (供 OLED/串口显示)
 */
int balance_get_ball_error(void);

/**
 * @brief 获取上一次输出的倾角 (deg, 相对水平)
 */
float balance_get_tilt(void);

/**
 * @brief 判断平衡环是否处于有效闭环 (丢球超时会退化为回中位保护)
 */
uint8_t balance_is_active(void);

#endif /* BALANCE_H */
