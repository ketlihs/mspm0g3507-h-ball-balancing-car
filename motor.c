#include "motor.h"
#include "delay.h"
#include "mpu_port.h"
#include <math.h>

/**
 * @brief 初始化指定电机
 * @param motor_id 电机编号(1/2)
 */
/**
 * @brief 初始化指定电机, 开启TB6612总使能STBY
 * @param motor_id 电机编号(1/2)
 */
void motor_init(uint8_t motor_id)
{
     DL_GPIO_setPins(DC_MOTOR_STBY_PORT, DC_MOTOR_STBY_PIN); // 开启TB6612总使能
     if(motor_id==1)
     {
          DL_GPIO_setPins(DC_MOTOR_AIN1_PORT,DC_MOTOR_AIN1_PIN); // AIN1高电平
          DL_GPIO_setPins(DC_MOTOR_AIN2_PORT,DC_MOTOR_AIN2_PIN); // AIN2高电平 → 制动
          DL_Timer_setCaptureCompareValue(PWMAB_INST, 0,GPIO_PWMAB_C0_IDX); // PWM占空比设为0（数值越大越快）
     }
     else if(motor_id==2)
     {
          DL_GPIO_setPins(DC_MOTOR_BIN2_PORT,DC_MOTOR_BIN2_PIN); // BIN1高电平
          DL_GPIO_setPins(DC_MOTOR_BIN1_PORT,DC_MOTOR_BIN1_PIN); // BIN2高电平 → 制动
          DL_Timer_setCaptureCompareValue(PWMAB_INST, 0,GPIO_PWMAB_C1_IDX); // PWM占空比设为0
     }
     DL_Timer_startCounter(PWMAB_INST); // 开启PWM定时器

     DL_Timer_setLoadValue(MOTOR_PID_INST, 7999U);
     DL_Timer_startCounter(MOTOR_PID_INST); // 启动编码器定时器
     NVIC_EnableIRQ(MOTOR_PID_INST_INT_IRQN); // 使能编码器中断
}

/**
 * @brief 限幅函数，防止占空比超限
 * @param duty 输入占空比
 * @return 限幅后的占空比（最大4000）
 */
/**
 * @brief 限幅函数, 防止PWM占空比超限(最大4000)
 */
int limit_duty(int duty)
{
     if(duty>PWM_DUTY_MAX)
     {
          duty=PWM_DUTY_MAX;
     }
     if(duty<0)
     {
          duty=0;
     }
     return duty;
}

/**
 * @brief 设置电机PWM占空比（控制速度） 
 * @param motor_id 电机编号(1/2)
 * @param duty 占空比值（0~4000）
 */
/**
 * @brief 设置电机PWM占空比 (0~4000对应0~100%%)
 */
void motor_set_duty(uint8_t motor_id,uint32_t duty)
{
     duty=limit_duty(duty);
     if(motor_id==1)
     {
          DL_Timer_setCaptureCompareValue(PWMAB_INST, duty,GPIO_PWMAB_C0_IDX); // 设置电机1占空比
     }
     else if (motor_id == 2)
     {
          DL_Timer_setCaptureCompareValue(PWMAB_INST, duty,GPIO_PWMAB_C1_IDX); // 设置电机2占空比
     }
}

/**
 * @brief 设置电机方向
 * @param motor_id 电机编号(1/2)
 * @param direction 方向: 0-制动, 1-正转, 2-反转
 */
/**
 * @brief 设置电机方向
 * @param direction 0=制动, 1=正转, 2=反转
 */
void motor_set_direction(uint8_t motor_id,uint8_t direction)
{
     if(motor_id==1)
     {
          if(direction==0)
          {
               DL_GPIO_setPins(DC_MOTOR_AIN1_PORT,DC_MOTOR_AIN1_PIN); // AIN1高
               DL_GPIO_setPins(DC_MOTOR_AIN2_PORT,DC_MOTOR_AIN2_PIN); // AIN2高 → 制动
          }
          else if(direction==1)
          {
               DL_GPIO_setPins(DC_MOTOR_AIN1_PORT,DC_MOTOR_AIN1_PIN); // AIN1高
               DL_GPIO_clearPins(DC_MOTOR_AIN2_PORT,DC_MOTOR_AIN2_PIN); // AIN2低 → 正转
          }
          else if(direction==2)
          {
               DL_GPIO_clearPins(DC_MOTOR_AIN1_PORT,DC_MOTOR_AIN1_PIN); // AIN1低
               DL_GPIO_setPins(DC_MOTOR_AIN2_PORT,DC_MOTOR_AIN2_PIN); // AIN2高 → 反转
          }
     }
     else if (motor_id == 2)
     {
             if(direction==0)
          {
               DL_GPIO_setPins(DC_MOTOR_BIN2_PORT,DC_MOTOR_BIN2_PIN); // BIN1高
               DL_GPIO_setPins(DC_MOTOR_BIN1_PORT,DC_MOTOR_BIN1_PIN); // BIN2高 → 制动
          }
          else if(direction==1)
          {
               DL_GPIO_setPins(DC_MOTOR_BIN2_PORT,DC_MOTOR_BIN2_PIN); // BIN1高
               DL_GPIO_clearPins(DC_MOTOR_BIN1_PORT,DC_MOTOR_BIN1_PIN); // BIN2低 → 正转
          }
          else if(direction==2)
          {
               DL_GPIO_clearPins(DC_MOTOR_BIN2_PORT,DC_MOTOR_BIN2_PIN); // BIN1低
               DL_GPIO_setPins(DC_MOTOR_BIN1_PORT,DC_MOTOR_BIN1_PIN); // BIN2高 → 反转
          }
     }
}

extern uint32_t counter_1_A;
extern uint32_t counter_2_A;
float speed_1=0.0; // 电机1当前速度(mm/s, 由PID定时器每10ms更新)
float speed_2=0.0; // 电机2当前速度(mm/s)
float total_distance = 0.0; // 累计总里程(mm, 每10ms累加)
static float car_last_avg_speed = 0.0f; // 上周期平均轮速(mm/s), 用于加速度估计
static float car_accel_mm_s2 = 0.0f;    // 小车纵向加速度估计(mm/s^2), 供平衡杆前馈

/**
 * @brief 计算电机实时速度（周期10ms）
 * @param motor_id 电机编号(1/2)
 */
/**
 * @brief 根据编码器脉冲计算电机实时速度
 * 公式: speed = 脉冲数/编码器线数 * PI * 轮径 * 100(10ms→1s)
 */
void caculate_speed(uint8_t motor_id)
{
     if(motor_id==1)
     {
          // 轮速(mm/s) = (脉冲数/编码器线数) * PI * 轮径 * 100（10ms→1s）
          speed_1=(float)counter_1_A/MOTOR_BIANMAQI *PI * MOTOR_WHEEL_D*100;
          counter_1_A=0; // 计算完重置计数器
     }
     else if (motor_id == 2)
     {
          speed_2=(float)counter_2_A/MOTOR_BIANMAQI *PI * MOTOR_WHEEL_D*100;
          counter_2_A=0;
     }
}


int PWM_1_duty = 500; // 电机1当前PWM(初始500, PID在此基础上增减)
float target_speed_1 = 0; // 电机1目标速度(mm/s)
float last_error_1 = 0;  // 电机1上次误差
float current_error_1 = 0; // 电机1当前误差

int PWM_2_duty = 500; // 电机2当前PWM
float target_speed_2 = 0; // 电机2目标速度
float last_error_2 = 0; // 电机2上次偏差
float current_error_2 = 0; // 电机2当前偏差

float yaw_rate = 0;        // 偏航角速度(°/s)，main.c写入，interrupt读取
float yaw_damping_kd = YAW_DAMPING_KD; // 陀螺仪阻尼系数，需实测调整
// Raw gyro control state: use GYRO_Z integration for yaw when DMP is unstable.
float car_gyro_yaw = 0.0f;                  // Integrated yaw, range -180..180 deg
float car_gyro_rate = 0.0f;                 // Current Z-axis gyro rate, deg/s
static float car_gyro_z_bias = 0.0f;        // Z-axis zero bias calibrated at rest
static uint8_t car_gyro_ready = 0;          // 1 = raw gyro initialized and calibrated
static float car_heading_last_error = 0.0f; // Last heading error for PD damping

/**
 * @brief 电机PI速度闭环控制
 * @param motor_id 电机编号(1/2)
 */
/**
 * @brief PI速度闭环控制(10ms执行一次)
 * PWM += kp*(本次-上次) + ki*本次
 */
void DC_MOTOR_PID(uint8_t motor_id)
{     float error=0.0;
     if(motor_id==1)
     {
          error=target_speed_1-speed_1; // 计算偏差 = 目标速度 - 实际速度
          current_error_1=error;
          // PI控制: 输出 += kp*(当前偏差-上次偏差) + ki*当前偏差
          PWM_1_duty += (int)(PID_KP * (current_error_1-last_error_1) + PID_KI * (current_error_1));
          last_error_1 = current_error_1;
          PWM_1_duty=limit_duty(PWM_1_duty);
          motor_set_duty(motor_id,PWM_1_duty);
     }
     if(motor_id==2)
     {
          error=target_speed_2-speed_2;
          current_error_2=error;
          PWM_2_duty += (int)(PID_KP * (current_error_2-last_error_2) + PID_KI * (current_error_2));
          last_error_2 = current_error_2;
          PWM_2_duty=limit_duty(PWM_2_duty);
          motor_set_duty(motor_id,PWM_2_duty);
     }
}

/**
 * @brief PID定时器中断(10ms) - 计算速度 + 累计里程
 *        占空比由 motorPidSetSpeed 直接控制
 */
void MOTOR_PID_INST_IRQHandler()
{
      switch (DL_Timer_getPendingInterrupt(MOTOR_PID_INST))
    {
     case DL_TIMER_IIDX_LOAD:
     {
        float avg_speed;
        caculate_speed(1);
        caculate_speed(2);
        /* 周期10ms: 里程 += 平均速度 * 0.01s */
        avg_speed = (speed_1 + speed_2) * 0.5f;
        total_distance += avg_speed * 0.01f;
        /* 加速度估计: (本周期平均速度 - 上周期) / 0.01s, 一阶低通抑制编码器差分噪声 */
        {
            float raw_accel = (avg_speed - car_last_avg_speed) * 100.0f;
            car_accel_mm_s2 = 0.75f * car_accel_mm_s2 + 0.25f * raw_accel;
        }
        car_last_avg_speed = avg_speed;
        break;
     }

    default:
        break;
    }
}

/**
 * @brief 设置左右轮目标速度（正数前进，负数后退，0停止）
 * @param left_speed  左轮速度(mm/s)，正=前进，负=后退，±0.5以内=制动
 * @param right_speed 右轮速度(mm/s)，正=前进，负=后退，±0.5以内=制动
 * @note  自动管理方向和速度限幅。左轮=电机1，右轮=电机2
 */
/**
 * @brief 设置左右轮目标速度, 自动方向 + 直接控制占空比
 * @param left_speed  左轮mm/s, +=前进 -=后退
 * @param right_speed 右轮mm/s
 */
void motorPidSetSpeed(float left_speed, float right_speed)
{
    // 限幅
    if(left_speed > MAX_SPEED)  left_speed = MAX_SPEED;
    if(left_speed < -MAX_SPEED) left_speed = -MAX_SPEED;
    if(right_speed > MAX_SPEED)  right_speed = MAX_SPEED;
    if(right_speed < -MAX_SPEED) right_speed = -MAX_SPEED;

    // 左轮：正值前进，负值后退，近零制动
    if(left_speed > 0.5f) {
        motor_set_direction(1, 1);   // 正转
        target_speed_1 = left_speed;
        PWM_1_duty = limit_duty((int)(left_speed / (float)MAX_SPEED * PWM_DUTY_MAX));
    }
    else if(left_speed < -0.5f) {
        motor_set_direction(1, 2);   // 反转
        target_speed_1 = -left_speed;
        PWM_1_duty = limit_duty((int)(-left_speed / (float)MAX_SPEED * PWM_DUTY_MAX));
    }
    else {
        motor_set_direction(1, 0);   // 制动
        target_speed_1 = 0;
        PWM_1_duty = 0;
    }
    motor_set_duty(1, PWM_1_duty);

    // 右轮
    if(right_speed > 0.5f) {
        motor_set_direction(2, 1);
        target_speed_2 = right_speed;
        PWM_2_duty = limit_duty((int)(right_speed / (float)MAX_SPEED * PWM_DUTY_MAX));
    }
    else if(right_speed < -0.5f) {
        motor_set_direction(2, 2);
        target_speed_2 = -right_speed;
        PWM_2_duty = limit_duty((int)(-right_speed / (float)MAX_SPEED * PWM_DUTY_MAX));
    }
    else {
        motor_set_direction(2, 0);
        target_speed_2 = 0;
        PWM_2_duty = 0;
    }
    motor_set_duty(2, PWM_2_duty);

    // 重置PID误差
    last_error_1 = 0; current_error_1 = 0;
    last_error_2 = 0; current_error_2 = 0;
}

/**
 * @brief 直角转弯（原地坦克调头）
 * @param dir 方向: 0=左转90°, 1=右转90°
 * @note  内部调用motorPidSetSpeed自动控制方向和速度
 *        delay_ms(600)需根据实测调整
 */
/**
 * @brief 原地坦克调头
 * @param dir 0=左转, 1=右转
 */
// void motor_right_angle_turn(uint8_t dir)
// {
//     if(dir == 0)                     // 左转90°
//         motorPidSetSpeed(-250, 250); // 左轮后退，右轮前进
//     else                             // 右转90°
//         motorPidSetSpeed(250, -250); // 左轮前进，右轮后退

//     delay_ms(600);                   // 旋转时间（需实测）
//     motorPidSetSpeed(0, 0);      // 恢复直行
//}

/**
 * @brief 左转（差速转弯，非原地旋转），调用一次转一次
 * @note 左轮减速/右轮保持前进 → 向左转弯，结束后自动停止
 */
void motor_turn_left(void)
{
    motorPidSetSpeed(-200, 200); // 左轮慢、右轮快 → 左转
    delay_ms(500);               // 转弯持续时间（需实测调整）
    motorPidSetSpeed(0, 0);     // 停止
}

/**
 * @brief 右转（差速转弯，非原地旋转），调用一次转一次
 * @note 右轮减速/左轮保持前进 → 向右转弯，结束后自动停止
 */
void motor_turn_right(void)
{
    motorPidSetSpeed(200, -200); // 左轮快、右轮慢 → 右转
    delay_ms(500);               // 转弯持续时间（需实测调整）
    motorPidSetSpeed(0, 0);     // 停止
}




// ==================== 7路循迹控制（边路强力纠偏，中心柔和） ====================

static int tracking_prev_angle = 0;
static float tracking_heading_last_error = 0.0f;
static float tracking_heading_last_target = 0.0f;
static float tracking_visual_last_error = 0.0f;

static int tracking_calc_angle_7ch(unsigned char digtal7, int *active_count_out)
{
    static const int weights[7] = {-6, -4, -2, 0, 2, 4, 6};
    int active_count = 0;
    int weighted_sum = 0;
    int angle;

    for (int i = 0; i < 7; i++) {
        if (digtal7 & (1 << i)) {
            active_count++;
            weighted_sum += weights[i];
        }
    }

    if (active_count > 0) {
        angle = weighted_sum / active_count;
        tracking_prev_angle = angle;
    } else {
        angle = tracking_prev_angle;
    }

    if (angle > TRACKING_ANGLE_MAX)  angle = TRACKING_ANGLE_MAX;
    if (angle < -TRACKING_ANGLE_MAX) angle = -TRACKING_ANGLE_MAX;

    if (active_count_out) {
        *active_count_out = active_count;
    }

    return angle;
}

static float tracking_line_diff_from_angle(int angle, float base_speed)
{
    int abs_angle = angle > 0 ? angle : -angle;
    float kp_eff = TRACKING_KP;
    float diff;

    if (abs_angle > TRACKING_EDGE_THRESH) {
        kp_eff = TRACKING_KP * TRACKING_EDGE_GAIN;
    }

    diff = kp_eff * (float)angle * base_speed;

    if (yaw_rate > YAW_RATE_THRESHOLD || yaw_rate < -YAW_RATE_THRESHOLD) {
        float damp_scale = 1.0f - YAW_DAMP_SCALE * (float)abs_angle;
        if (damp_scale < 0.0f) damp_scale = 0.0f;
        diff -= yaw_damping_kd * yaw_rate * damp_scale;
    }

    return diff;
}

static float tracking_limit_heading_diff(float diff, float base_speed)
{
    float diff_limit = base_speed * TRACKING_HEADING_DIFF_RATIO_MAX;

    if (diff_limit > TRACKING_HEADING_DIFF_MAX) {
        diff_limit = TRACKING_HEADING_DIFF_MAX;
    }
    if (diff > diff_limit) {
        return diff_limit;
    }
    if (diff < -diff_limit) {
        return -diff_limit;
    }
    return diff;
}

static void tracking_apply_speed_diff(float base_speed, float diff)
{
    float left_speed  = base_speed + diff;
    float right_speed = base_speed - diff;
    float min_speed = base_speed * TRACKING_MIN_SPEED_RATIO;
    float max_speed = base_speed * TRACKING_MAX_SPEED_RATIO;

    if (max_speed > (float)MAX_SPEED) max_speed = (float)MAX_SPEED;

    if (left_speed < min_speed) left_speed = min_speed;
    else if (left_speed > max_speed) left_speed = max_speed;
    if (right_speed < min_speed) right_speed = min_speed;
    else if (right_speed > max_speed) right_speed = max_speed;

    left_speed  -= TRACKING_WHEEL_BIAS;
    right_speed += TRACKING_WHEEL_BIAS;

    motorPidSetSpeed(left_speed, right_speed);
}

void tracking_reset_visual_control(void)
{
    tracking_visual_last_error = 0.0f;
}

void tracking_control_visual(int error, float base_speed)
{
    float current_error = (float) error;
    float diff = VISION_TRACKING_KP * current_error +
                 VISION_TRACKING_KD * (current_error - tracking_visual_last_error);

    tracking_visual_last_error = current_error;

    if (diff > VISION_TRACKING_TURN_MAX) {
        diff = VISION_TRACKING_TURN_MAX;
    } else if (diff < -VISION_TRACKING_TURN_MAX) {
        diff = -VISION_TRACKING_TURN_MAX;
    }

    tracking_apply_speed_diff(base_speed, diff);
}

/**
 * @brief 7路循迹控制函数
 * @param digtal7  8路数字信号（已异或，bit=1=黑线），仅用bit0~bit6
 * @param base_speed  基础速度(mm/s)，龟速起步建议90
 *
 *  角度映射(7路): [-6, -4, -2, 0, 2, 4, 6]
 *  设计思路：
 *   - 中心偏差(|angle|<=3): 柔和修正，防抖动
 *   - 边路偏差(|angle|>=4): 增益x1.5，强力拉回中心
 *   - 两轮始终前进，不反转不停车，走斜前方弧线回收
 */
void tracking_control_7ch(unsigned char digtal7, float base_speed)
{
    int angle = tracking_calc_angle_7ch(digtal7, 0);
    float diff = tracking_line_diff_from_angle(angle, base_speed);

    tracking_apply_speed_diff(base_speed, diff);
}

void tracking_control_7ch_heading(unsigned char digtal7, float base_speed, float *target_yaw, float current_yaw)
{
    int active_count = 0;
    int angle = tracking_calc_angle_7ch(digtal7, &active_count);
    int abs_angle = angle > 0 ? angle : -angle;
    float diff = tracking_line_diff_from_angle(angle, base_speed);
    float heading_diff = 0.0f;

    if (target_yaw == 0) {
        tracking_apply_speed_diff(base_speed, diff);
        return;
    }

    {
        float target_change = car_yaw_error(*target_yaw, tracking_heading_last_target);
        if (target_change > 1.0f || target_change < -1.0f) {
            tracking_heading_last_error = 0.0f;
            tracking_heading_last_target = *target_yaw;
        }
    }

    if (active_count > 0 && abs_angle > TRACKING_HEADING_STRAIGHT_ANGLE) {
        *target_yaw = current_yaw;
        tracking_heading_last_error = 0.0f;
        tracking_heading_last_target = *target_yaw;
    } else {
        float error = car_yaw_error(*target_yaw, current_yaw);
        heading_diff = TRACKING_HEADING_KP * error +
                       TRACKING_HEADING_KD * (error - tracking_heading_last_error);
        heading_diff *= HEADING_DIRECTION_SIGN;
        heading_diff = tracking_limit_heading_diff(heading_diff, base_speed);
        tracking_heading_last_error = error;
    }

    tracking_apply_speed_diff(base_speed, diff + heading_diff);
}

float car_normalize_yaw(float angle)
{
    while (angle > 180.0f) {
        angle -= 360.0f;
    }
    while (angle < -180.0f) {
        angle += 360.0f;
    }
    return angle;
}

float car_yaw_error(float target_yaw, float current_yaw)
{
    return car_normalize_yaw(target_yaw - current_yaw);
}

static float car_abs_float(float value)
{
    return value >= 0.0f ? value : -value;
}

static float car_limit_turn_speed(float speed)
{
    if (speed > TURN_SPEED_MAX) {
        speed = TURN_SPEED_MAX;
    } else if (speed < -TURN_SPEED_MAX) {
        speed = -TURN_SPEED_MAX;
    }

    if (speed > 0.0f && speed < TURN_SPEED_MIN) {
        speed = TURN_SPEED_MIN;
    } else if (speed < 0.0f && speed > -TURN_SPEED_MIN) {
        speed = -TURN_SPEED_MIN;
    }

    return speed;
}

static uint8_t car_read_yaw(float *current_yaw)
{
    float current_pitch = 0.0f;
    float current_roll = 0.0f;

    for (int retry = 0; retry < 20; retry++) {
        if (DMP_Read_Data(&current_pitch, &current_roll, current_yaw) == 0) {
            return 1;
        }
        delay_ms(5);
    }

    return 0;
}

uint8_t car_turn_to_yaw(float target_yaw, uint32_t timeout_ms)
{
    float current_yaw = 0.0f;
    float last_error = 0.0f;
    uint8_t stable_count = 0;
    uint32_t elapsed_ms = 0;

    target_yaw = car_normalize_yaw(target_yaw);

    if (!car_read_yaw(&current_yaw)) {
        motorPidSetSpeed(0, 0);
        return 0;
    }

    last_error = car_yaw_error(target_yaw, current_yaw);

    while (elapsed_ms < timeout_ms) {
        if (car_read_yaw(&current_yaw)) {
            float error = car_yaw_error(target_yaw, current_yaw);
            float turn_speed;

            if (car_abs_float(error) <= TURN_ANGLE_TOLERANCE) {
                stable_count++;
                motorPidSetSpeed(0, 0);
                if (stable_count >= TURN_STABLE_COUNT) {
                    return 1;
                }
            } else {
                stable_count = 0;
                turn_speed = TURN_KP * error + TURN_KD * (error - last_error);
                turn_speed = car_limit_turn_speed(turn_speed) * TURN_DIRECTION_SIGN;
                motorPidSetSpeed(turn_speed, -turn_speed);
            }

            last_error = error;
        }

        delay_ms(10);
        elapsed_ms += 10;
    }

    motorPidSetSpeed(0, 0);
    return 0;
}

uint8_t car_turn_by_yaw(float delta_yaw, uint32_t timeout_ms)
{
    float start_yaw = 0.0f;
    float current_yaw = 0.0f;
    float total_angle = car_abs_float(car_normalize_yaw(delta_yaw));
    float yaw_sign = delta_yaw >= 0.0f ? 1.0f : -1.0f;
    float motor_sign;
    uint32_t elapsed_ms = 0;
    uint8_t direction_checked = 0;
    uint8_t direction_flipped = 0;

    if (total_angle <= TURN_ANGLE_TOLERANCE) {
        motorPidSetSpeed(0, 0);
        return 1;
    }

    if (!car_read_yaw(&start_yaw)) {
        motorPidSetSpeed(0, 0);
        return 0;
    }

    motor_sign = yaw_sign * TURN_DIRECTION_SIGN;

    while (elapsed_ms < timeout_ms) {
        float progress_angle;
        float remaining_angle;
        float turn_speed;

        if (!car_read_yaw(&current_yaw)) {
            motorPidSetSpeed(0, 0);
            return 0;
        }

        progress_angle = car_normalize_yaw(current_yaw - start_yaw) * yaw_sign;
        remaining_angle = total_angle - progress_angle;

        if (!direction_checked && elapsed_ms >= 250) {
            direction_checked = 1;
            if (progress_angle < -1.5f) {
                motor_sign = -motor_sign;
                direction_flipped = 1;
            }
        } else if (direction_checked && !direction_flipped && progress_angle < -8.0f) {
            motor_sign = -motor_sign;
            direction_flipped = 1;
        }

        if (remaining_angle <= TURN_ANGLE_TOLERANCE) {
            motorPidSetSpeed(0, 0);
            delay_ms(80);
            return 1;
        }

        // Slow down near target to reduce inertia overshoot.
        if (remaining_angle < 10.0f) {
            turn_speed = TURN_SPEED_MIN * 0.55f;
        } else if (remaining_angle < 25.0f) {
            turn_speed = TURN_SPEED_MIN * 0.75f;
        } else {
            turn_speed = TURN_KP * remaining_angle;
            if (turn_speed > TURN_SPEED_MAX) {
                turn_speed = TURN_SPEED_MAX;
            }
            if (turn_speed < TURN_SPEED_MIN) {
                turn_speed = TURN_SPEED_MIN;
            }
        }

        motorPidSetSpeed(turn_speed * motor_sign, -turn_speed * motor_sign);

        delay_ms(10);
        elapsed_ms += 10;
    }

    motorPidSetSpeed(0, 0);
    return 0;
}


// MPU6050 raw register addresses: read accel/gyro directly, no DMP.
#define MPU6050_ADDR             0x68
#define MPU6050_PWR_MGMT_1       0x6B
#define MPU6050_SMPLRT_DIV       0x19
#define MPU6050_CONFIG           0x1A
#define MPU6050_GYRO_CONFIG      0x1B
#define MPU6050_ACCEL_XOUT_H     0x3B
#define MPU6050_GYRO_ZOUT_H      0x47
#define MPU6050_GYRO_SENS_2000   16.4f

// Write one MPU6050 register via the verified I2C low-level function.
static uint8_t car_mpu_write_byte(unsigned char reg, unsigned char data)
{
    return MPU_Write_Len(MPU6050_ADDR, reg, 1, &data) == 0;
}

// Init MPU6050 raw mode: wake up, set LPF, set gyro range to +/-2000dps.
static uint8_t car_mpu_raw_init(void)
{
    if (!car_mpu_write_byte(MPU6050_PWR_MGMT_1, 0x80)) return 0;
    delay_ms(100);
    if (!car_mpu_write_byte(MPU6050_PWR_MGMT_1, 0x01)) return 0;
    if (!car_mpu_write_byte(MPU6050_SMPLRT_DIV, 0x09)) return 0;
    if (!car_mpu_write_byte(MPU6050_CONFIG, 0x03)) return 0;
    if (!car_mpu_write_byte(MPU6050_GYRO_CONFIG, 0x18)) return 0;
    delay_ms(50);
    return 1;
}

// Read Z-axis gyro rate; turn angle is integrated from this value.
static uint8_t car_read_gyro_z(float *gyro_z_dps)
{
    unsigned char buf[2] = {0, 0};
    int16_t raw_z;

    if (MPU_Read_Len(MPU6050_ADDR, MPU6050_GYRO_ZOUT_H, 2, buf) != 0) {
        return 0;
    }

    raw_z = (int16_t)((buf[0] << 8) | buf[1]);
    *gyro_z_dps = (float)raw_z / MPU6050_GYRO_SENS_2000;
    return 1;
}

// Calibrate Z-axis bias at rest; keep car still or yaw will drift.
static uint8_t car_calibrate_gyro_z(float *gyro_z_bias)
{
    float sum = 0.0f;
    float gyro_z = 0.0f;
    int count = 0;

    for (int i = 0; i < 80; i++) {
        if (car_read_gyro_z(&gyro_z)) {
            sum += gyro_z;
            count++;
        }
        delay_ms(5);
    }

    if (count < 40) {
        return 0;
    }

    *gyro_z_bias = sum / (float)count;
    return 1;
}


// Raw gyro startup: init MPU6050 and calculate Z-axis bias.
uint8_t car_gyro_begin(void)
{
    if (!car_mpu_raw_init()) {
        car_gyro_ready = 0;
        return 0;
    }

    if (!car_calibrate_gyro_z(&car_gyro_z_bias)) {
        car_gyro_ready = 0;
        return 0;
    }

    car_gyro_yaw = 0.0f;
    car_gyro_rate = 0.0f;
    car_heading_last_error = 0.0f;
    car_gyro_ready = 1;
    return 1;
}

// Reset integrated yaw; often used to treat current heading as 0 deg after a turn.
void car_gyro_reset_yaw(float yaw_deg)
{
    car_gyro_yaw = car_normalize_yaw(yaw_deg);
    car_heading_last_error = 0.0f;
}

// Integrate yaw by fixed dt: yaw += (gyro_z - bias) * dt.
uint8_t car_gyro_update(uint32_t dt_ms)
{
    float gyro_z = 0.0f;

    if (!car_gyro_ready) {
        return 0;
    }

    if (!car_read_gyro_z(&gyro_z)) {
        car_gyro_ready = 0;
        return 0;
    }

    car_gyro_rate = gyro_z - car_gyro_z_bias;
    car_gyro_yaw = car_normalize_yaw(car_gyro_yaw + car_gyro_rate * ((float)dt_ms / 1000.0f));
    return 1;
}

// Read accel axes for OLED pitch/roll display; heading control does not use it.
static uint8_t car_read_accel_raw(int16_t *accel_x, int16_t *accel_y, int16_t *accel_z)
{
    unsigned char buf[6] = {0};

    if (MPU_Read_Len(MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, 6, buf) != 0) {
        return 0;
    }

    *accel_x = (int16_t)((buf[0] << 8) | buf[1]);
    *accel_y = (int16_t)((buf[2] << 8) | buf[3]);
    *accel_z = (int16_t)((buf[4] << 8) | buf[5]);
    return 1;
}

// Update display angles: pitch/roll from accel, yaw from gyro integration.
uint8_t car_update_mpu_angles(float *pitch_out, float *roll_out, float *yaw_out, uint32_t dt_ms)
{
    int16_t accel_x = 0;
    int16_t accel_y = 0;
    int16_t accel_z = 0;
    float ax;
    float ay;
    float az;

    if (!car_gyro_update(dt_ms)) {
        return 0;
    }

    if (!car_read_accel_raw(&accel_x, &accel_y, &accel_z)) {
        return 0;
    }

    ax = (float)accel_x;
    ay = (float)accel_y;
    az = (float)accel_z;

    if (pitch_out) {
        *pitch_out = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2958f;
    }
    if (roll_out) {
        *roll_out = atan2f(ay, az) * 57.2958f;
    }
    if (yaw_out) {
        *yaw_out = car_gyro_yaw;
    }

    return 1;
}

// Limit heading correction speed difference to avoid tank-turn behavior.
static float car_limit_heading_diff(float diff)
{
    if (diff > HEADING_DIFF_MAX) {
        return HEADING_DIFF_MAX;
    }
    if (diff < -HEADING_DIFF_MAX) {
        return -HEADING_DIFF_MAX;
    }
    return diff;
}

// One heading-hold control step: update yaw, then apply left/right speed difference.
uint8_t car_heading_control_gyro(float target_yaw, float base_speed, uint32_t dt_ms)
{
    float error;
    float diff;
    float left_speed;
    float right_speed;
    float diff_limit;
    float min_forward_speed;

    if (!car_gyro_update(dt_ms)) {
        motorPidSetSpeed(0, 0);
        return 0;
    }

    if (base_speed < 0.0f) {
        base_speed = -base_speed;
    }
    if (base_speed > MAX_SPEED) {
        base_speed = MAX_SPEED;
    }

    // Use shortest angle error to avoid taking the long way across +/-180 deg.
    error = car_yaw_error(target_yaw, car_gyro_yaw);
    // PD output becomes wheel speed difference: P pulls back, D damps oscillation.
    diff = HEADING_KP * error + HEADING_KD * (error - car_heading_last_error);
    diff = car_limit_heading_diff(diff) * HEADING_DIRECTION_SIGN;
    car_heading_last_error = error;

    // Correction is limited by absolute max and base-speed ratio.
    diff_limit = base_speed * HEADING_DIFF_RATIO_MAX;
    if (diff_limit > HEADING_DIFF_MAX) {
        diff_limit = HEADING_DIFF_MAX;
    }
    if (diff > diff_limit) {
        diff = diff_limit;
    } else if (diff < -diff_limit) {
        diff = -diff_limit;
    }

    left_speed = base_speed + diff;
    right_speed = base_speed - diff;
    min_forward_speed = base_speed * 0.35f; // Keep both wheels moving forward.

    if (left_speed < min_forward_speed) left_speed = min_forward_speed;
    if (right_speed < min_forward_speed) right_speed = min_forward_speed;
    if (left_speed > MAX_SPEED) left_speed = MAX_SPEED;
    if (right_speed > MAX_SPEED) right_speed = MAX_SPEED;

    motorPidSetSpeed(left_speed, right_speed);
    return 1;
}

// Blocking heading-hold drive; for route logic, call car_heading_control_gyro() in a state machine.
uint8_t car_drive_heading_gyro(float target_yaw, float base_speed, uint32_t run_ms)
{
    uint32_t elapsed_ms = 0;

    car_heading_last_error = 0.0f;

    while (elapsed_ms < run_ms) {
        if (!car_heading_control_gyro(target_yaw, base_speed, 10)) {
            motorPidSetSpeed(0, 0);
            return 0;
        }
        delay_ms(10);
        elapsed_ms += 10;
    }

    motorPidSetSpeed(0, 0);
    return 1;
}

// Blocking relative turn: integrate abs(Z gyro rate) until target angle is reached.
uint8_t car_turn_by_gyro(float delta_yaw, uint32_t timeout_ms)
{
    float target_angle = car_abs_float(delta_yaw);
    float motor_sign = delta_yaw >= 0.0f ? 1.0f : -1.0f;
    float turned_angle = 0.0f;
    uint32_t elapsed_ms = 0;

    if (target_angle <= TURN_ANGLE_TOLERANCE) {
        motorPidSetSpeed(0, 0);
        return 1;
    }

    if (!car_gyro_begin()) {
        motorPidSetSpeed(0, 0);
        return 0;
    }

    motor_sign *= TURN_DIRECTION_SIGN;

    while (elapsed_ms < timeout_ms) {
        float remaining_angle = target_angle - turned_angle;
        float turn_speed;

        if (!car_gyro_update(10)) {
            motorPidSetSpeed(0, 0);
            return 0;
        }

        // With 10ms period, angle delta = gyro_rate(deg/s) * 0.01s.
        turned_angle += car_abs_float(car_gyro_rate) * 0.01f;
        remaining_angle = target_angle - turned_angle;

        if (remaining_angle <= TURN_ANGLE_TOLERANCE) {
            motorPidSetSpeed(0, 0);
            delay_ms(80);
            return 1;
        }

        if (remaining_angle < 10.0f) {
            turn_speed = TURN_SPEED_MIN * 0.55f;
        } else if (remaining_angle < 25.0f) {
            turn_speed = TURN_SPEED_MIN * 0.75f;
        } else {
            turn_speed = TURN_KP * remaining_angle;
            if (turn_speed > TURN_SPEED_MAX) {
                turn_speed = TURN_SPEED_MAX;
            }
            if (turn_speed < TURN_SPEED_MIN) {
                turn_speed = TURN_SPEED_MIN;
            }
        }

        motorPidSetSpeed(turn_speed * motor_sign, -turn_speed * motor_sign);
        delay_ms(10);
        elapsed_ms += 10;
    }

    motorPidSetSpeed(0, 0);
    return 0;
}

void Motor_turn_right_18Degree()
{
     motorPidSetSpeed(80, -40);
     delay_ms(400);
     motorPidSetSpeed(0, 0);
}
void Motor_turn_right_30Degree()
{
     motorPidSetSpeed(80, -40);
     delay_ms(500);
     motorPidSetSpeed(0, 0);
}

/**
 * @brief 获取小车纵向加速度估计 (mm/s^2, 由编码器轮速差分得到)
 * @note  供 H 题平衡杆前馈使用, 抵消加减速对钢球的惯性扰动
 */
float car_get_acceleration(void)
{
    return car_accel_mm_s2;
}

/**
 * @brief 重置累计里程 (开始新一趟循迹/定点停车前调用)
 */
void car_reset_distance(void)
{
    total_distance = 0.0f;
    car_last_avg_speed = 0.0f;
    car_accel_mm_s2 = 0.0f;
}
