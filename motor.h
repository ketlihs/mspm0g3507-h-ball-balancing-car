#ifndef MOTOR_H
#define MOTOR_H

#include "ti_msp_dl_config.h"
#include "tracking_params.h"
#define PI 3.1415


void motor_init(uint8_t motor_id);
void motor_set_duty(uint8_t motor_id,uint32_t duty);
void motor_set_direction(uint8_t motor_id,uint8_t direction);

void motorPidSetSpeed(float left_speed, float right_speed);
void motor_right_angle_turn(uint8_t dir);

void tracking_control_7ch(unsigned char digtal7, float base_speed);
void tracking_control_7ch_heading(unsigned char digtal7, float base_speed, float *target_yaw, float current_yaw);
void tracking_control_visual(int error, float base_speed);
void tracking_reset_visual_control(void);

/* ==================== MPU6050 raw gyro turn parameters ====================
 * Note: DMP may block boot on this project, so the working turn control uses
 * raw MPU6050 GYRO_Z integration instead of DMP yaw.
 * car_turn_by_gyro(delta_yaw, timeout_ms) uses this group.
 *
 * TURN_KP: remaining angle -> tank-turn speed gain.
 *   Larger: faster turn response, but more overshoot risk.
 *   Smaller: smoother and more stable, but slower to reach target.
 * TURN_KD: reserved for DMP yaw turn API; car_turn_by_gyro() does not depend on it.
 * TURN_SPEED_MIN: minimum turn speed near the target, unit mm/s.
 *   Larger: stronger low-speed turn, but easier to overshoot/shake.
 *   Smaller: softer stop, but motor may not move if too small.
 * TURN_SPEED_MAX: maximum tank-turn speed, unit mm/s.
 *   Larger: faster large-angle turns, but more inertia.
 *   Smaller: more stable, but slower.
 * TURN_ANGLE_TOLERANCE: angle error accepted as reached, unit degree.
 *   Larger: stops earlier, lower precision, less shaking.
 *   Smaller: higher precision, but may hunt around target.
 * TURN_DIRECTION_SIGN: turn motor direction sign.
 *   If car_turn_by_gyro(90) turns the wrong way, change 1.0f to -1.0f.
 */
#ifndef TURN_KP
#define TURN_KP                 3.0f
#endif
#ifndef TURN_KD
#define TURN_KD                 0.8f
#endif
#ifndef TURN_SPEED_MIN
#define TURN_SPEED_MIN          30.0f
#endif
#ifndef TURN_SPEED_MAX
#define TURN_SPEED_MAX          180.0f
#endif
#ifndef TURN_ANGLE_TOLERANCE
#define TURN_ANGLE_TOLERANCE    2.5f
#endif
#ifndef TURN_STABLE_COUNT
#define TURN_STABLE_COUNT       5
#endif
#ifndef TURN_DIRECTION_SIGN
#define TURN_DIRECTION_SIGN     1.0f
#endif

/* ==================== MPU6050 heading hold PID parameters ====================
 * car_drive_heading_gyro(target_yaw, base_speed, run_ms) uses this group.
 * Control rule: error = target yaw - integrated yaw, then PD output becomes
 * left/right wheel speed difference.
 *
 * HEADING_KP: heading proportional gain.
 *   Larger: faster correction, but too large causes oscillation.
 *   Smaller: smoother, but correction is slower and drift remains longer.
 * HEADING_KD: damping for heading error change.
 *   Larger: less overshoot/shaking, but too large may feel sluggish.
 *   Smaller: more direct response, but easier to swing left/right.
 * HEADING_DIFF_MAX: absolute max left/right speed correction, unit mm/s.
 *   Larger: stronger correction, but may look like tank turn.
 *   Smaller: safer and smoother, but correction is weaker.
 * HEADING_DIFF_RATIO_MAX: max correction ratio relative to base_speed.
 *   Larger: faster correction at low/mid speed.
 *   Smaller: wheels stay closer in speed, smoother but slower correction.
 * HEADING_DIRECTION_SIGN: heading correction direction sign.
 *   If it corrects farther away from target, change -1.0f to 1.0f.
 */
#ifndef HEADING_KP
#define HEADING_KP              0.95f
#endif
#ifndef HEADING_KD
#define HEADING_KD              0.28f
#endif
#ifndef HEADING_DIFF_MAX
#define HEADING_DIFF_MAX        35.0f
#endif
#ifndef HEADING_DIFF_RATIO_MAX
#define HEADING_DIFF_RATIO_MAX  0.60f
#endif
#ifndef HEADING_DIRECTION_SIGN
#define HEADING_DIRECTION_SIGN  -1.0f
#endif

/* ==================== MPU6050 turn / heading APIs ==================== */
float car_normalize_yaw(float angle);                                      // Normalize angle to -180..180.
float car_yaw_error(float target_yaw, float current_yaw);                  // Shortest heading error.
uint8_t car_turn_to_yaw(float target_yaw, uint32_t timeout_ms);            // DMP absolute yaw turn API, not recommended now.
uint8_t car_turn_by_yaw(float delta_yaw, uint32_t timeout_ms);             // DMP relative yaw turn API, not recommended now.
uint8_t car_turn_by_gyro(float delta_yaw, uint32_t timeout_ms);            // Recommended: raw GYRO_Z relative turn.
uint8_t car_gyro_begin(void);                                              // Init raw gyro and calibrate Z bias; keep car still.
void car_gyro_reset_yaw(float yaw_deg);                                    // Reset integrated yaw, usually set current heading to 0.
uint8_t car_gyro_update(uint32_t dt_ms);                                   // Update integrated yaw and Z gyro rate.
uint8_t car_update_mpu_angles(float *pitch_out, float *roll_out, float *yaw_out, uint32_t dt_ms); // Update display P/R/Y.
uint8_t car_heading_control_gyro(float target_yaw, float base_speed, uint32_t dt_ms);             // Non-blocking heading hold step.
uint8_t car_drive_heading_gyro(float target_yaw, float base_speed, uint32_t run_ms);              // Blocking heading hold drive.

extern float yaw_rate;
extern float yaw_damping_kd;
extern float car_gyro_yaw;
extern float car_gyro_rate;
extern float speed_1;
extern float speed_2;
extern float total_distance;

float car_get_acceleration(void);   // 小车纵向加速度估计(mm/s^2), H题平衡杆前馈
void  car_reset_distance(void);     // 重置累计里程

#endif // MOTOR_H
