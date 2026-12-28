/**
 * @file tracking_params.h
 * @brief 循迹小车全部可调参数汇聚（调参入口）
 *
 * 所有需要现场调试的参数集中在此文件，按功能分组。
 * 修改后重新编译即可，无需到处翻找魔法数字。
 */
#ifndef TRACKING_PARAMS_H
#define TRACKING_PARAMS_H

/* ==================== 编码器 & 电机硬件参数 ==================== */
#define MOTOR_BIANMAQI  422     // 编码器线数 x 减速比 (每转脉冲数)
#define MOTOR_WHEEL_D   70      // 车轮直径(mm) - MG310电机
#define MAX_SPEED       500     // 最大速度限幅(mm/s)
#define PWM_DUTY_MAX    4000    // PWM占空比最大值(0~4000对应0~100%)

/* ==================== 速度PI控制参数 ==================== */
#define PID_KP          0.11f   // PI比例系数(实际行为: 微分项, 响应误差变化率)
#define PID_KI          0.30f   // PI积分系数(实际行为: 比例项, 响应当前误差)
#define PID_KD          0.01f   // 微分系数(未使用)
#define INIT_PWM_DUTY   500     // 电机初始PWM占空比(pid在此基础上增减)

/* ==================== 循迹核心参数 ====================
 * TRACKING_KP         角度→差速增益, 越大纠偏越猛, 越小越稳
 * TRACKING_BASE_SPEED 直行基础速度(mm/s)
 * TRACKING_WHEEL_BIAS 左右轮硬件差异补偿(左轮快则正值, 左减右加)
 */
#define TRACKING_KP             0.09f
#define TRACKING_BASE_SPEED     60.0f
#define TRACKING_WHEEL_BIAS     1.8f

/* ==================== 视觉循迹PD参数 ====================
 * 摄像头发送 error = line_x - img_center_x，正值表示线在右边。
 * 控制规则：u = Kp * error + Kd * (error - last_error)
 * 然后 left = base + u, right = base - u。
 */
#define VISION_TRACKING_BASE_SPEED       60.0f
#define VISION_TRACKING_KP               0.80f
#define VISION_TRACKING_KD               0.30f
#define VISION_TRACKING_TURN_MAX         45.0f
#define VISION_TRACKING_START_FRAMES     3U
#define VISION_TRACKING_FRAME_TIMEOUT_MS 200U

/* ==================== 循迹增强控制参数 ====================
 * TRACKING_EDGE_GAIN      边路(|angle|>阈值)额外增益倍数, 越大拉回越猛
 * TRACKING_EDGE_THRESH   边路触发阈值, |angle|>此值启用边路增益
 * TRACKING_MIN_SPEED_RATIO   内轮最低速度 = base_speed * 此比例(防打转)
 * TRACKING_MAX_SPEED_RATIO   外轮最高速度倍率(相对base_speed)
 */
#define TRACKING_EDGE_GAIN      1.12f
#define TRACKING_EDGE_THRESH    3
#define TRACKING_ANGLE_MAX     6       // 7路加权平均偏差上限(对应权重[-6..6])
#define TRACKING_MIN_SPEED_RATIO 0.25f
#define TRACKING_MAX_SPEED_RATIO 1.66f

/* ==================== 陀螺仪阻尼参数 ====================
 * 利用偏航角速度在直道上抑制车体晃动, 弯道自动减弱
 */
#define YAW_RATE_THRESHOLD  0.3f    // 偏航角速度触发阈值(°/s), 低于此值视为直道
#define YAW_DAMP_SCALE      0.12f   // 阻尼与角度的缩放系数
#define YAW_DAMPING_KD      0.09f   // 陀螺仪阻尼总系数, 需实测调整

/* ==================== 循迹角度闭环参数 ====================
 * 在灰度循迹差速上叠加 yaw 闭环, 用来压住直道跑偏和车身摆动。
 * 灰度偏差较大时认为正在入弯/找线, 目标角跟随当前 yaw, 避免和循迹抢方向。
 */
#define TRACKING_HEADING_KP             0.55f
#define TRACKING_HEADING_KD             0.16f
#define TRACKING_HEADING_DIFF_MAX       24.0f
#define TRACKING_HEADING_DIFF_RATIO_MAX 0.38f
#define TRACKING_HEADING_STRAIGHT_ANGLE 2

/* ==================== H题：平衡杆 PID 参数 ====================
 * 平衡杆由舵机驱动摆杆倾角调节机构改变轨道倾角, 以 MaixCam 识别的
 * 钢球位置偏差为主反馈, PID 闭环动态调节倾角, 并叠加小车加减速/侧倾
 * 前馈抵消扰动, 维持钢球在轨道内相对稳定。
 *
 * MaixCam 钢球位置协议(与循迹视觉共用 UART0 单字节通道):
 *   20~220 -> ball_error = byte - 120 (正=钢球偏右, 范围 -100..+100)
 *   250    -> 丢球(未识别到钢球)
 *
 * 方向符号(现场若方向相反, 只改符号即可):
 *   BALANCE_SERVO_DIR    舵机倾角->角度 方向, +1 或 -1
 *   BALANCE_FF_ACCEL_DIR 加速度前馈方向, +1 或 -1
 */
#define BALANCE_CONTROL_PERIOD_MS   10U     // 平衡环周期(与循迹同频 10ms)
#define BALANCE_KP                  0.35f   // 钢球位置->倾角 比例增益
#define BALANCE_KI                  0.02f   // 积分增益(抑制稳态偏差)
#define BALANCE_KD                  0.08f   // 微分增益(抑制钢球过冲振荡)
#define BALANCE_KFF_ACCEL           0.008f  // 小车加速度前馈(mm/s^2 -> deg)
#define BALANCE_KFF_ROLL            0.30f   // 车体侧倾前馈(deg -> deg)
#define BALANCE_TILT_MAX            25.0f   // 轨道倾角限幅(deg)
#define BALANCE_INTEGRAL_MAX        60.0f   // 积分限幅(抗饱和)
#define BALANCE_TILT_SLEW_RATE      120.0f  // 倾角最大变化率(deg/s, 防舵机突变)
#define BALANCE_SERVO_DIR           1.0f    // 舵机方向: 若钢球越偏越跑反则改 -1.0f
#define BALANCE_FF_ACCEL_DIR        -1.0f   // 加减速前馈方向: 加速时钢球向后滚
#define BALANCE_LOST_TIMEOUT_MS     300U    // 丢球超过此时间退化为回中位保护
#define BALANCE_NEUTRAL_RETURN_STEP 0.5f    // 回中位步进(deg/10ms)

/* ==================== H题：定点停车参数 ====================
 * 编码器测定停车路程与时间, 配合启停线定点停车。
 */
#define STOP_LINE_DISTANCE_MM       1500.0f // 目标停车里程(mm), 现场按赛道标定
#define STOP_LINE_ALL_BLACK_MIN     6       // 启停线判定: 黑线通道数>=此值视为停车线
#define STOP_HOLD_BALANCE_MS        3000U   // 停车后保持平衡杆闭环的时间(ms)

#endif /* TRACKING_PARAMS_H */
