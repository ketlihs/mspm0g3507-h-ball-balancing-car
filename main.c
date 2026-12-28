/*
 * ======================== H题：车载平衡滚球运动控制系统 ========================
 * 2026 全国大学生电子设计竞赛 广东赛区 控制类 H 题
 *
 * 本工程由赛前 MSPM0G3507 + 感为八路灰度循迹小车改造而来,
 * 负责「小车循迹」与「舵机平衡轨道」两部分:
 *   1. 循迹: 感为灰度传感器(7路)检测黑线偏差, 10ms 周期 PID 调节左右轮
 *      PWM 差速实现平稳循迹; 编码器测定停车路程与时间, 配合启停线定点停车。
 *   2. 平衡: 舵机驱动摆杆倾角调节机构改变轨道倾角, 以 MaixCam 识别的钢球
 *      位置为 PID 主反馈, 叠加小车加减速/侧倾前馈, 动态调节倾角抵消扰动,
 *      维持钢球在轨道内相对稳定。
 *
 * ======================== Pin Notes ========================
 *
 * Grayscale Sensor (感为八路灰度, 实际使用 7 路)
 *   AD0(PB8), AD1(PB9), AD2(PA2)   // 3位地址选通
 *   ADC input: PA27
 *
 * TB6612 Motor Driver
 *   STBY: PB24
 *   AIN1=PA8  AIN2=PA9  PWMA=PA12
 *   BIN1=PA7  BIN2=PB18 PWMB=PA13
 *   Encoder A-phase: AA=PA21, BA=PB19 (GPIO 上升沿中断计数)
 *
 * Balance Servo (舵机, 50Hz PWM, TIMG7.CCP1)
 *   PWM: PA18 (0.5ms~2.5ms -> 0°~180°, 中位 90° = 轨道水平)
 *
 * OLED (I2C1, 0x3C)
 *   SCL=PB2  SDA=PB3
 *
 * MPU6050 (I2C0, 0x68)
 *   SCL=PA1  SDA=PA0
 *
 * UART0 (MaixCam 钢球位置单字节协议)
 *   Tx=PA28  Rx=PA31
 *   MaixCam A16(TX) -> MSPM0 PA31(RX)
 *   20~220 -> ball_error = byte - 120 (正=钢球偏右); 250=丢球
 *
 * KEY: KEY9=PB6, KEY10=PB7 (status 0=待机 / 1=循迹运行 / 2=定点停车)
 * ==========================================================
 */

#include "ti_msp_dl_config.h"
#include "delay.h"
#include "oled.h"
#include <stdio.h>
#include <string.h>
#include "Uart.h"
#include "key.h"
#include "motor.h"
#include "servo.h"
#include "balance.h"
#include "tracking_params.h"
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"
#include "mpu_port.h"

#define ENABLE_DMP_BOOT 0
#define ENABLE_MPU_WHOAMI_TEST 0
#define H_CONTROL_PERIOD_MS      10U
#define H_UART_PERIOD_MS         50U
#define H_OLED_PERIOD_MS         120U
#define H_ENABLE_RUNTIME_OLED    1

/* MaixCam 钢球位置单字节协议 (沿用赛前视觉误差通道, 语义改为钢球位置) */
#define BALL_ERROR_MIN_BYTE     20U
#define BALL_ERROR_MAX_BYTE     220U
#define BALL_ERROR_OFFSET       120
#define BALL_LOST_BYTE          250U

/* H题状态机: 与 key.c 中的 status(0/1/2) 对应 */
#define H_STATE_IDLE            0
#define H_STATE_RUN             1
#define H_STATE_STOP            2

/* 灰度传感器黑白校准值 (现场需按实际赛道重新标定) */
unsigned short Anolog[8] = {0};
unsigned short black[8] = {600, 1930, 1540, 1060, 1250, 1780, 1425, 0};
unsigned short white[8] = {2100, 3000, 3000, 3000, 3000, 3000, 2500, 1};
unsigned short Normal[8];
unsigned char rx_buff[256] = {0};
float pitch = 0.0f, roll = 0.0f, yaw = 0.0f;
No_MCU_Sensor sensor;
unsigned char Digtal = 0;
volatile int status = 0;

static int ball_error = 0;
static int ball_found = 0;
static int ball_updated = 0;
static int ball_ready = 0;
static unsigned int ball_start_frames = 0;
static unsigned char ball_last_byte = 0;
static uint32_t ball_signal_age_ms = VISION_TRACKING_FRAME_TIMEOUT_MS + H_CONTROL_PERIOD_MS;

/* 定点停车记录 */
static float stop_distance_mm = 0.0f;
static uint32_t stop_time_ms = 0;
static uint8_t stop_done = 0;
static uint8_t last_state = 0xFF;

int main(void)
{
    delay_ms(500);
    SYSCFG_DL_init();
    DL_ADC12_disableDMA(ADC0);
    DL_ADC12_disableDMATrigger(ADC0, DL_ADC12_DMA_MEM0_RESULT_LOADED);
    DL_DMA_disableChannel(DMA, DMA_CH0_CHAN_ID);

    OLED_Init();
    OLED_ColorTurn(0);
    OLED_DisplayTurn(0);
    OLED_Clear();
    OLED_ShowString(0, 0, (u8 *)"H: BALL BALANCE", 16);
    OLED_ShowString(0, 16, (u8 *)"BOOT OK", 16);
    OLED_Refresh();

#if ENABLE_MPU_WHOAMI_TEST
    {
        unsigned char whoami = 0;
        int mpu_read_res = MPU_Read_Len(0x68, 0x75, 1, &whoami);
        char mpu_test_str[20];
        sprintf(mpu_test_str, "MPU:%d %02X", mpu_read_res, whoami);
        OLED_ShowString(0, 32, (u8 *)mpu_test_str, 16);
        OLED_Refresh();
    }
#endif

#if ENABLE_DMP_BOOT
    /* DMP 启动诊断保留, 当前使用原始 MPU6050 陀螺仪积分, 不依赖 DMP */
    {
        int dmp_ok = 0;
        char oled_str[50];
        for (int step = 0; step <= 9; step++) {
            int step_res;
            OLED_Clear();
            sprintf(oled_str, "DMP S%d", step);
            OLED_ShowString(0, 0, (u8 *)oled_str, 16);
            OLED_Refresh();
            step_res = DMP_Init_Step(step);
            if (step_res != 0) {
                OLED_Clear();
                sprintf(oled_str, "DMP FAIL S%d", step);
                OLED_ShowString(0, 0, (u8 *)oled_str, 16);
                sprintf(oled_str, "RES:%d", step_res);
                OLED_ShowString(0, 16, (u8 *)oled_str, 16);
                OLED_Refresh();
                dmp_ok = 0;
                break;
            }
            dmp_ok = 1;
        }
        if (dmp_ok) {
            int try_cnt = 0;
            while (DMP_Read_Data(&pitch, &roll, &yaw) != 0) {
                delay_ms(50);
                if (++try_cnt > 40) break;
            }
        }
    }
#endif

    No_MCU_Ganv_Sensor_Init(&sensor, white, black);
    DL_ADC12_startConversion(ADC12_0_INST);

    motor_init(1);
    motor_init(2);
    servo_init();
    balance_reset();

    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOB_INT_IRQN);
    NVIC_EnableIRQ(DC_MOTOR_GPIOA_INT_IRQN);

    motorPidSetSpeed(0, 0);
    delay_ms(100);

    {
        int gyro_ok = car_gyro_begin();
        uint32_t uart_elapsed_ms = H_UART_PERIOD_MS;
        uint32_t oled_elapsed_ms = H_OLED_PERIOD_MS;
        uint32_t run_time_ms = 0;

        if (gyro_ok) {
            OLED_Clear();
            OLED_ShowString(0, 0, (u8 *)"GYRO OK", 16);
            OLED_Refresh();
            delay_ms(200);
            car_gyro_reset_yaw(0.0f);
        }

        while (1) {
            unsigned char rx_byte = 0;

            /* 1) 姿态更新: yaw 用于循迹阻尼, roll 用于平衡杆侧倾前馈 */
            if (gyro_ok) {
                if (car_update_mpu_angles(&pitch, &roll, &yaw, H_CONTROL_PERIOD_MS)) {
                    yaw_rate = car_gyro_rate;
                } else {
                    gyro_ok = car_gyro_begin();
                }
            }

            /* 2) 灰度循迹采集: bit=1 表示黑线 */
            No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
            Digtal = Get_Digtal_For_User(&sensor);
            Digtal ^= 0xFF;

            /* 3) MaixCam 钢球位置单字节解析 */
            ball_updated = 0;
            while (uart0_try_read_byte(&rx_byte)) {
                ball_last_byte = rx_byte;
                if (rx_byte == BALL_LOST_BYTE) {
                    ball_found = 0;
                    ball_error = 0;
                    ball_updated = 1;
                } else if ((rx_byte >= BALL_ERROR_MIN_BYTE) &&
                           (rx_byte <= BALL_ERROR_MAX_BYTE)) {
                    ball_found = 1;
                    ball_error = (int)rx_byte - BALL_ERROR_OFFSET;
                    ball_updated = 1;
                }
            }

            if (ball_updated) {
                ball_signal_age_ms = 0;
                if (ball_found) {
                    if (ball_start_frames < VISION_TRACKING_START_FRAMES) {
                        ball_start_frames++;
                    }
                    if (ball_start_frames >= VISION_TRACKING_START_FRAMES) {
                        ball_ready = 1;
                    }
                } else {
                    ball_start_frames = 0;
                }
            } else {
                ball_signal_age_ms += H_CONTROL_PERIOD_MS;
            }

            if (ball_signal_age_ms > VISION_TRACKING_FRAME_TIMEOUT_MS) {
                ball_found = 0;
                ball_start_frames = 0;
            }

            /* 4) H题状态机: 循迹 + 平衡杆闭环并行, 编码器里程 + 启停线定点停车 */
            if (status != last_state) {
                if (status == H_STATE_RUN) {
                    /* 进入运行: 里程/计时清零, 复位平衡与停车标志 */
                    car_reset_distance();
                    balance_reset();
                    run_time_ms = 0;
                    stop_done = 0;
                    stop_distance_mm = 0.0f;
                    stop_time_ms = 0;
                } else if (status == H_STATE_STOP && !stop_done) {
                    /* 定点停车完成: 记录停车路程与时间 */
                    stop_distance_mm = total_distance;
                    stop_time_ms = run_time_ms;
                    stop_done = 1;
                }
                last_state = status;
            }

            if (status == H_STATE_RUN) {
                run_time_ms += H_CONTROL_PERIOD_MS;

                /* 灰度7路 PID 差速循迹 */
                tracking_control_7ch(Digtal, TRACKING_BASE_SPEED);

                /* 编码器里程或启停线(全黑)触发定点停车 */
                {
                    unsigned char black_bits = 0;
                    for (int i = 0; i < 7; i++) {
                        if (Digtal & (1 << i)) black_bits++;
                    }
                    if ((total_distance >= STOP_LINE_DISTANCE_MM) ||
                        (black_bits >= STOP_LINE_ALL_BLACK_MIN &&
                         total_distance > 200.0f)) {
                        status = H_STATE_STOP;
                        motorPidSetSpeed(0, 0);
                    }
                }
            } else if (status == H_STATE_STOP) {
                /* 停车后保持静止, 平衡杆继续闭环维持钢球稳定 */
                motorPidSetSpeed(0, 0);
            } else {
                /* 待机: 电机停, 平衡杆回中位 */
                motorPidSetSpeed(0, 0);
                balance_reset();
            }

            /* 平衡杆 PID: 全程闭环(待机/循迹/停车), MaixCam 钢球位置为主反馈,
             * 叠加编码器加速度与 MPU6050 侧倾前馈 */
            if (status == H_STATE_IDLE || !ball_ready) {
                servo_to_neutral();
            } else {
                balance_update(ball_error,
                               ball_ready && ball_found,
                               car_get_acceleration(),
                               roll);
            }

            /* 5) 串口遥测 */
            if (uart_elapsed_ms >= H_UART_PERIOD_MS) {
                DL_GPIO_togglePins(LED_PORT, LED_LED0_PIN);
                sprintf((char *) rx_buff,
                    "G %d%d%d%d%d%d%d L%d R%d B%+d F%d S%d D%.0f T%u A%.1f P%d\r\n",
                    (Digtal >> 0) & 1, (Digtal >> 1) & 1, (Digtal >> 2) & 1,
                    (Digtal >> 3) & 1, (Digtal >> 4) & 1, (Digtal >> 5) & 1,
                    (Digtal >> 6) & 1,
                    (int) speed_1, (int) speed_2,
                    ball_error, ball_ready && ball_found,
                    status, total_distance, run_time_ms,
                    servo_get_angle(), stop_done);
                uart0_send_string((char *) rx_buff);
                memset(rx_buff, 0, sizeof(rx_buff));
                uart_elapsed_ms = 0;
            }

            /* 6) OLED 调试显示 */
#if H_ENABLE_RUNTIME_OLED
            if (oled_elapsed_ms >= H_OLED_PERIOD_MS) {
                char disp_buf[30];
                OLED_Clear();
                sprintf(disp_buf, "G:%d%d%d%d%d%d%d",
                    (Digtal >> 0) & 1, (Digtal >> 1) & 1, (Digtal >> 2) & 1,
                    (Digtal >> 3) & 1, (Digtal >> 4) & 1, (Digtal >> 5) & 1,
                    (Digtal >> 6) & 1);
                OLED_ShowString(0, 0, (u8 *) disp_buf, 12);

                sprintf(disp_buf, "L:%d R:%d", (int) speed_1 / 10, (int) speed_2 / 10);
                OLED_ShowString(0, 12, (u8 *) disp_buf, 12);

                sprintf(disp_buf, "B:%+d %s", ball_error,
                    ball_ready ? (ball_found ? "RUN" : "LOST") : "WAIT");
                OLED_ShowString(0, 24, (u8 *) disp_buf, 12);

                sprintf(disp_buf, "S:%d A:%.1f", (int) servo_get_angle(), balance_get_tilt());
                OLED_ShowString(0, 36, (u8 *) disp_buf, 12);

                if (stop_done) {
                    sprintf(disp_buf, "PD:%.2fm T:%u",
                        stop_distance_mm / 1000.0f, stop_time_ms);
                } else {
                    sprintf(disp_buf, "D:%.1fm T:%u",
                        total_distance / 1000.0f, run_time_ms);
                }
                OLED_ShowString(0, 48, (u8 *) disp_buf, 12);

                OLED_Refresh();
                oled_elapsed_ms = 0;
            }
#endif

            delay_ms(H_CONTROL_PERIOD_MS);
            uart_elapsed_ms += H_CONTROL_PERIOD_MS;
            oled_elapsed_ms += H_CONTROL_PERIOD_MS;
        }
    }
}
