# 车载平衡滚球运动控制系统（2026 电赛 H 题 · MSPM0G3507）

基于 **TI MSPM0G3507** 的小车循迹与舵机平衡轨道控制程序，对应 2026 年全国大学生电子设计竞赛广东赛区控制类 H 题「车载平衡滚球运动控制系统」。本工程由赛前准备的「感为八路灰度循迹小车」改造而来，实现**小车循迹 + 定点停车 + 钢球平衡**三部分协同控制。

> 说明：本仓库为个人准备的 H 题实现，参数（黑白校准值、PID 增益、停车距离、舵机方向等）均需在实车赛道上现场标定，代码中已集中到 `tracking_params.h` 便于调试。

## 功能概览

| 模块 | 实现 | 关键文件 |
| --- | --- | --- |
| 灰度循迹 | 感为八路灰度（用 7 路），3 位地址线选通 + ADC0 采样，加权偏差 → 左右轮 PWM 差速 PID，叠加 MPU6050 偏航阻尼 | `No_Mcu_Ganv_Grayscale_Sensor.c`, `motor.c`, `tracking_params.h` |
| 里程与定点停车 | 编码器 A 相上升沿中断计数，10 ms 周期计算轮速/累计里程，配合里程阈值与启停线（全黑）触发定点停车，记录停车路程与时间 | `key.c`, `motor.c`, `main.c` |
| 平衡杆闭环 | 舵机驱动摆杆倾角调节机构改变轨道倾角；MaixCam 识别钢球位置为主反馈，叠加小车加减速与侧倾前馈，PID 闭环动态调节倾角维持钢球稳定 | `balance.c`, `servo.c`, `main.c` |
| 姿态采集 | MPU6050（I2C0）原始陀螺仪积分 yaw、加速度解算 pitch/roll，用于循迹阻尼与平衡前馈 | `mpu_port.c`, `motor.c` |

## 硬件接线

| 外设 | MSPM0G3507 引脚 | 说明 |
| --- | --- | --- |
| 灰度传感器 | ADC: `PA27`；地址线: `PB8 / PB9 / PA2` | 感为八路灰度，实际使用 7 路 |
| TB6612 电机 | `AIN1=PA8, AIN2=PA9, PWMA=PA12`；`BIN1=PA7, BIN2=PB18, PWMB=PA13`；`STBY=PB24` | PWM 由 TIMG0 产生 |
| 编码器 A 相 | `AA=PA21, BA=PB19` | GPIO 上升沿中断计数（10 ms 读清） |
| 平衡杆舵机 | `PA18`（TIMG7.CCP1，50 Hz PWM） | 0.5~2.5 ms 对应 0°~180°，中位 90° = 轨道水平 |
| OLED | I2C1: `SCL=PB2, SDA=PB3` | 0.96 寸 OLED，实时显示循迹/平衡/停车状态 |
| MPU6050 | I2C0: `SCL=PA1, SDA=PA0` | 0x68 |
| MaixCam | UART0: `RX=PA31, TX=PA28`，115200 | 单字节钢球位置协议 |
| 按键 | `KEY9=PB6, KEY10=PB7` | 切换 `status`：0 待机 / 1 循迹运行 / 2 定点停车 |
| LED | `PA14` | 运行心跳指示 |

> 舵机原参考方案的 PA27 在本工程已用作灰度 ADC，因此迁移到空闲的 **PA18**（TIMG7.CCP1，mode 6），与其余引脚无冲突。SysConfig 配置见 `gpio_toggle_output.syscfg`，生成的初始化代码在 `Debug/ti_msp_dl_config.c/.h`。

## 控制架构

```
                  ┌─────────────────────────────────────────┐
   灰度7路 ───────▶│ 循迹环 (10ms): 加权偏差 → PID 差速      │──▶ 左右轮 PWM
                  │   + MPU6050 偏航阻尼                    │
                  └─────────────────────────────────────────┘
                                                    │ 轮速差分 → 加速度
   编码器里程 ────▶ 定点停车 (里程阈值 / 启停线全黑)   │
                                                    ▼
   MaixCam 钢球位置 ─▶ 平衡杆 PID (10ms) ──▶ 舵机倾角 ──▶ 平衡轨道
                        + 加减速 / 侧倾前馈
```

- **循迹**：7 路灰度加权得到偏差角 `angle ∈ [-6, 6]`，边路增益加强拉回，两轮始终前进走弧线回收；`yaw_rate` 阻尼抑制直道晃动。
- **定点停车**：编码器每 10 ms 累加里程，达到 `STOP_LINE_DISTANCE_MM` 或检测到启停线（≥6 路黑且已行驶一段距离）后停机，OLED/串口记录停车路程与时间。
- **平衡杆**：MaixCam 单字节钢球位置 `ball_error` 经 PID 得到目标倾角，叠加编码器加速度前馈（抵消加减速惯性）与 MPU6050 横滚前馈（抵消转弯侧倾），经倾角限幅与变化率限幅后驱动舵机；丢球超时则缓慢回中位保护。

## MaixCam 通信协议（UART0，单字节）

沿用赛前视觉误差通道格式，语义改为钢球在平衡轨道上的位置偏差：

| 字节值 | 含义 |
| --- | --- |
| `20 ~ 220` | `ball_error = byte - 120`，范围 `-100 ~ +100`，正值表示钢球偏右 |
| `250` | 丢球（未识别到钢球） |

主程序连续收到 `VISION_TRACKING_START_FRAMES` 帧后进入闭环，超过 `VISION_TRACKING_FRAME_TIMEOUT_MS` 无有效帧判定丢球。

## 调参入口

所有现场可调参数集中在 `tracking_params.h`：

- 灰度循迹：`TRACKING_KP`、`TRACKING_BASE_SPEED`、`TRACKING_WHEEL_BIAS`、边路增益等
- 平衡杆：`BALANCE_KP / KI / KD`、`BALANCE_KFF_ACCEL`、`BALANCE_KFF_ROLL`、`BALANCE_TILT_MAX`、`BALANCE_SERVO_DIR`
- 定点停车：`STOP_LINE_DISTANCE_MM`、`STOP_LINE_ALL_BLACK_MIN`
- 灰度黑白校准值：`main.c` 中的 `black[8]` / `white[8]`（需按实际赛道重标定）

> 方向标定：若钢球越偏越往反方向补偿，翻转 `BALANCE_SERVO_DIR`；若加速时前馈方向相反，翻转 `BALANCE_FF_ACCEL_DIR`。

## 工程与构建

- IDE：TI Code Composer Studio（CCS），MSPM0-SDK 2.10.00.04，SysConfig 1.26.2
- 芯片：MSPM0G3507（LQFP-64），编译选项见 `.cproject` / `Debug/device.opt`
- 打开 `gpio_toggle_output.syscfg` 可在 SysConfig 中查看/调整引脚与 PWM 配置
- 修改 SysConfig 后重新生成，`Debug/ti_msp_dl_config.c/.h` 会同步更新

## 文件说明

| 文件 | 作用 |
| --- | --- |
| `main.c` | H 题主状态机：循迹 + 平衡并行、定点停车、OLED/串口遥测 |
| `servo.c/.h` | 舵机 50 Hz PWM 驱动（TIMG7.CCP1 / PA18） |
| `balance.c/.h` | 平衡杆 PID + 前馈闭环 |
| `motor.c/.h` | 电机方向/PWM、编码器测速与里程、加减速估计、灰度/视觉差速控制、MPU6050 原始陀螺仪/yaw 闭环 |
| `tracking_params.h` | 全部可调参数入口 |
| `No_Mcu_Ganv_Grayscale_Sensor.c` / `_Config.h` | 感为灰度传感器采集与二值化 |
| `key.c/.h` | 按键与编码器中断（统一下发 `status` 状态） |
| `mpu_port.c/.h`, `inv_mpu*.c/.h` | MPU6050 I2C 底层与 DMP（当前主程序使用原始寄存器读取，不依赖 DMP） |
| `Uart.c/.h`, `ADC.c/.h`, `delay.c/.h`, `oled.c/.h` | 串口、ADC、延时、OLED 驱动 |
