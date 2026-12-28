/*
 * Copyright (c) 2023, Texas Instruments Incorporated - http://www.ti.com
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 *  ============ ti_msp_dl_config.h =============
 *  Configured MSPM0 DriverLib module declarations
 *
 *  DO NOT EDIT - This file is generated for the MSPM0G350X
 *  by the SysConfig tool.
 */
#ifndef ti_msp_dl_config_h
#define ti_msp_dl_config_h

#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

#if defined(__ti_version__) || defined(__TI_COMPILER_VERSION__)
#define SYSCONFIG_WEAK __attribute__((weak))
#elif defined(__IAR_SYSTEMS_ICC__)
#define SYSCONFIG_WEAK __weak
#elif defined(__GNUC__)
#define SYSCONFIG_WEAK __attribute__((weak))
#endif

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 *  ======== SYSCFG_DL_init ========
 *  Perform all required MSP DL initialization
 *
 *  This function should be called once at a point before any use of
 *  MSP DL.
 */


/* clang-format off */

#define POWER_STARTUP_DELAY                                                (16)


#define GPIO_HFXT_PORT                                                     GPIOA
#define GPIO_HFXIN_PIN                                             DL_GPIO_PIN_5
#define GPIO_HFXIN_IOMUX                                         (IOMUX_PINCM10)
#define GPIO_HFXOUT_PIN                                            DL_GPIO_PIN_6
#define GPIO_HFXOUT_IOMUX                                        (IOMUX_PINCM11)
#define CPUCLK_FREQ                                                     80000000
/* Defines for SYSPLL_ERR_01 Workaround */
/* Represent 1.000 as 1000 */
#define FLOAT_TO_INT_SCALE                                               (1000U)
#define FCC_EXPECTED_RATIO                                                  2000
#define FCC_UPPER_BOUND                       (FCC_EXPECTED_RATIO * (1 + 0.003))
#define FCC_LOWER_BOUND                       (FCC_EXPECTED_RATIO * (1 - 0.003))

bool SYSCFG_DL_SYSCTL_SYSPLL_init(void);


/* Defines for PWMAB */
#define PWMAB_INST                                                         TIMG0
#define PWMAB_INST_IRQHandler                                   TIMG0_IRQHandler
#define PWMAB_INST_INT_IRQN                                     (TIMG0_INT_IRQn)
#define PWMAB_INST_CLK_FREQ                                             20000000
/* GPIO defines for channel 0 */
#define GPIO_PWMAB_C0_PORT                                                 GPIOA
#define GPIO_PWMAB_C0_PIN                                         DL_GPIO_PIN_12
#define GPIO_PWMAB_C0_IOMUX                                      (IOMUX_PINCM34)
#define GPIO_PWMAB_C0_IOMUX_FUNC                     IOMUX_PINCM34_PF_TIMG0_CCP0
#define GPIO_PWMAB_C0_IDX                                    DL_TIMER_CC_0_INDEX
/* GPIO defines for channel 1 */
#define GPIO_PWMAB_C1_PORT                                                 GPIOA
#define GPIO_PWMAB_C1_PIN                                         DL_GPIO_PIN_13
#define GPIO_PWMAB_C1_IOMUX                                      (IOMUX_PINCM35)
#define GPIO_PWMAB_C1_IOMUX_FUNC                     IOMUX_PINCM35_PF_TIMG0_CCP1
#define GPIO_PWMAB_C1_IDX                                    DL_TIMER_CC_1_INDEX

/* Defines for SERVO */
#define SERVO_INST                                                         TIMG7
#define SERVO_INST_IRQHandler                                   TIMG7_IRQHandler
#define SERVO_INST_INT_IRQN                                     (TIMG7_INT_IRQn)
#define SERVO_INST_CLK_FREQ                                               100000
/* GPIO defines for channel 1 */
#define GPIO_SERVO_C1_PORT                                                 GPIOA
#define GPIO_SERVO_C1_PIN                                         DL_GPIO_PIN_18
#define GPIO_SERVO_C1_IOMUX                                      (IOMUX_PINCM40)
#define GPIO_SERVO_C1_IOMUX_FUNC                     IOMUX_PINCM40_PF_TIMG7_CCP1
#define GPIO_SERVO_C1_IDX                                    DL_TIMER_CC_1_INDEX



/* Defines for MOTOR_PID */
#define MOTOR_PID_INST                                                   (TIMA0)
#define MOTOR_PID_INST_IRQHandler                               TIMA0_IRQHandler
#define MOTOR_PID_INST_INT_IRQN                                 (TIMA0_INT_IRQn)
#define MOTOR_PID_INST_LOAD_VALUE                                        (7999U)




/* Defines for OLED */
#define OLED_INST                                                           I2C1
#define OLED_INST_IRQHandler                                     I2C1_IRQHandler
#define OLED_INST_INT_IRQN                                         I2C1_INT_IRQn
#define OLED_BUS_SPEED_HZ                                                 100000
#define GPIO_OLED_SDA_PORT                                                 GPIOB
#define GPIO_OLED_SDA_PIN                                          DL_GPIO_PIN_3
#define GPIO_OLED_IOMUX_SDA                                      (IOMUX_PINCM16)
#define GPIO_OLED_IOMUX_SDA_FUNC                       IOMUX_PINCM16_PF_I2C1_SDA
#define GPIO_OLED_SCL_PORT                                                 GPIOB
#define GPIO_OLED_SCL_PIN                                          DL_GPIO_PIN_2
#define GPIO_OLED_IOMUX_SCL                                      (IOMUX_PINCM15)
#define GPIO_OLED_IOMUX_SCL_FUNC                       IOMUX_PINCM15_PF_I2C1_SCL

/* Defines for MPU6050 */
#define MPU6050_INST                                                        I2C0
#define MPU6050_INST_IRQHandler                                  I2C0_IRQHandler
#define MPU6050_INST_INT_IRQN                                      I2C0_INT_IRQn
#define MPU6050_BUS_SPEED_HZ                                              100000
#define GPIO_MPU6050_SDA_PORT                                              GPIOA
#define GPIO_MPU6050_SDA_PIN                                       DL_GPIO_PIN_0
#define GPIO_MPU6050_IOMUX_SDA                                    (IOMUX_PINCM1)
#define GPIO_MPU6050_IOMUX_SDA_FUNC                     IOMUX_PINCM1_PF_I2C0_SDA
#define GPIO_MPU6050_SCL_PORT                                              GPIOA
#define GPIO_MPU6050_SCL_PIN                                       DL_GPIO_PIN_1
#define GPIO_MPU6050_IOMUX_SCL                                    (IOMUX_PINCM2)
#define GPIO_MPU6050_IOMUX_SCL_FUNC                     IOMUX_PINCM2_PF_I2C0_SCL


/* Defines for UART_0 */
#define UART_0_INST                                                        UART0
#define UART_0_INST_FREQUENCY                                           40000000
#define UART_0_INST_IRQHandler                                  UART0_IRQHandler
#define UART_0_INST_INT_IRQN                                      UART0_INT_IRQn
#define GPIO_UART_0_RX_PORT                                                GPIOA
#define GPIO_UART_0_TX_PORT                                                GPIOA
#define GPIO_UART_0_RX_PIN                                        DL_GPIO_PIN_31
#define GPIO_UART_0_TX_PIN                                        DL_GPIO_PIN_28
#define GPIO_UART_0_IOMUX_RX                                      (IOMUX_PINCM6)
#define GPIO_UART_0_IOMUX_TX                                      (IOMUX_PINCM3)
#define GPIO_UART_0_IOMUX_RX_FUNC                       IOMUX_PINCM6_PF_UART0_RX
#define GPIO_UART_0_IOMUX_TX_FUNC                       IOMUX_PINCM3_PF_UART0_TX
#define UART_0_BAUD_RATE                                                (115200)
#define UART_0_IBRD_40_MHZ_115200_BAUD                                      (21)
#define UART_0_FBRD_40_MHZ_115200_BAUD                                      (45)





/* Defines for ADC12_0 */
#define ADC12_0_INST                                                        ADC0
#define ADC12_0_INST_IRQHandler                                  ADC0_IRQHandler
#define ADC12_0_INST_INT_IRQN                                    (ADC0_INT_IRQn)
#define ADC12_0_ADCMEM_ADC_CH0                                DL_ADC12_MEM_IDX_0
#define ADC12_0_ADCMEM_ADC_CH0_REF               DL_ADC12_REFERENCE_VOLTAGE_VDDA
#define ADC12_0_ADCMEM_ADC_CH0_REF_VOLTAGE_V                                     3.3
#define GPIO_ADC12_0_C0_PORT                                               GPIOA
#define GPIO_ADC12_0_C0_PIN                                       DL_GPIO_PIN_27
#define GPIO_ADC12_0_IOMUX_C0                                    (IOMUX_PINCM60)
#define GPIO_ADC12_0_IOMUX_C0_FUNC                (IOMUX_PINCM60_PF_UNCONNECTED)



/* Defines for DMA_CH0 */
#define DMA_CH0_CHAN_ID                                                      (0)
#define ADC12_0_INST_DMA_TRIGGER                      (DMA_ADC0_EVT_GEN_BD_TRIG)


/* Port definition for Pin Group LED */
#define LED_PORT                                                         (GPIOA)

/* Defines for LED0: GPIOA.14 with pinCMx 36 on package pin 7 */
#define LED_LED0_PIN                                            (DL_GPIO_PIN_14)
#define LED_LED0_IOMUX                                           (IOMUX_PINCM36)
/* Defines for PIN_0: GPIOB.8 with pinCMx 25 on package pin 60 */
#define Gray_Address_PIN_0_PORT                                          (GPIOB)
#define Gray_Address_PIN_0_PIN                                   (DL_GPIO_PIN_8)
#define Gray_Address_PIN_0_IOMUX                                 (IOMUX_PINCM25)
/* Defines for PIN_1: GPIOB.9 with pinCMx 26 on package pin 61 */
#define Gray_Address_PIN_1_PORT                                          (GPIOB)
#define Gray_Address_PIN_1_PIN                                   (DL_GPIO_PIN_9)
#define Gray_Address_PIN_1_IOMUX                                 (IOMUX_PINCM26)
/* Defines for PIN_2: GPIOA.2 with pinCMx 7 on package pin 42 */
#define Gray_Address_PIN_2_PORT                                          (GPIOA)
#define Gray_Address_PIN_2_PIN                                   (DL_GPIO_PIN_2)
#define Gray_Address_PIN_2_IOMUX                                  (IOMUX_PINCM7)
/* Port definition for Pin Group KEY */
#define KEY_PORT                                                         (GPIOB)

/* Defines for KEY9: GPIOB.6 with pinCMx 23 on package pin 58 */
// groups represented: ["DC_MOTOR","KEY"]
// pins affected: ["BA","KEY9","KEY10"]
#define GPIO_MULTIPLE_GPIOB_INT_IRQN                            (GPIOB_INT_IRQn)
#define GPIO_MULTIPLE_GPIOB_INT_IIDX            (DL_INTERRUPT_GROUP1_IIDX_GPIOB)
#define KEY_KEY9_IIDX                                        (DL_GPIO_IIDX_DIO6)
#define KEY_KEY9_PIN                                             (DL_GPIO_PIN_6)
#define KEY_KEY9_IOMUX                                           (IOMUX_PINCM23)
/* Defines for KEY10: GPIOB.7 with pinCMx 24 on package pin 59 */
#define KEY_KEY10_IIDX                                       (DL_GPIO_IIDX_DIO7)
#define KEY_KEY10_PIN                                            (DL_GPIO_PIN_7)
#define KEY_KEY10_IOMUX                                          (IOMUX_PINCM24)
/* Defines for AIN2: GPIOA.9 with pinCMx 20 on package pin 55 */
#define DC_MOTOR_AIN2_PORT                                               (GPIOA)
#define DC_MOTOR_AIN2_PIN                                        (DL_GPIO_PIN_9)
#define DC_MOTOR_AIN2_IOMUX                                      (IOMUX_PINCM20)
/* Defines for AIN1: GPIOA.8 with pinCMx 19 on package pin 54 */
#define DC_MOTOR_AIN1_PORT                                               (GPIOA)
#define DC_MOTOR_AIN1_PIN                                        (DL_GPIO_PIN_8)
#define DC_MOTOR_AIN1_IOMUX                                      (IOMUX_PINCM19)
/* Defines for STBY: GPIOB.24 with pinCMx 52 on package pin 23 */
#define DC_MOTOR_STBY_PORT                                               (GPIOB)
#define DC_MOTOR_STBY_PIN                                       (DL_GPIO_PIN_24)
#define DC_MOTOR_STBY_IOMUX                                      (IOMUX_PINCM52)
/* Defines for AA: GPIOA.21 with pinCMx 46 on package pin 17 */
#define DC_MOTOR_AA_PORT                                                 (GPIOA)
// pins affected by this interrupt request:["AA"]
#define DC_MOTOR_GPIOA_INT_IRQN                                 (GPIOA_INT_IRQn)
#define DC_MOTOR_GPIOA_INT_IIDX                 (DL_INTERRUPT_GROUP1_IIDX_GPIOA)
#define DC_MOTOR_AA_IIDX                                    (DL_GPIO_IIDX_DIO21)
#define DC_MOTOR_AA_PIN                                         (DL_GPIO_PIN_21)
#define DC_MOTOR_AA_IOMUX                                        (IOMUX_PINCM46)
/* Defines for AB: GPIOA.22 with pinCMx 47 on package pin 18 */
#define DC_MOTOR_AB_PORT                                                 (GPIOA)
#define DC_MOTOR_AB_PIN                                         (DL_GPIO_PIN_22)
#define DC_MOTOR_AB_IOMUX                                        (IOMUX_PINCM47)
/* Defines for BIN2: GPIOB.18 with pinCMx 44 on package pin 15 */
#define DC_MOTOR_BIN2_PORT                                               (GPIOB)
#define DC_MOTOR_BIN2_PIN                                       (DL_GPIO_PIN_18)
#define DC_MOTOR_BIN2_IOMUX                                      (IOMUX_PINCM44)
/* Defines for BIN1: GPIOA.7 with pinCMx 14 on package pin 49 */
#define DC_MOTOR_BIN1_PORT                                               (GPIOA)
#define DC_MOTOR_BIN1_PIN                                        (DL_GPIO_PIN_7)
#define DC_MOTOR_BIN1_IOMUX                                      (IOMUX_PINCM14)
/* Defines for BA: GPIOB.19 with pinCMx 45 on package pin 16 */
#define DC_MOTOR_BA_PORT                                                 (GPIOB)
#define DC_MOTOR_BA_IIDX                                    (DL_GPIO_IIDX_DIO19)
#define DC_MOTOR_BA_PIN                                         (DL_GPIO_PIN_19)
#define DC_MOTOR_BA_IOMUX                                        (IOMUX_PINCM45)
/* Defines for BB: GPIOB.20 with pinCMx 48 on package pin 19 */
#define DC_MOTOR_BB_PORT                                                 (GPIOB)
#define DC_MOTOR_BB_PIN                                         (DL_GPIO_PIN_20)
#define DC_MOTOR_BB_IOMUX                                        (IOMUX_PINCM48)




/* clang-format on */

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);

bool SYSCFG_DL_SYSCTL_SYSPLL_init(void);
void SYSCFG_DL_PWMAB_init(void);
void SYSCFG_DL_SERVO_init(void);
void SYSCFG_DL_MOTOR_PID_init(void);
void SYSCFG_DL_OLED_init(void);
void SYSCFG_DL_MPU6050_init(void);
void SYSCFG_DL_UART_0_init(void);
void SYSCFG_DL_ADC12_0_init(void);
void SYSCFG_DL_DMA_init(void);

void SYSCFG_DL_SYSTICK_init(void);

bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
