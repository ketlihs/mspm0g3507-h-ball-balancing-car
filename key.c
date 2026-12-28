#include "key.h"
extern uint32_t Tick;
extern volatile int status;// 全局状态变量，0/1/2 三种模式循环

/**
 * @brief 读取按键引脚的电平状态
 * @param key 按键引脚的位掩码，如 0x40 表示 PB6
 * @return 1=高电平(按键未按下)，0=低电平(按键按下)
 */
uint8_t get_key_state(uint32_t key) {
    uint32_t high_bits = DL_GPIO_readPins(KEY_PORT, key); //0x00000040 0b01000000 PB6 0~31
    // 用位与操作判断指定引脚是否为高电平
    if((high_bits & key) != 0) return 1;//高电平
    else return 0;//低电平
}
uint32_t counter_1_A=0;// 电机1编码器A相脉冲计数器
uint32_t counter_2_A=0;// 电机2编码器A相脉冲计数器


/**
 * @brief GPIO GROUP1 中断服务函数
 *        处理按键中断和编码器中断
 *
 * 中断源分配:
 *   
 *     - KEY_KEY9   → 按键9，status循环+1
 *     - KEY_KEY10  → 按键10，status循环-1
 *     - DC_MOTOR_BA → 电机2编码器脉冲计数
 *     - DC_MOTOR_AA → 电机1编码器脉冲计数
 */
void GROUP1_IRQHandler()//按键中断
{
    switch (DL_GPIO_getPendingInterrupt(GPIOB))
    {
    case KEY_KEY9_IIDX: {
        static uint32_t last9 = 0;
        if (Tick - last9 > 200) { status = (status + 1) % 3; last9 = Tick; }
        break;
    }
    case KEY_KEY10_IIDX: {
        static uint32_t last10 = 0;
        if (Tick - last10 > 200) { status = (status + 3 - 1) % 3; last10 = Tick; }
        break;
    }
    case DC_MOTOR_BA_IIDX:
        counter_2_A++;
        break;
    
    default:
        break;
    }
    switch(DL_GPIO_getPendingInterrupt(GPIOA))
    {
        case DC_MOTOR_AA_IIDX:
            counter_1_A++;
            break;
        default: 
            break;
    }
}



