#include "delay.h"
// SysTick中断服务函数(1ms)
void SysTick_Handler(void) {
    Tick_SysTickCallback();
}
volatile uint32_t Tick = 0;
void delay_us(uint32_t us) {
    volatile uint32_t count = us * 80;
    while(count--);
}
void delay_ms(uint32_t ms) {
    uint32_t cycles = (CPUCLK_FREQ / 1000) * ms;
    delay_cycles(cycles);
}
/**
 * @brief 延时(使用SysTick中断计时)
 * @param t 延时时间(ms)
*/
void Tick_delay(uint32_t t) {
    uint32_t tEnd = Tick + t;
    while (Tick < tEnd);
}

// SysTick中断回调(1ms)
void Tick_SysTickCallback(void) {
    Tick++;
}