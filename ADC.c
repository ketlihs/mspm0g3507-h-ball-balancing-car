#include "ADC.h"
#include "string.h"
#include "ti_msp_dl_config.h"
#include "delay.h"
uint16_t ADC_VALUE[40];

unsigned int adc_getValue(unsigned int number)
{
    // ADC is in repeat-auto mode; MEM0 always holds the latest sample.
    // number is an optional settling delay in us, requested by the caller.
    if (number > 0) {
        delay_us(number);
    }

    return DL_ADC12_getMemResult(ADC0, DL_ADC12_MEM_IDX_0);
}