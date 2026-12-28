#ifndef KEY_H
#define KEY_H

#include "ti_msp_dl_config.h"

//PB6-KEY9 | PB7-KEY10 两个按钮，初始为低电平，设置为下拉电阻
uint8_t get_key_state(uint32_t key);

#endif


