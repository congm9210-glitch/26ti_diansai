#ifndef KEY_H
#define KEY_H

#include "ti_msp_dl_config.h"

extern volatile int8_t flag;
extern volatile int32_t encoder_count_A;
extern volatile int32_t encoder_count_B;
extern volatile uint32_t encoder_irq_hits_A;
extern volatile uint32_t encoder_irq_hits_B;

uint8_t get_key_state(uint32_t key);

#endif
