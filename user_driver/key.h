#ifndef KEY_H
#define KEY_H

#include "ti_msp_dl_config.h"

extern volatile int8_t Key1;
extern volatile int8_t Key2;
extern volatile int8_t Key3;
extern volatile int32_t encoder_count_A;
extern volatile int32_t encoder_count_B;
extern volatile uint32_t encoder_irq_hits_A;
extern volatile uint32_t encoder_irq_hits_B;
extern volatile uint32_t system_ms;


void key_init(void);
void key_reset(void);
#endif
