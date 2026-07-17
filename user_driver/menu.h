#ifndef MENU_H
#define MENU_H

#include "ti_msp_dl_config.h"

typedef enum {
    IDLE = 0,
    START_ANGLE_1,
    START_LINE,
    START_SPIN,
    START_ANGLE_2,
    START_SECOND_LINE
} Que_2_state;

extern volatile Que_2_state Q2_state;

int8_t menu1(void);
void menu_first_question(void);
void menu_second_question(void);
void start_second_question(void);

#endif
