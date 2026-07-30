#ifndef MENU_H
#define MENU_H

#include "ti_msp_dl_config.h"

typedef enum Q1_states
{
    Q1_STOP,
    Q1_XUNJI,
    Q1_FINISHED,
    Q1_LINE_LOST
}Q1_STATE;

typedef enum {
    Q2_IDLE,
    Q2_WAIT_READY,
    Q2_WAIT_START_ACK,
    Q2_FINISHED
} Q2_STATE;

extern Q1_STATE question1;
extern Q2_STATE question2;

int8_t menu1(void);
void menu_mode(uint8_t mode);
void question_1_start(void);
void question_1_stop(void);
void question_1_state_machine(void);
void question_2_start(void);
void question_2_stop(void);
void question_2_state_machine(void);

#endif
