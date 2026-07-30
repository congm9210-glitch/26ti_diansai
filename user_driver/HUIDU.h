#ifndef HUIDU_H
#define HUIDU_H

#include "ti_msp_dl_config.h"

typedef struct {
    volatile uint8_t sensor_state;
    volatile uint8_t active_count;
    volatile uint8_t line_lost;
    volatile uint8_t finish_confirm_count;
    volatile uint8_t finish_confirmed;
    volatile uint8_t line_lost_count;
    volatile uint8_t line_lost_confirmed;

    volatile float position;
    volatile float error;
    volatile float error_integral;
    volatile float last_error;
    volatile float output;

    volatile float kp;
    volatile float ki;
    volatile float kd;
    volatile float output_limit;
} HuiduPID_t;

extern HuiduPID_t huidu_pid;

uint8_t xunji(void);
float huidu_pid_calculate(HuiduPID_t *pid);
void huidu_pid_reset(HuiduPID_t *pid);

#endif
