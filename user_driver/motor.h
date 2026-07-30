#ifndef MOTOR_H
#define MOTOR_H

#include "ti_msp_dl_config.h"

#define PI                                  3.1415926f

/* MG513XP28: 13 Hall pulses/rev, 28:1 gearbox, A-phase rising edge only. */
#define MOTOR_ENCODER_PULSES_PER_REV        13U
#define MOTOR_GEAR_RATIO                    28U
#define MOTOR_ENCODER_EDGE_MULTIPLIER       1U
#define MOTOR_ENCODER_COUNTS_PER_WHEEL_REV  \
    (MOTOR_ENCODER_PULSES_PER_REV * MOTOR_GEAR_RATIO * \
        MOTOR_ENCODER_EDGE_MULTIPLIER)

#define MOTOR_WHEEL_DIAMETER_M              0.065f

typedef struct {
    uint8_t motor_id;
    volatile uint8_t pid_enabled;
    volatile uint32_t last_encoder_count;

    volatile float speed_raw;
    volatile float speed;
    volatile float target_speed;
    volatile float error;
    volatile float error_integral;
    volatile float integral_weight;
    volatile float pwm_output;
    volatile float last_error;

    volatile float kp;
    volatile float ki;
    volatile float kd;
} MotorPID_t;

extern MotorPID_t motor_A;
extern MotorPID_t motor_B;

void set_PWM_duty_cycle(float duty_cycle, uint8_t motor_id);
void motor_init(uint8_t motor_id);  
void motor_set_direction(uint8_t direction, uint8_t motor_id);
void motor_set_target_speed(float speed_m_s, uint8_t motor_id);
void MOTOR_PID_INST_IRQHandler(void);
void speed_pid_reset(void);
void encoder_init(void);
void start_car(void);
void stop_xunji(void);
#endif // !PWM_H
