#ifndef MOTOR_H
#define MOTOR_H

#include "ti_msp_dl_config.h"
#define PI 3.1415926f
#define encoder_cpr 260U
#define wheel_diameter 0.048f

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
typedef enum
{
    NO_PID,
    STRAIGHT_PID,
    LINE_PID,
    SPIN_PID,
    ANGLE_PID
}PID_STATE;

extern MotorPID_t motor_A;
extern MotorPID_t motor_B;
extern volatile PID_STATE pid_state;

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
