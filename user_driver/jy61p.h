#ifndef JY61P_H
#define JY61P_H

#include <stdint.h>

#define JY61P_FRAME_LENGTH       11U
#define JY61P_FRAME_HEADER       0x55U
#define JY61P_ANGLE_FRAME_TYPE   0x53U

extern volatile int16_t jy61p_yaw_raw;

typedef struct {
    volatile float target_angle;
    volatile float current_angle;
    volatile float last_sensor_angle;
    volatile float error;
    volatile float error_integral;
    volatile float last_error;
    volatile float output;

    volatile float kp;
    volatile float ki;
    volatile float kd;
    volatile float output_limit;
    volatile uint8_t angle_initialized;
    volatile uint8_t reached_count;
    volatile uint8_t reached;
} Spin_PID_t;

typedef struct {
    volatile float target_angle;
    volatile float current_angle;
    volatile float error;
    volatile float error_integral;
    volatile float last_error;
    volatile float output;

    volatile float kp;
    volatile float ki;
    volatile float kd;
    volatile float output_limit;
} Angle_PID_t;

extern Spin_PID_t spin_pid;
extern Angle_PID_t angle_pid;

void JY61P_ParseByte(uint8_t data);
float JY61P_RawToDegrees(int16_t yaw_raw);
void JY61P_SetYawZero(Spin_PID_t *pid);
void JY61P_UpdateRelativeAngle(Spin_PID_t *pid);
float spin_pid_calculate(Spin_PID_t *pid);
void spin_pid_reset(Spin_PID_t *pid);
float angle_pid_calculate(Angle_PID_t *pid);
void angle_pid_reset(Angle_PID_t *pid);

#endif
