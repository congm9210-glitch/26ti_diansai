#include "jy61p.h"

#define SPIN_PID_SAMPLE_TIME_S       0.02f
#define SPIN_PID_INTEGRAL_LIMIT      100.0f
#define SPIN_PID_ANGLE_TOLERANCE_DEG 2.0f
#define SPIN_PID_REACHED_SAMPLES     2
#define ANGLE_PID_SAMPLE_TIME_S      0.02f
#define ANGLE_PID_INTEGRAL_LIMIT     30.0f

volatile int16_t jy61p_yaw_raw = 0;

Spin_PID_t spin_pid = {
    .target_angle = 280.0f,
    .kp = 0.5f,
    .ki = 0.13f,
    .kd = 0.1f,
    .output_limit = 20.0f
};

Angle_PID_t angle_pid = {
    .target_angle = 0.0f,
    .kp = 0.005f,
    .ki = 0.001f,
    .kd = 0.0f,
    .output_limit = 0.05f
};

void JY61P_ParseByte(uint8_t data)
{
    static uint8_t frame[JY61P_FRAME_LENGTH];
    static uint8_t index = 0U;
    uint8_t checksum = 0U;
    uint8_t i;

    if (index == 0U) {
        if (data == JY61P_FRAME_HEADER) {
            frame[index++] = data;
        }
        return;
    }

    if (index == 1U) {
        if (data == JY61P_ANGLE_FRAME_TYPE) {
            frame[index++] = data;
        } else if (data == JY61P_FRAME_HEADER) {
            frame[0] = data;
            index = 1U;
        } else {
            index = 0U;
        }
        return;
    }

    frame[index++] = data;

    if (index < JY61P_FRAME_LENGTH) {
        return;
    }

    index = 0U;

    for (i = 0U; i < (JY61P_FRAME_LENGTH - 1U); i++) {
        checksum = (uint8_t)(checksum + frame[i]);
    }

    if (checksum != frame[JY61P_FRAME_LENGTH - 1U]) {
        return;
    }

    jy61p_yaw_raw = (int16_t)((uint16_t)frame[6] |
        ((uint16_t)frame[7] << 8U));
}

float JY61P_RawToDegrees(int16_t yaw_raw)
{
    return (float)yaw_raw * (180.0f / 32768.0f);
}

void JY61P_SetYawZero(Spin_PID_t *pid)
{
    if (pid == 0) {
        return;
    }

    pid->last_sensor_angle = JY61P_RawToDegrees(jy61p_yaw_raw);
    pid->current_angle = 0.0f;
    pid->angle_initialized = 1U;
    spin_pid_reset(pid);
}

void JY61P_UpdateRelativeAngle(Spin_PID_t *pid)
{
    float sensor_angle;
    float angle_delta;

    if (pid == 0) {
        return;
    }

    sensor_angle = JY61P_RawToDegrees(jy61p_yaw_raw);

    if (pid->angle_initialized == 0U) {
        pid->last_sensor_angle = sensor_angle;
        pid->current_angle = 0.0f;
        pid->angle_initialized = 1U;
        return;
    }

    angle_delta = sensor_angle - pid->last_sensor_angle;
    if (angle_delta > 180.0f) {
        angle_delta -= 360.0f;
    } else if (angle_delta < -180.0f) {
        angle_delta += 360.0f;
    }

    pid->current_angle += angle_delta;
    pid->last_sensor_angle = sensor_angle;
}

float spin_pid_calculate(Spin_PID_t *pid)
{
    float derivative;
    float abs_error;

    if (pid == 0) {
        return 0.0f;
    }

    pid->error = pid->target_angle - pid->current_angle;
    pid->error_integral += pid->error * SPIN_PID_SAMPLE_TIME_S;

    if (pid->error_integral > SPIN_PID_INTEGRAL_LIMIT) {
        pid->error_integral = SPIN_PID_INTEGRAL_LIMIT;
    } else if (pid->error_integral < -SPIN_PID_INTEGRAL_LIMIT) {
        pid->error_integral = -SPIN_PID_INTEGRAL_LIMIT;
    }

    derivative =
        (pid->error - pid->last_error) / SPIN_PID_SAMPLE_TIME_S;

    pid->output = pid->kp * pid->error +
        pid->ki * pid->error_integral +
        pid->kd * derivative;

    if (pid->output > pid->output_limit) {
        pid->output = pid->output_limit;
    } else if (pid->output < -pid->output_limit) {
        pid->output = -pid->output_limit;
    }

    abs_error = (pid->error >= 0.0f) ? pid->error : -pid->error;
    if (abs_error <= SPIN_PID_ANGLE_TOLERANCE_DEG) {
        if (pid->reached_count < SPIN_PID_REACHED_SAMPLES) {
            pid->reached_count++;
        }
        if (pid->reached_count >= SPIN_PID_REACHED_SAMPLES) {
            pid->reached = 1U;
            pid->output = 0.0f;
        }
    } else {
        pid->reached_count = 0U;
        pid->reached = 0U;
    }

    pid->last_error = pid->error;
    return pid->output;
}

void spin_pid_reset(Spin_PID_t *pid)
{
    if (pid == 0) {
        return;
    }

    pid->error = 0.0f;
    pid->error_integral = 0.0f;
    pid->last_error = 0.0f;
    pid->output = 0.0f;
    pid->reached_count = 0U;
    pid->reached = 0U;
}

float angle_pid_calculate(Angle_PID_t *pid)
{
    float derivative;

    if (pid == 0) {
        return 0.0f;
    }

    pid->current_angle = spin_pid.current_angle;
    pid->error = pid->target_angle - pid->current_angle;
    pid->error_integral += pid->error * ANGLE_PID_SAMPLE_TIME_S;

    if (pid->error_integral > ANGLE_PID_INTEGRAL_LIMIT) {
        pid->error_integral = ANGLE_PID_INTEGRAL_LIMIT;
    } else if (pid->error_integral < -ANGLE_PID_INTEGRAL_LIMIT) {
        pid->error_integral = -ANGLE_PID_INTEGRAL_LIMIT;
    }

    derivative =
        (pid->error - pid->last_error) / ANGLE_PID_SAMPLE_TIME_S;

    pid->output = pid->kp * pid->error +
        pid->ki * pid->error_integral +
        pid->kd * derivative;

    if (pid->output > pid->output_limit) {
        pid->output = pid->output_limit;
    } else if (pid->output < -pid->output_limit) {
        pid->output = -pid->output_limit;
    }

    pid->last_error = pid->error;
    return pid->output;
}

void angle_pid_reset(Angle_PID_t *pid)
{
    if (pid == 0) {
        return;
    }

    pid->current_angle = spin_pid.current_angle;
    pid->error = 0.0f;
    pid->error_integral = 0.0f;
    pid->last_error = 0.0f;
    pid->output = 0.0f;
}
