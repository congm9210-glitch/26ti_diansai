#include "HUIDU.h"

#define HUIDU_SAMPLE_TIME_S 0.02f
#define HUIDU_INTEGRAL_LIMIT 10.0f
#define HUIDU_LINE_LOST_CONFIRM_COUNT 14U
#define HUIDU_LINE_SEEN_CONFIRM_COUNT 6U

static const int8_t huidu_weights[8] = {
    -7, -5, -3, -1, 1, 3, 5, 7
};

HuiduPID_t huidu_pid = {
    .kp = 0.018f,
    .ki = 0.008f,
    .kd = 0.0006f,
    .output_limit = 0.20f
};

static uint8_t get_huidu_state(GPIO_Regs *gpio, uint32_t pin)
{
    uint32_t high_bits = DL_GPIO_readPins(gpio, pin);

    return ((high_bits & pin) != 0) ? 1 : 0;
}

uint8_t xunji(void)
{
    uint8_t huidu_value = 0U;

    if (get_huidu_state(HUIDU_HD1_PORT, HUIDU_HD1_PIN)) huidu_value |= (1 << 0);
    if (get_huidu_state(HUIDU_HD2_PORT, HUIDU_HD2_PIN)) huidu_value |= (1 << 1);
    if (get_huidu_state(HUIDU_HD3_PORT, HUIDU_HD3_PIN)) huidu_value |= (1 << 2);
    if (get_huidu_state(HUIDU_HD4_PORT, HUIDU_HD4_PIN)) huidu_value |= (1 << 3);
    if (get_huidu_state(HUIDU_HD5_PORT, HUIDU_HD5_PIN)) huidu_value |= (1 << 4);
    if (get_huidu_state(HUIDU_HD6_PORT, HUIDU_HD6_PIN)) huidu_value |= (1 << 5);
    if (get_huidu_state(HUIDU_HD7_PORT, HUIDU_HD7_PIN)) huidu_value |= (1 << 6);
    if (get_huidu_state(HUIDU_HD8_PORT, HUIDU_HD8_PIN)) huidu_value |= (1 << 7);

    return huidu_value;
}

float huidu_pid_calculate(HuiduPID_t *pid)
{
    uint8_t i;
    int16_t weight_sum = 0;
    uint8_t sensor_state;
    float derivative = 0.0f;

    if (pid == 0) {
        return 0.0f;
    }

    sensor_state = xunji();
    pid->sensor_state = sensor_state;
    pid->active_count = 0U;

    for (i = 0U; i < 8U; i++) {
        if ((sensor_state & (1 << i)) != 0) {
            weight_sum += huidu_weights[i];
            pid->active_count++;
        }
    }

    if (pid->active_count != 0) {
        pid->line_lost = 0;
        pid->line_lost_count = 0U;
        pid->line_lost_confirmed = 0U;
        pid->position = (float) weight_sum / (float) pid->active_count;
        pid->error = -pid->position;
        pid->error_integral += pid->error * HUIDU_SAMPLE_TIME_S;
        derivative = (pid->error - pid->last_error) / HUIDU_SAMPLE_TIME_S;
    } else {
        pid->line_lost = 1;
        if (pid->line_lost_count < HUIDU_LINE_LOST_CONFIRM_COUNT) {
            pid->line_lost_count++;
        }
        if (pid->line_lost_count >= HUIDU_LINE_LOST_CONFIRM_COUNT) {
            pid->line_lost_confirmed = 1U;
        }
    }

    if (pid->error_integral > HUIDU_INTEGRAL_LIMIT) {
        pid->error_integral = HUIDU_INTEGRAL_LIMIT;
    } else if (pid->error_integral < -HUIDU_INTEGRAL_LIMIT) {
        pid->error_integral = -HUIDU_INTEGRAL_LIMIT;
    }

    pid->output = pid->kp * pid->error +
        pid->ki * pid->error_integral +
        pid->kd * derivative;

    if (pid->output > pid->output_limit) {
        pid->output = pid->output_limit;
    } else if (pid->output < -pid->output_limit) {
        pid->output = -pid->output_limit;
    }

    if (pid->line_lost == 0U) {
        pid->last_error = pid->error;
    }
    return pid->output;
}

void huidu_pid_reset(HuiduPID_t *pid)
{
    if (pid == 0) {
        return;
    }

    pid->sensor_state = 0;
    pid->active_count = 0;
    pid->line_lost = 1;
    pid->line_lost_count = 0U;
    pid->line_lost_confirmed = 0U;
    pid->line_seen_count = 0U;
    pid->line_seen_confirmed = 0U;
    pid->position = 0.0f;
    pid->error = 0.0f;
    pid->error_integral = 0.0f;
    pid->last_error = 0.0f;
    pid->output = 0.0f;
}

void huidu_line_seen_update(HuiduPID_t *pid)
{
    if (pid == 0) {
        return;
    }

    if (xunji() != 0U) {
        if (pid->line_seen_count < HUIDU_LINE_SEEN_CONFIRM_COUNT) {
            pid->line_seen_count++;
        }
        if (pid->line_seen_count >= HUIDU_LINE_SEEN_CONFIRM_COUNT) {
            pid->line_seen_confirmed = 1U;
        }
    } else {
        pid->line_seen_count = 0U;
        pid->line_seen_confirmed = 0U;
    }
}

void huidu_line_seen_reset(HuiduPID_t *pid)
{
    if (pid == 0) {
        return;
    }

    pid->line_seen_count = 0U;
    pid->line_seen_confirmed = 0U;
}
