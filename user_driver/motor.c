#include "motor.h"
#include "key.h"
#include "delay.h"
#include "HUIDU.h"
#include "jy61p.h"

#define PWMAB_PERIOD_COUNT 4000U//相当于ARR
#define MOTOR_SPEED_SAMPLE_TIME_S 0.02f//近中段的周期
#define MOTOR_SPEED_FILTER_LAST_WEIGHT 0.5f
#define MOTOR_SPEED_FILTER_NOW_WEIGHT 0.5f//一节低通滤波

#define MOTOR_PID_FULL_INTEGRAL_ERROR 0.03f
#define MOTOR_PID_STOP_INTEGRAL_ERROR 0.08f
#define LINE_FOLLOW_BASE_SPEED_M_S 0.25f
#define MOTOR_PID_INTEGRAL_LIMIT 0.30f//变速积分的参数

volatile PID_STATE pid_state = NO_PID;
static void motor_pid_reset(MotorPID_t *motor);

void start_car(void)
{
    DL_GPIO_setPins(DC_MOTOR_STBY_PORT, DC_MOTOR_STBY_PIN);
    speed_pid_reset();
    huidu_pid_reset(&huidu_pid);

    DL_GPIO_clearInterruptStatus(DC_MOTOR_AA_PORT, DC_MOTOR_AA_PIN);
    DL_GPIO_clearInterruptStatus(DC_MOTOR_BA_PORT, DC_MOTOR_BA_PIN);
    DL_Timer_clearInterruptStatus(MOTOR_PID_INST, DL_TIMER_INTERRUPT_LOAD_EVENT);
    NVIC_ClearPendingIRQ(MOTOR_PID_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(DC_MOTOR_GPIOB_INT_IRQN);

    DL_Timer_startCounter(PWMAB_INST);
    DL_Timer_startCounter(MOTOR_PID_INST);
    NVIC_EnableIRQ(DC_MOTOR_GPIOB_INT_IRQN);
    NVIC_EnableIRQ(MOTOR_PID_INST_INT_IRQN);
}
void stop_xunji(void)
{
    NVIC_DisableIRQ(MOTOR_PID_INST_INT_IRQN);
    NVIC_DisableIRQ(DC_MOTOR_GPIOB_INT_IRQN);
    DL_Timer_stopCounter(MOTOR_PID_INST);
    speed_pid_reset();
    huidu_pid_reset(&huidu_pid);
    DL_GPIO_clearPins(DC_MOTOR_STBY_PORT, DC_MOTOR_STBY_PIN);

    DL_GPIO_clearInterruptStatus(DC_MOTOR_AA_PORT, DC_MOTOR_AA_PIN);
    DL_GPIO_clearInterruptStatus(DC_MOTOR_BA_PORT, DC_MOTOR_BA_PIN);
    DL_Timer_clearInterruptStatus(MOTOR_PID_INST, DL_TIMER_INTERRUPT_LOAD_EVENT);
    NVIC_ClearPendingIRQ(MOTOR_PID_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(DC_MOTOR_GPIOB_INT_IRQN);
}

void encoder_init(void)
{
       DL_GPIO_initDigitalInputFeatures(DC_MOTOR_AA_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_DOWN,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(DC_MOTOR_AB_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_DOWN,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(DC_MOTOR_BA_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_DOWN,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(DC_MOTOR_BB_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_DOWN,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    //加上滤波器，防止抖动
    DL_GPIO_setUpperPinsInputFilter(GPIOA,
        DL_GPIO_PIN_21_INPUT_FILTER_8_CYCLES |
            DL_GPIO_PIN_22_INPUT_FILTER_8_CYCLES);
    DL_GPIO_setUpperPinsInputFilter(GPIOB,
        DL_GPIO_PIN_24_INPUT_FILTER_8_CYCLES |
            DL_GPIO_PIN_20_INPUT_FILTER_8_CYCLES);
    //清除中断残留;
    DL_GPIO_clearInterruptStatus(DC_MOTOR_AA_PORT, DC_MOTOR_AA_PIN);
    DL_GPIO_clearInterruptStatus(DC_MOTOR_BA_PORT, DC_MOTOR_BA_PIN);
}
MotorPID_t motor_A = {
    .motor_id = 1U,
    .kp = 200.0f,
    .ki = 1000.0f,
    .kd = 0.0f
};

MotorPID_t motor_B = {
    .motor_id = 2U,
    .kp = 200.0f,
    .ki = 1000.0f,
    .kd = 0.0f
};

static MotorPID_t *motor_get_by_id(uint8_t motor_id)
{
    if (motor_id == 1U) {
        return &motor_A;
    }
    if (motor_id == 2U) {
        return &motor_B;
    }
    return 0;
}

void set_PWM_duty_cycle(float duty_cycle, uint8_t motor_id) {
    uint32_t compare_value;

    if ((motor_id != 1U) && (motor_id != 2U)) {
        return;
    }

    if (duty_cycle > 100.0f) {
        duty_cycle = 100.0f;
    } else if (duty_cycle < -100.0f) {
        duty_cycle = -100.0f;
    }

    if (duty_cycle < 0.0f) {
        duty_cycle = -duty_cycle;
        if (motor_id == 1U) {
            motor_set_direction(1U, 1U);
        } else {
            motor_set_direction(0U, 2U);
        }
    } else {
        if (motor_id == 1U) {
            motor_set_direction(0U, 1U);
        } else {
            motor_set_direction(1U, 2U);
        }
    }

    compare_value = (uint32_t) ((PWMAB_PERIOD_COUNT * duty_cycle) / 100.0f);

    if(motor_id == 1) {
        DL_TimerG_setCaptureCompareValue(PWMAB_INST, compare_value, GPIO_PWMAB_C0_IDX);
    }else if(motor_id == 2) {
        DL_TimerG_setCaptureCompareValue(PWMAB_INST, compare_value, GPIO_PWMAB_C1_IDX);
    }
}

void motor_init(uint8_t motor_id) {
    // Initialize the GPIO pins for motor control
    DL_GPIO_setPins(DC_MOTOR_STBY_PORT, DC_MOTOR_STBY_PIN);
    if(motor_id == 1) {
        DL_Timer_startCounter(PWMAB_INST);
        motor_set_direction(0, motor_id);
        set_PWM_duty_cycle(0, motor_id); // Start with 0% duty cycle
    }
    else if(motor_id == 2) {
        // Initialize for motor 2 if needed
        DL_Timer_startCounter(PWMAB_INST);
        motor_set_direction(1, motor_id);
        set_PWM_duty_cycle(0, motor_id); // Start with 0% duty cycle
    }
    speed_pid_reset();
}
//0正转 1反转 可能不准啊
void motor_set_direction(uint8_t direction, uint8_t motor_id) {
    if(motor_id == 1) {
        if (direction == 0) { // Forward
            DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_clearPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        } else { // Reverse
            DL_GPIO_clearPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
    }
    else if(motor_id == 2) {
        // Set direction for motor 2 if needed
        if (direction == 0) { // Forward
            DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
            DL_GPIO_clearPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        } else { // Reverse
            DL_GPIO_clearPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        }
    }
}   

void motor_set_target_speed(float speed_m_s, uint8_t motor_id)
{
    MotorPID_t *motor = motor_get_by_id(motor_id);

    if (motor != 0) {
        motor->target_speed = speed_m_s;
        motor->pid_enabled = 1U;
    }
}

static void motor_pid_reset(MotorPID_t *motor)
{
    motor->target_speed = 0.0f;
    motor->speed_raw = 0.0f;
    motor->speed = 0.0f;
    motor->error = 0.0f;
    motor->error_integral = 0.0f;
    motor->integral_weight = 0.0f;
    motor->pwm_output = 0.0f;
    motor->last_error = 0.0f;
    motor->pid_enabled = 0U;
}

void speed_pid_reset(void)
{
    motor_pid_reset(&motor_A);
    motor_pid_reset(&motor_B);
    motor_A.last_encoder_count = encoder_irq_hits_A;
    motor_B.last_encoder_count = encoder_irq_hits_B;
    set_PWM_duty_cycle(0.0f, 1);
    set_PWM_duty_cycle(0.0f, 2);
}

static void motor_speed_update(MotorPID_t *motor, uint32_t encoder_count)
{
    uint32_t delta_count = encoder_count - motor->last_encoder_count;

    motor->last_encoder_count = encoder_count;
    motor->speed_raw = (((float) delta_count / encoder_cpr) * PI *
        wheel_diameter) / MOTOR_SPEED_SAMPLE_TIME_S;
    motor->speed = motor->speed * MOTOR_SPEED_FILTER_LAST_WEIGHT +
        motor->speed_raw * MOTOR_SPEED_FILTER_NOW_WEIGHT;
}

static void motor_speed_pid_calculate(MotorPID_t *motor)
{
    float abs_speed_error;

    motor->error = motor->target_speed - motor->speed;
    abs_speed_error = (motor->error >= 0.0f) ? motor->error : -motor->error;

    if (abs_speed_error <= MOTOR_PID_FULL_INTEGRAL_ERROR) {
        motor->integral_weight = 1.0f;
    } else if (abs_speed_error >= MOTOR_PID_STOP_INTEGRAL_ERROR) {
        motor->integral_weight = 0.0f;
    } else {
        motor->integral_weight =
            (MOTOR_PID_STOP_INTEGRAL_ERROR - abs_speed_error) /
            (MOTOR_PID_STOP_INTEGRAL_ERROR -
                MOTOR_PID_FULL_INTEGRAL_ERROR);
    }

    motor->error_integral += motor->error * motor->integral_weight *
        MOTOR_SPEED_SAMPLE_TIME_S;

    if (motor->error_integral > MOTOR_PID_INTEGRAL_LIMIT) {
        motor->error_integral = MOTOR_PID_INTEGRAL_LIMIT;
    } else if (motor->error_integral < -MOTOR_PID_INTEGRAL_LIMIT) {
        motor->error_integral = -MOTOR_PID_INTEGRAL_LIMIT;
    }

    motor->pwm_output = motor->kp * motor->error +
        motor->ki * motor->error_integral +
        motor->kd * ((motor->error - motor->last_error) /
            MOTOR_SPEED_SAMPLE_TIME_S);//pid计算

    if (motor->pwm_output > 100.0f) {
        motor->pwm_output = 100.0f;
    } else if (motor->pwm_output < 0.0f) {
        motor->pwm_output = 0.0f;
    }

    set_PWM_duty_cycle(motor->pwm_output, motor->motor_id);
    motor->last_error = motor->error;
}

void MOTOR_PID_INST_IRQHandler(void)
{
    static float last_speed_delta = 0.0f;

    switch (DL_Timer_getPendingInterrupt(MOTOR_PID_INST)) {
    case DL_TIMER_IIDX_LOAD: {
        float base_speed = LINE_FOLLOW_BASE_SPEED_M_S;
        float speed_delta;
        float spin_output;
        float angle_speed_delta;

        motor_speed_update(&motor_A, encoder_irq_hits_A);
        motor_speed_update(&motor_B, encoder_irq_hits_B);
        JY61P_UpdateRelativeAngle(&spin_pid);

        switch (pid_state) {
        case NO_PID:
            last_speed_delta = 0.0f;
            set_PWM_duty_cycle(0.0f, 1U);
            set_PWM_duty_cycle(0.0f, 2U);
            break;

        case LINE_PID:
            speed_delta = huidu_pid_calculate(&huidu_pid);

            if (huidu_pid.line_lost == 0U) {
                last_speed_delta = speed_delta;
            } else {
                speed_delta = last_speed_delta;
            }

            motor_set_target_speed(base_speed + speed_delta, 1U);
            motor_set_target_speed(base_speed - speed_delta, 2U);

            if (motor_A.pid_enabled != 0U) {
                motor_speed_pid_calculate(&motor_A);
            }
            if (motor_B.pid_enabled != 0U) {
                motor_speed_pid_calculate(&motor_B);
            }
            break;

        case STRAIGHT_PID:
            last_speed_delta = 0.0f;
            motor_set_target_speed(base_speed, 1U);
            motor_set_target_speed(base_speed, 2U);

            if (motor_A.pid_enabled != 0U) {
                motor_speed_pid_calculate(&motor_A);
            }
            if (motor_B.pid_enabled != 0U) {
                motor_speed_pid_calculate(&motor_B);
            }
            break;

        case SPIN_PID:
            spin_output = spin_pid_calculate(&spin_pid);
            set_PWM_duty_cycle(spin_output, 1U);
            set_PWM_duty_cycle(-spin_output, 2U);
            break;

        case ANGLE_PID:
            huidu_line_seen_update(&huidu_pid);
            angle_speed_delta = angle_pid_calculate(&angle_pid);
            motor_set_target_speed(base_speed + angle_speed_delta, 1U);
            motor_set_target_speed(base_speed - angle_speed_delta, 2U);

            if (motor_A.pid_enabled != 0U) {
                motor_speed_pid_calculate(&motor_A);
            }
            if (motor_B.pid_enabled != 0U) {
                motor_speed_pid_calculate(&motor_B);
            }
            break;

        default:
            set_PWM_duty_cycle(0.0f, 1U);
            set_PWM_duty_cycle(0.0f, 2U);
            break;
        }
        break;
    }

    default:
        break;
    }
}
