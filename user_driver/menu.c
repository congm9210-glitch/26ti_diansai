#include "menu.h"
#include "key.h"
#include "oled.h"
#include "motor.h"
#include "jy61p.h"
#include "HUIDU.h"
#include "delay.h"

volatile Que_2_state Q2_state = IDLE;

static void menu_show_cursor(int8_t selection)
{
    OLED_ShowString(0, 0, (u8 *) " ", 16);
    OLED_ShowString(0, 16, (u8 *) " ", 16);
    OLED_ShowString(0, 32, (u8 *) " ", 16);
    OLED_ShowString(0, 48, (u8 *) " ", 16);
    OLED_ShowString(0, (uint8_t) ((selection - 1) * 16), (u8 *) "*", 16);
    OLED_Refresh();
}

static void angle_pid_set_parameters(Angle_PID_t *pid,
    float target_angle, float kp, float ki, float kd, float output_limit)
{
    pid->target_angle = target_angle;
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->output_limit = output_limit;
    angle_pid_reset(pid);
}

void start_second_question(void)
{
    switch (Q2_state) {
    case IDLE:
        pid_state = NO_PID;
        break;

    case START_ANGLE_1:
        pid_state = ANGLE_PID;
        if (huidu_pid.line_seen_confirmed != 0U) {
            Q2_state = START_LINE;
            pid_state = LINE_PID;
        }
        break;

    case START_LINE:
        pid_state = LINE_PID;

        if (huidu_pid.line_lost_confirmed != 0U) {
            spin_pid_reset(&spin_pid);
            pid_state = SPIN_PID;
            Q2_state = START_SPIN;
        }
        break;

    case START_SPIN:
        pid_state = SPIN_PID;
        if (spin_pid.reached != 0U) {
            angle_pid_set_parameters(&angle_pid,
                280.0f, 0.005f, 0.001f, 0.0f, 0.05f);
            huidu_line_seen_reset(&huidu_pid);
            pid_state = ANGLE_PID;
            Q2_state = START_ANGLE_2;
        }
        break;

    case START_ANGLE_2:
        pid_state = ANGLE_PID;
        if (huidu_pid.line_seen_confirmed != 0U) {
            huidu_pid_reset(&huidu_pid);
            pid_state = LINE_PID;
            Q2_state = START_SECOND_LINE;
        }
        break;

    case START_SECOND_LINE:
        pid_state = LINE_PID;
        if (huidu_pid.line_lost_confirmed != 0U) {
            pid_state = NO_PID;
            Q2_state = IDLE;
        }
        break;

    default:
        pid_state = NO_PID;
        Q2_state = IDLE;
        break;
    }
}

int8_t menu1(void)
{
    int8_t selection = 1;

    key_reset();
    OLED_Clear();
    OLED_ShowString(16, 0, (u8 *) "MODE1", 16);
    OLED_ShowString(16, 16, (u8 *) "MODE2", 16);
    OLED_ShowString(16, 32, (u8 *) "MODE3", 16);
    OLED_ShowString(16, 48, (u8 *) "MODE4", 16);
    menu_show_cursor(selection);

    while (1) {
        if (Key1 != 0) {
            Key1 = 0;
            selection++;
            if (selection > 4) {
                selection = 1;
            }
            menu_show_cursor(selection);
        }

        if (Key2 != 0) {
            Key2 = 0;
            return selection;
        }
    }
}
void menu_first_question(void)
{
    int8_t selection = 1;
    uint8_t running = 0U;

    key_reset();
    OLED_Clear();
    OLED_ShowString(16, 0, (u8 *) "STOP", 16);
    OLED_ShowString(16, 16, (u8 *) "START", 16);
    OLED_ShowString(16, 32, (u8 *) "K3 BACK", 16);
    OLED_ShowString(16, 48, (u8 *) "IDLE", 16);
    menu_show_cursor(selection);

    while (1) {
        if (Key1 != 0) {
            Key1 = 0;
            selection++;
            if (selection > 2) {
                selection = 1;
            }
            menu_show_cursor(selection);
        }

        if (Key2 != 0) {
            Key2 = 0;
            if (selection == 1) {
                pid_state = NO_PID;
                stop_xunji();
                running = 0U;
            } else {
                pid_state = LINE_PID;
                start_car();
                running = 1U;
            }

            OLED_ShowString(16, 48, (u8 *) "        ", 16);
            if (running != 0U) {
                OLED_ShowString(16, 48, (u8 *) "RUNNING", 16);
            } else {
                OLED_ShowString(16, 48, (u8 *) "STOPPED", 16);
            }
            OLED_Refresh();
        }

        if (Key3 != 0) {
            Key3 = 0;
            pid_state = NO_PID;
            stop_xunji();
            return;
        }
    }
}
void menu_second_question(void)
{
    int8_t selection = 1;
    uint8_t running = 0U;

    key_reset();
    OLED_Clear();
    OLED_ShowString(16, 0, (u8 *) "STOP", 16);
    OLED_ShowString(16, 16, (u8 *) "START_2", 16);
    OLED_ShowString(16, 32, (u8 *) "K3 BACK", 16);
    OLED_ShowString(16, 48, (u8 *) "IDLE", 16);
    menu_show_cursor(selection);

    while (1) {
        if (Key1 != 0) {
            Key1 = 0;
            selection++;
            if (selection > 2) {
                selection = 1;
            }
            menu_show_cursor(selection);
        }

        if (Key2 != 0) {
            Key2 = 0;
            if (selection == 1) {
                Q2_state = IDLE;
                pid_state = NO_PID;
                stop_xunji();
                running = 0U;
            } else {
                Q2_state = IDLE;
                pid_state = NO_PID;
                stop_xunji();
                running = 0U;

                OLED_ShowString(16, 48, (u8 *) "WAIT 1S ", 16);
                OLED_Refresh();
                delay_ms(1000U);

                JY61P_SetYawZero(&spin_pid);
                angle_pid_set_parameters(&angle_pid,
                    0.0f, 0.005f, 0.001f, 0.0f, 0.05f);
                huidu_line_seen_reset(&huidu_pid);
                Q2_state = START_ANGLE_1;
                pid_state = ANGLE_PID;
                start_car();
                running = 1U;
            }

            OLED_ShowString(16, 48, (u8 *) "        ", 16);
            if (running != 0U) {
                OLED_ShowString(16, 48, (u8 *) "RUNNING", 16);
            } else {
                OLED_ShowString(16, 48, (u8 *) "STOPPED", 16);
            }
            OLED_Refresh();
        }

        if (running != 0U) {
            start_second_question();
            if (Q2_state == IDLE) {
                stop_xunji();
                running = 0U;
                OLED_ShowString(16, 48, (u8 *) "DONE    ", 16);
                OLED_Refresh();
            }
        }

        if (Key3 != 0) {
            Key3 = 0;
            Q2_state = IDLE;
            pid_state = NO_PID;
            stop_xunji();
            return;
        }
    }
}
