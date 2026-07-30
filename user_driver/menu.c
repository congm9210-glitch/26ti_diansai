#include "menu.h"
#include "buzzer.h"
#include "key.h"
#include "oled.h"
#include "motor.h"
#include "HUIDU.h"
#include "uart.h"
#include "icm45686.h"

#define Q2_RETRY_PERIOD_MS 300U

Q1_STATE question1 = Q1_STOP;
Q2_STATE question2 = Q2_IDLE;

static uint32_t q1_start_ms = 0U;
static uint32_t q1_elapsed_ms = 0U;
static uint32_t q2_last_send_ms = 0U;

static void menu_show_main_cursor(uint8_t selection)
{
    uint8_t i;

    for (i = 0U; i < 5U; i++) {
        OLED_ShowString(0, (uint8_t) (i * 12U), (u8 *) " ", 12);
    }
    OLED_ShowString(
        0, (uint8_t) ((selection - 1U) * 12U), (u8 *) "*", 12);
    OLED_Refresh();
}

static void menu_show_q_cursor(uint8_t selection)
{
    OLED_ShowString(0, 0, (u8 *) " ", 16);
    OLED_ShowString(0, 16, (u8 *) " ", 16);
    OLED_ShowString(
        0, (uint8_t) ((selection - 1U) * 16U), (u8 *) "*", 16);
    OLED_Refresh();
}

static void menu_show_run_state(const char *text)
{
    OLED_ShowString(16, 48, (u8 *) "          ", 16);
    OLED_ShowString(16, 48, (u8 *) text, 16);
    OLED_Refresh();
}

static void menu_show_q_screen(uint8_t selection)
{
    OLED_Clear();
    OLED_ShowString(16, 0, (u8 *) "STOP", 16);
    OLED_ShowString(16, 16, (u8 *) "START", 16);
    OLED_ShowString(16, 32, (u8 *) "K3 BACK", 16);
    OLED_ShowString(16, 48, (u8 *) "IDLE", 16);
    menu_show_q_cursor(selection);
}

static void menu_wait_key3(void)
{
    while (Key3 == 0) {
    }
    Key3 = 0;
}

static void menu_show_q1_result(Q1_STATE state)
{
    uint32_t seconds = q1_elapsed_ms / 1000U;
    uint32_t milliseconds = q1_elapsed_ms % 1000U;
    uint8_t second_digits = 1U;
    uint8_t x;

    if (seconds >= 100U) {
        second_digits = 3U;
    } else if (seconds >= 10U) {
        second_digits = 2U;
    }

    OLED_Clear();
    if (state == Q1_FINISHED) {
        OLED_ShowString(0, 0, (u8 *) "Q1 FINISHED", 16);
    } else {
        OLED_ShowString(0, 0, (u8 *) "Q1 LINE LOST", 16);
    }

    OLED_ShowString(0, 16, (u8 *) "TIME:",16);
    OLED_ShowNum(40, 16, seconds, second_digits, 16);
    x = (uint8_t) (40U + second_digits * 8U);
    OLED_ShowChar(x, 16, '.', 16);
    OLED_ShowNum((uint8_t) (x + 8U), 16, milliseconds, 3U, 16);
    OLED_ShowString(0, 48, (u8 *) "K3 BACK", 16);
    OLED_Refresh();
}

static void menu_show_q2_result(void)
{
    OLED_Clear();
    OLED_ShowString(0, 0, (u8 *) "Q2 CONNECTED", 16);
    OLED_ShowString(0, 16, (u8 *) "AA56 ACK", 16);
    OLED_ShowString(0, 48, (u8 *) "K3 BACK", 16);
    OLED_Refresh();
}

static void menu_mode_not_ready(uint8_t mode)
{
    key_reset();
    OLED_Clear();
    OLED_ShowString(0, 0, (u8 *) "MODE", 16);
    OLED_ShowNum(32, 0, mode, 1, 16);
    OLED_ShowString(0, 16, (u8 *) "NOT READY", 16);
    OLED_ShowString(0, 48, (u8 *) "K3 BACK", 16);
    OLED_Refresh();
    menu_wait_key3();
}

static void menu_mode_icm_test(void)
{
    uint32_t last_update_ms;
    uint32_t last_display_ms;
    uint32_t now_ms;
    uint32_t elapsed_ms;
    uint32_t yaw_tenth_abs;
    int32_t yaw_tenth;
    float yaw_snapshot;

    key_reset();
    OLED_Clear();
    OLED_ShowString(0, 0, (u8 *) "ICM YAW TEST", 16);

    if (icm45686_ready == 0U) {
        OLED_ShowString(0, 16, (u8 *) "ICM ERROR", 16);
        OLED_ShowString(0, 48, (u8 *) "K3 BACK", 16);
        OLED_Refresh();
        menu_wait_key3();
        return;
    }

    OLED_ShowString(0, 32, (u8 *) "K2 ZERO", 16);
    OLED_ShowString(64, 32, (u8 *) "K3 BACK", 16);
    OLED_Refresh();

    last_update_ms = system_ms;
    last_display_ms = system_ms;

    while (1) {
        now_ms = system_ms;
        elapsed_ms = now_ms - last_update_ms;

        if (elapsed_ms >= 5U) {
            ICM45686_UpdateYaw((float) elapsed_ms * 0.001f);
            last_update_ms = now_ms;
        }

        if ((now_ms - last_display_ms) >= 50U) {
            yaw_snapshot = icm45686_yaw_deg;
            yaw_tenth = (int32_t) (yaw_snapshot * 10.0f);
            if (yaw_tenth < 0) {
                yaw_tenth_abs = (uint32_t) (-yaw_tenth);
                OLED_ShowChar(0, 16, '-', 16);
            } else {
                yaw_tenth_abs = (uint32_t) yaw_tenth;
                OLED_ShowChar(0, 16, '+', 16);
            }

            OLED_ShowNum(8, 16, yaw_tenth_abs / 10U, 3U, 16);
            OLED_ShowChar(32, 16, '.', 16);
            OLED_ShowNum(40, 16, yaw_tenth_abs % 10U, 1U, 16);
            OLED_ShowString(48, 16, (u8 *) " deg   ", 16);
            OLED_Refresh();
            last_display_ms = now_ms;
        }

        if (Key2 != 0) {
            Key2 = 0;
            ICM45686_SetYawZero();
        }

        if (Key3 != 0) {
            Key3 = 0;
            return;
        }
    }
}

int8_t menu1(void)
{
    uint8_t selection = 1U;

    key_reset();
    OLED_Clear();
    OLED_ShowString(16, 0, (u8 *) "MODE1", 12);
    OLED_ShowString(16, 12, (u8 *) "MODE2", 12);
    OLED_ShowString(16, 24, (u8 *) "MODE3", 12);
    OLED_ShowString(16, 36, (u8 *) "MODE4", 12);
    OLED_ShowString(16, 48, (u8 *) "MODE5", 12);
    menu_show_main_cursor(selection);

    while (1) {
        if (Key1 != 0) {
            Key1 = 0;
            selection++;
            if (selection > 5U) {
                selection = 1U;
            }
            menu_show_main_cursor(selection);
        }

        if (Key2 != 0) {
            Key2 = 0;
            return (int8_t) selection;
        }
    }
}

static void menu_mode_question_1(void)
{
    uint8_t selection = 1U;

    question_1_stop();
    key_reset();
    menu_show_q_screen(selection);

    while (1) {
        if (Key1 != 0) {
            Key1 = 0;
            selection++;
            if (selection > 2U) {
                selection = 1U;
            }
            menu_show_q_cursor(selection);
        }

        if (Key2 != 0) {
            Key2 = 0;
            if (selection == 1U) {
                question_1_stop();
                menu_show_run_state("STOPPED");
            } else {
                question_1_start();
                menu_show_run_state("RUNNING");
            }
        }

        if (question1 == Q1_XUNJI) {
            question_1_state_machine();
        }

        if ((question1 == Q1_FINISHED) || (question1 == Q1_LINE_LOST)) {
            menu_show_q1_result(question1);
            menu_wait_key3();
            question_1_stop();
            return;
        }

        if (Key3 != 0) {
            Key3 = 0;
            question_1_stop();
            return;
        }
    }
}

static void menu_mode_question_2(void)
{
    uint8_t selection = 1U;
    Q2_STATE previous_state;

    question_2_stop();
    key_reset();
    menu_show_q_screen(selection);

    while (1) {
        if (Key1 != 0) {
            Key1 = 0;
            selection++;
            if (selection > 2U) {
                selection = 1U;
            }
            menu_show_q_cursor(selection);
        }

        if (Key2 != 0) {
            Key2 = 0;
            if (selection == 1U) {
                question_2_stop();
                menu_show_run_state("STOPPED");
            } else {
                question_2_start();
                menu_show_run_state("WAIT READY");
            }
        }

        previous_state = question2;
        question_2_state_machine();

        if ((previous_state == Q2_WAIT_READY) &&
                (question2 == Q2_WAIT_START_ACK)) {
            menu_show_run_state("WAIT ACK");
        }

        if (question2 == Q2_FINISHED) {
            menu_show_q2_result();
            menu_wait_key3();
            question_2_stop();
            return;
        }

        if (Key3 != 0) {
            Key3 = 0;
            question_2_stop();
            return;
        }
    }
}

void menu_mode(uint8_t mode)
{
    switch (mode) {
    case 1U:
        menu_mode_question_1();
        break;

    case 2U:
        menu_mode_question_2();
        break;

    case 5U:
        menu_mode_icm_test();
        break;

    default:
        menu_mode_not_ready(mode);
        break;
    }
}

void question_1_start(void)
{
    buzzer_one_times();
    q1_elapsed_ms = 0U;
    q1_start_ms = system_ms;
    question1 = Q1_XUNJI;
    start_car();
}

void question_1_stop(void)
{
    stop_xunji();
    q1_start_ms = 0U;
    q1_elapsed_ms = 0U;
    question1 = Q1_STOP;
}

void question_1_state_machine(void)
{
    switch (question1) {
    case Q1_STOP:
        break;

    case Q1_XUNJI:
        if (huidu_pid.finish_confirmed != 0U) {
            q1_elapsed_ms = system_ms - q1_start_ms;
            stop_xunji();
            question1 = Q1_FINISHED;
            buzzer_one_times();
        } else if (huidu_pid.line_lost_confirmed != 0U) {
            q1_elapsed_ms = system_ms - q1_start_ms;
            stop_xunji();
            question1 = Q1_LINE_LOST;
        }
        break;

    case Q1_FINISHED:
    case Q1_LINE_LOST:
        break;

    default:
        question_1_stop();
        break;
    }
}

void question_2_start(void)
{
    UART0_reset_rx_frame();
    UART_send_frame(UART_0_INST, UART_Q2_HELLO);
    q2_last_send_ms = system_ms;
    question2 = Q2_WAIT_READY;
}

void question_2_stop(void)
{
    UART0_reset_rx_frame();
    q2_last_send_ms = 0U;
    question2 = Q2_IDLE;
}

void question_2_state_machine(void)
{
    uint8_t command;

    switch (question2) {
    case Q2_IDLE:
        break;

    case Q2_WAIT_READY:
        if ((UART0_take_rx_frame(&command) != 0U) &&
                (command == UART_Q2_READY_REPLY)) {
            buzzer_one_times();
            UART_send_frame(UART_0_INST, UART_Q2_START);
            q2_last_send_ms = system_ms;
            question2 = Q2_WAIT_START_ACK;
        } else if ((uint32_t) (system_ms - q2_last_send_ms) >=
                Q2_RETRY_PERIOD_MS) {
            UART_send_frame(UART_0_INST, UART_Q2_HELLO);
            q2_last_send_ms = system_ms;
        }
        break;

    case Q2_WAIT_START_ACK:
        if ((UART0_take_rx_frame(&command) != 0U) &&
                (command == UART_Q2_START_ACK)) {
            question2 = Q2_FINISHED;
        } else if ((uint32_t) (system_ms - q2_last_send_ms) >=
                Q2_RETRY_PERIOD_MS) {
            UART_send_frame(UART_0_INST, UART_Q2_START);
            q2_last_send_ms = system_ms;
        }
        break;

    case Q2_FINISHED:
        break;

    default:
        question_2_stop();
        break;
    }
}
