#include "uart.h"
#include <stdarg.h>
#include <stdio.h>

static volatile uint8_t uart0_rx_command = 0U;
static volatile uint8_t uart0_frame_ready = 0U;
static uint8_t uart0_wait_command = 0U;

void UART_send_char(UART_Regs *uart,const uint8_t c)
{
    DL_UART_transmitDataBlocking(uart, c);
}
void UART_send_string(UART_Regs *uart,const char *str)
{
    while(*str)
    {
        UART_send_char(uart,*str++);
    }
}

void UART_printf(UART_Regs *uart, const char *format, ...)
{
    char buffer[128];
    va_list args;

    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    UART_send_string(uart, buffer);
}

void UART_send_frame(UART_Regs *uart, uint8_t command)
{
    UART_send_char(uart, UART_FRAME_HEADER);
    UART_send_char(uart, command);
}

void UART0_reset_rx_frame(void)
{
    uart0_rx_command = 0U;
    uart0_frame_ready = 0U;
    uart0_wait_command = 0U;
}

uint8_t UART0_take_rx_frame(uint8_t *command)
{
    if ((command == 0) || (uart0_frame_ready == 0U)) {
        return 0U;
    }

    *command = uart0_rx_command;
    uart0_frame_ready = 0U;
    return 1U;
}

static void UART0_parse_rx_byte(uint8_t data)
{
    if (uart0_wait_command == 0U) {
        if (data == UART_FRAME_HEADER) {
            uart0_wait_command = 1U;
        }
        return;
    }

    if (data == UART_FRAME_HEADER) {
        uart0_wait_command = 1U;
        return;
    }

    uart0_rx_command = data;
    uart0_frame_ready = 1U;
    uart0_wait_command = 0U;
}

void UART_0_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_0_INST)) {
    case DL_UART_MAIN_IIDX_RX:
        while (!DL_UART_Main_isRXFIFOEmpty(UART_0_INST)) {
            UART0_parse_rx_byte(
                (uint8_t) DL_UART_Main_receiveData(UART_0_INST));
        }
        break;

    default:
        break;
    }
}
