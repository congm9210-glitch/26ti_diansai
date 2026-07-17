#include "uart.h"
#include "jy61p.h"
#include <stdarg.h>
#include <stdio.h>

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

void UART_0_INST_IRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(UART_0_INST)) {
    case DL_UART_IIDX_RX:
    {
        uint8_t data = DL_UART_receiveData(UART_0_INST);
        JY61P_ParseByte(data);
        break;
    }

    default:
        break;
    }
}
