#ifndef UART_H
#define UART_H  

#include "ti_msp_dl_config.h"

#define UART_FRAME_HEADER          0xAAU
#define UART_Q2_HELLO              0x55U
#define UART_Q2_READY_REPLY        0x55U
#define UART_Q2_START              0x56U
#define UART_Q2_START_ACK          0x56U

void UART_send_char(UART_Regs *uart,const uint8_t c);
void UART_send_string(UART_Regs *uart,const char *str);
void UART_printf(UART_Regs *uart, const char *format, ...);
void UART_send_frame(UART_Regs *uart, uint8_t command);
void UART0_reset_rx_frame(void);
uint8_t UART0_take_rx_frame(uint8_t *command);

#endif 
