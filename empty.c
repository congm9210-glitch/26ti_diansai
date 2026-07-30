/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "ti_msp_dl_config.h"
#include "delay.h"
#include "oled.h"
#include "key.h"
#include "menu.h"
#include "motor.h"
#include "icm45686.h"

int main(void)
     {
    int8_t menu;
    uint8_t icm_ok;

    SYSCFG_DL_init();
    icm_ok = ICM45686_Init();
    key_init();
    encoder_init();
    motor_init(1);
    motor_init(2);
    stop_xunji();
    //设置中断优先级 编码器的中断优先级高于按键的
    NVIC_SetPriority(GPIO_MULTIPLE_GPIOA_INT_IRQN, 0U);//按键和编码器的中断优先级
    NVIC_SetPriority(MOTOR_PID_INST_INT_IRQN, 1U);//速度环的中断优先级
    NVIC_SetPriority(UART_0_INST_INT_IRQN, 2U);
    //使能中断
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOA_INT_IRQN);
    NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);

    OLED_Init();
    OLED_ColorTurn(0);
    OLED_DisplayTurn(0);
    OLED_Clear();
    if (icm_ok != 0U) {
        OLED_ShowString(0, 0, (u8 *) "ICM45686 OK", 16);
    } else {
        OLED_ShowString(0, 0, (u8 *) "ICM FAIL", 16);
        OLED_ShowString(0, 16, (u8 *) "WHO:", 16);
        OLED_ShowNum(40, 16, icm45686_who_am_i, 3, 16);
    }
    OLED_Refresh();
    delay_ms(500U);

    while (1) {
        menu = menu1();
        menu_mode((uint8_t) menu);
    }
}
