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
#include "jy61p.h"

static void OLED_ShowYaw(void)
{
    int16_t yaw_raw = jy61p_yaw_raw;
    int32_t yaw_x100 = ((int32_t)yaw_raw * 18000L) / 32768L;
    uint32_t yaw_abs;
    uint8_t sign;

    if (yaw_x100 < 0) {
        sign = '-';
        yaw_abs = (uint32_t)(-yaw_x100);
    } else {
        sign = '+';
        yaw_abs = (uint32_t)yaw_x100;
    }

    OLED_ShowString(0, 0, (u8 *)"YAW:", 16);
    OLED_ShowChar(32, 0, sign, 16);
    OLED_ShowNum(40, 0, yaw_abs / 100U, 3, 16);
    OLED_ShowChar(64, 0, '.', 16);
    OLED_ShowNum(72, 0, yaw_abs % 100U, 2, 16);
    OLED_Refresh();
}

static void menu_yaw_debug(void)
{
    key_reset();
    OLED_Clear();

    while (1) {
        if (Key3 != 0) {
            Key3 = 0;
            return;
        }

        OLED_ShowYaw();
        delay_ms(100U);
    }
}

int main(void)
              {
    int8_t menu;

    SYSCFG_DL_init();
    key_init();
    encoder_init();
    motor_init(1);
    motor_init(2);
    stop_xunji();
    NVIC_SetPriority(DC_MOTOR_GPIOB_INT_IRQN, 0U);
    //设置中断优先级 编码器的中断优先级高于按键的
    NVIC_SetPriority(GPIO_MULTIPLE_GPIOA_INT_IRQN, 0U);//按键和编码器的中断优先级
    NVIC_SetPriority(MOTOR_PID_INST_INT_IRQN, 1U);//速度环的中断优先级
    //使能中断
    NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOA_INT_IRQN);

    OLED_Init();
    OLED_ColorTurn(0);
    OLED_DisplayTurn(0);
    OLED_Clear();
    OLED_ShowString(0, 0, (u8 *) "Hello!", 16);
    OLED_Refresh();
    delay_ms(500U);
    while (1) {
        menu = menu1();
        switch (menu) {
        case 1:
            menu_first_question();
            break;

        case 2:
            menu_second_question();
            break;

        case 3:
            menu_yaw_debug();
            break;

        default:
            OLED_Clear();
            OLED_ShowString(0, 0, (u8 *) "NOT READY", 16);
            OLED_Refresh();
            delay_ms(500U);
            break;
        }
    }
}
