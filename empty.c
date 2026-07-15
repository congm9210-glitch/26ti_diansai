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
#include "uart.h"
#include "key.h"
#include <stdio.h>
#include "motor.h"
#include "HUIDU.h"

#define LINE_FOLLOW_DISPLAY_MS       100U
#define MOTOR_A_FORWARD_DIRECTION    0U
#define MOTOR_B_FORWARD_DIRECTION    1U

volatile int8_t flag = 0;

int main(void)
    {
    SYSCFG_DL_init();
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
    //给按键和编码器的输入引脚加上滤波器，防止抖动
    DL_GPIO_setUpperPinsInputFilter(GPIOA,
        DL_GPIO_PIN_21_INPUT_FILTER_8_CYCLES |
            DL_GPIO_PIN_22_INPUT_FILTER_8_CYCLES);
    DL_GPIO_setUpperPinsInputFilter(GPIOB,
        DL_GPIO_PIN_24_INPUT_FILTER_8_CYCLES |
            DL_GPIO_PIN_20_INPUT_FILTER_8_CYCLES);
    //清除中断残留
    DL_GPIO_clearInterruptStatus(KEY_PORT, KEY_key1_PIN | KEY_key2_PIN | KEY_key3_PIN);
    DL_GPIO_clearInterruptStatus(DC_MOTOR_AA_PORT, DC_MOTOR_AA_PIN);
    DL_GPIO_clearInterruptStatus(DC_MOTOR_BA_PORT, DC_MOTOR_BA_PIN);
    //设置中断优先级 编码器的中断优先级高于按键的
    NVIC_SetPriority(GPIO_MULTIPLE_GPIOA_INT_IRQN, 0U);//按键和编码器的中断优先级
    NVIC_SetPriority(MOTOR_PID_INST_INT_IRQN, 1U);//速度环的中断优先级
    //使能中断
    NVIC_EnableIRQ(GPIO_MULTIPLE_GPIOA_INT_IRQN);
    NVIC_EnableIRQ(DC_MOTOR_GPIOB_INT_IRQN);

    OLED_Init();
    OLED_ColorTurn(0);
    OLED_DisplayTurn(0);
    OLED_Clear();
    OLED_ShowString(0, 0, (u8 *) "Hello!", 16);
    OLED_Refresh();
    delay_ms(500U);

    /* Start both speed loops and the 20 ms line-following loop from rest. */
    DL_Timer_stopCounter(MOTOR_PID_INST);
    DL_Timer_clearInterruptStatus(MOTOR_PID_INST,DL_TIMER_INTERRUPT_LOAD_EVENT);
    
    huidu_pid_reset(&huidu_pid);
    speed_pid_reset();
    motor_init(1U);
    motor_init(2U);
    motor_set_direction(MOTOR_A_FORWARD_DIRECTION, 1U);
    motor_set_direction(MOTOR_B_FORWARD_DIRECTION, 2U);

    while (1) 
    {
        int32_t speed_A_mm_s = (int32_t) (motor_A.speed * 1000.0f);
        int32_t speed_B_mm_s = (int32_t) (motor_B.speed * 1000.0f);
        int32_t position_tenths = (int32_t) (huidu_pid.position * 10.0f);
        char line[20];

        OLED_Clear();
        snprintf(line, sizeof(line), "A:%ld B:%ld",
            (long) speed_A_mm_s, (long) speed_B_mm_s);
        OLED_ShowString(0, 0, (u8 *) line, 16);
        snprintf(line, sizeof(line), "P:%ld S:%02X L:%u",
            (long) position_tenths,
            (unsigned int) huidu_pid.sensor_state,
            (unsigned int) huidu_pid.line_lost);
        OLED_ShowString(0, 16, (u8 *) line, 16);
        OLED_Refresh();
        delay_ms(LINE_FOLLOW_DISPLAY_MS);
    }
}
