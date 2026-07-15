#include "key.h"
#include "delay.h"

#define KEY_DEBOUNCE_MS 20

extern volatile int8_t flag;

volatile int32_t encoder_count_A = 0;
volatile int32_t encoder_count_B = 0;
volatile uint32_t encoder_irq_hits_A = 0;
volatile uint32_t encoder_irq_hits_B = 0;

uint8_t get_key_state(uint32_t key) {
    uint32_t high_bits = DL_GPIO_readPins(KEY_PORT, key); // 0x00000040 0b01000000 PB6 0~31

    if ((high_bits & key) == 0) {
        return 0;
    }

    delay_ms(KEY_DEBOUNCE_MS);
    high_bits = DL_GPIO_readPins(KEY_PORT, key);
    if ((high_bits & key) == 0) {
        return 0;
    }

    while ((DL_GPIO_readPins(KEY_PORT, key) & key) != 0) {
    }
    delay_ms(KEY_DEBOUNCE_MS);

    return 1;
}

void GROUP1_IRQHandler(void)
{
    switch (DL_GPIO_getPendingInterrupt(GPIOB)) {
    case KEY_key1_IIDX:
        flag = (flag + 1) % 3;
        break;

    case KEY_key2_IIDX:
        flag = (flag + 3 - 1) % 3;
        break;

    case DC_MOTOR_BA_IIDX:
        if ((DL_GPIO_readPins(DC_MOTOR_BA_PORT, DC_MOTOR_BA_PIN) &
                DC_MOTOR_BA_PIN) != 0) {
            encoder_irq_hits_B++;

            if ((DL_GPIO_readPins(DC_MOTOR_BB_PORT, DC_MOTOR_BB_PIN) &
                    DC_MOTOR_BB_PIN) != 0) {
                encoder_count_B++;
            } else {
                encoder_count_B--;
            }
        }
        break;

    default:
        break;
    }

switch (DL_GPIO_getPendingInterrupt(GPIOA)) {
    case DC_MOTOR_AA_IIDX:
        if ((DL_GPIO_readPins(DC_MOTOR_AA_PORT, DC_MOTOR_AA_PIN) &
                DC_MOTOR_AA_PIN) != 0) {
            encoder_irq_hits_A++;

            if ((DL_GPIO_readPins(DC_MOTOR_AB_PORT, DC_MOTOR_AB_PIN) &
                    DC_MOTOR_AB_PIN) != 0) {
                encoder_count_A++;
            } else {
                encoder_count_A--;
            }
        }
        break;
    default:
        break;
    }
}

/*
void GROUP1_IRQHandler(void)
{
    switch (DL_GPIO_getPendingInterrupt(GPIOB)) {
    case KEY_key9_IIDX:
            flag = (flag + 1) % 3;
        break;
    case KEY_key10_IIDX:
        flag = (flag + 3 - 1) % 3;
        break;
    default:
        break;
    }

    switch (DL_GPIO_getPendingInterrupt(GPIOA)) {
    case DC_MOTOR_AA_IIDX:
        if ((DL_GPIO_readPins(DC_MOTOR_AB_PORT, DC_MOTOR_AB_PIN) & DC_MOTOR_AB_PIN) != 0) {
            encoder_count++;
        } else {
            encoder_count--;
        }
        break;
    default:
        break;
    }
}
*/
