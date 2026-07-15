#include "key.h"
#include "delay.h"

#define KEY_DEBOUNCE_MS 40

typedef struct {
    volatile uint8_t armed;
    volatile uint8_t release_ms;
} KeyDebounce_t;

volatile uint32_t system_ms = 0;
volatile int8_t Key1 = 0;
volatile int8_t Key2 = 0;
volatile int8_t Key3 = 0;

volatile int32_t encoder_count_A = 0;
volatile int32_t encoder_count_B = 0;
volatile uint32_t encoder_irq_hits_A = 0;
volatile uint32_t encoder_irq_hits_B = 0;

static KeyDebounce_t key1_debounce = {1U, 0U};
static KeyDebounce_t key2_debounce = {1U, 0U};
static KeyDebounce_t key3_debounce = {1U, 0U};

static void key_debounce_init(void)
{
    key1_debounce.armed = 1U;
    key1_debounce.release_ms = 0U;
    key2_debounce.armed = 1U;
    key2_debounce.release_ms = 0U;
    key3_debounce.armed = 1U;
    key3_debounce.release_ms = 0U;
}

static void key_release_update(KeyDebounce_t *key, uint32_t pins, uint32_t pin)
{
    if (key->armed != 0U) {
        return;
    }

    if ((pins & pin) == 0U) {
        if (key->release_ms < KEY_DEBOUNCE_MS) {
            key->release_ms++;
        }

        if (key->release_ms >= KEY_DEBOUNCE_MS) {
            key->armed = 1U;
            key->release_ms = 0U;
        }
    } else {
        key->release_ms = 0U;
    }
}


void key_init(void)
{
    key_reset();
    key_debounce_init();
    DL_GPIO_setLowerPinsInputFilter(KEY_PORT,
        DL_GPIO_PIN_14_INPUT_FILTER_8_CYCLES |
        DL_GPIO_PIN_15_INPUT_FILTER_8_CYCLES);
    DL_GPIO_setUpperPinsInputFilter(KEY_PORT,
        DL_GPIO_PIN_16_INPUT_FILTER_8_CYCLES);
    DL_GPIO_initDigitalInputFeatures(KEY_key1_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_DOWN,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(KEY_key2_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_DOWN,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(KEY_key3_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_DOWN,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_clearInterruptStatus(KEY_PORT, KEY_key1_PIN | KEY_key2_PIN | KEY_key3_PIN);
}

void key_reset(void)
{
    Key1 = 0;
    Key2 = 0;
    Key3 = 0;
}
void SysTick_Handler(void)
{
    uint32_t key_pins;

    system_ms++;
    key_pins = DL_GPIO_readPins(KEY_PORT,
        KEY_key1_PIN | KEY_key2_PIN | KEY_key3_PIN);

    key_release_update(&key1_debounce, key_pins, KEY_key1_PIN);
    key_release_update(&key2_debounce, key_pins, KEY_key2_PIN);
    key_release_update(&key3_debounce, key_pins, KEY_key3_PIN);
}   

void GROUP1_IRQHandler(void)
{
    switch (DL_GPIO_getPendingInterrupt(GPIOA)) {
    case KEY_key1_IIDX:
        if (key1_debounce.armed != 0U) {
            key1_debounce.armed = 0U;
            key1_debounce.release_ms = 0U;
            Key1 = 1;
        }
        break;

    case KEY_key2_IIDX:
        if (key2_debounce.armed != 0U) {
            key2_debounce.armed = 0U;
            key2_debounce.release_ms = 0U;
            Key2 = 1;
        }
        break;

    case KEY_key3_IIDX:
        if (key3_debounce.armed != 0U) {
            key3_debounce.armed = 0U;
            key3_debounce.release_ms = 0U;
            Key3 = 1;
        }
        break;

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

    switch (DL_GPIO_getPendingInterrupt(GPIOB)) {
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
}
