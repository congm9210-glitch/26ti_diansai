#include "buzzer.h"
#include "delay.h"

void buzzer_one_times(void)
{
    /* Active low: drive low to sound, then return high to stop. */
    DL_GPIO_clearPins(BUZ_PORT, BUZ_buzzer_PIN);
    delay_ms(500);
    DL_GPIO_setPins(BUZ_PORT, BUZ_buzzer_PIN);
}
