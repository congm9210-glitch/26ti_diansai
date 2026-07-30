#ifndef ICM45686_H
#define ICM45686_H

#include "ti_msp_dl_config.h"
#include <stdint.h>

/*
 * Relative yaw calculated by integrating the Z-axis gyroscope.
 * Range: [-180, 180) degrees. The power-on direction is 0 degree.
 */
extern volatile float icm45686_yaw_deg;
extern volatile float icm45686_yaw_rate_dps;
extern volatile uint8_t icm45686_ready;
extern volatile uint8_t icm45686_who_am_i;

/*
 * Initialize SPI communication, check WHO_AM_I and calibrate gyro zero bias.
 * The car must remain still for about 1.2 seconds during this function.
 * Return 1 on success, 0 on failure.
 */
uint8_t ICM45686_Init(void);

/* Call at a fixed period. For the current 20 ms PID timer, pass 0.02f. */
void ICM45686_UpdateYaw(float dt_s);

/* Set the current direction as yaw = 0 degree. */
void ICM45686_SetYawZero(void);

#endif
