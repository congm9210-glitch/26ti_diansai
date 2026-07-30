#include "icm45686.h"
#include "delay.h"

#define ICM45686_REG_PWR_MGMT0          0x10U
#define ICM45686_REG_INT1_STATUS0       0x19U
#define ICM45686_REG_GYRO_CONFIG0       0x1CU
#define ICM45686_REG_INTF_CONFIG1_OVRD  0x2DU
#define ICM45686_REG_WHO_AM_I           0x72U
#define ICM45686_REG_MISC2              0x7FU
#define ICM45686_REG_GYRO_Z_H           0x0AU

#define ICM45686_WHO_AM_I_VALUE         0xE9U
#define ICM45686_SPI_READ               0x80U
#define ICM45686_SPI_TIMEOUT            100000U

/* 400 Hz ODR, +/-500 dps full scale. */
#define ICM45686_GYRO_CONFIG0_VALUE     0x37U
/* Gyroscope low-noise mode, accelerometer off. */
#define ICM45686_PWR_MGMT0_VALUE        0x0CU
#define ICM45686_GYRO_SCALE_DPS         (500.0f / 32768.0f)

#define ICM45686_CALIBRATION_SAMPLES    400U
#define ICM45686_YAW_RATE_DEADBAND_DPS  0.05f

volatile float icm45686_yaw_deg = 0.0f;
volatile float icm45686_yaw_rate_dps = 0.0f;
volatile uint8_t icm45686_ready = 0U;
volatile uint8_t icm45686_who_am_i = 0U;

static float icm45686_gyro_z_bias_raw = 0.0f;

static void icm45686_cs_high(void)
{
    DL_GPIO_setPins(GPIO_ICM_CS1_PORT, GPIO_ICM_CS1_PIN);
}

static void icm45686_cs_low(void)
{
    DL_GPIO_clearPins(GPIO_ICM_CS1_PORT, GPIO_ICM_CS1_PIN);
}

static void icm45686_flush_rx_fifo(void)
{
    while (DL_SPI_isRXFIFOEmpty(ICM_INST) == false) {
        (void) DL_SPI_receiveData8(ICM_INST);
    }
}

static uint8_t icm45686_spi_transfer(uint8_t tx_data, uint8_t *rx_data)
{
    uint32_t timeout = ICM45686_SPI_TIMEOUT;

    while (DL_SPI_isTXFIFOFull(ICM_INST)) {
        if (timeout-- == 0U) {
            return 0U;
        }
    }

    DL_SPI_transmitData8(ICM_INST, tx_data);

    timeout = ICM45686_SPI_TIMEOUT;
    while (DL_SPI_isRXFIFOEmpty(ICM_INST)) {
        if (timeout-- == 0U) {
            return 0U;
        }
    }

    *rx_data = DL_SPI_receiveData8(ICM_INST);
    return 1U;
}

static uint8_t icm45686_wait_spi_idle(void)
{
    uint32_t timeout = ICM45686_SPI_TIMEOUT;

    while (DL_SPI_isBusy(ICM_INST)) {
        if (timeout-- == 0U) {
            return 0U;
        }
    }

    return 1U;
}

static uint8_t icm45686_write_register(uint8_t reg, uint8_t value)
{
    uint8_t rx_data;
    uint8_t success;

    icm45686_flush_rx_fifo();
    icm45686_cs_low();

    success = icm45686_spi_transfer(reg & 0x7FU, &rx_data);
    if (success != 0U) {
        success = icm45686_spi_transfer(value, &rx_data);
    }
    if (success != 0U) {
        success = icm45686_wait_spi_idle();
    }

    icm45686_cs_high();
    return success;
}

static uint8_t icm45686_read_registers(
    uint8_t start_reg, uint8_t *data, uint8_t length)
{
    uint8_t rx_data;
    uint8_t i;
    uint8_t success;

    icm45686_flush_rx_fifo();
    icm45686_cs_low();

    success =
        icm45686_spi_transfer(start_reg | ICM45686_SPI_READ, &rx_data);

    for (i = 0U; (i < length) && (success != 0U); i++) {
        success = icm45686_spi_transfer(0x00U, &data[i]);
    }

    if (success != 0U) {
        success = icm45686_wait_spi_idle();
    }

    icm45686_cs_high();
    return success;
}

static uint8_t icm45686_read_register(uint8_t reg, uint8_t *value)
{
    return icm45686_read_registers(reg, value, 1U);
}

static uint8_t icm45686_read_gyro_z_raw(int16_t *gyro_z_raw)
{
    uint8_t data[2];

    if (icm45686_read_registers(
            ICM45686_REG_GYRO_Z_H, data, sizeof(data)) == 0U) {
        return 0U;
    }

    /*
     * Sensor data defaults to little endian after reset:
     * first register is the low byte, second register is the high byte.
     */
    *gyro_z_raw =
        (int16_t) ((uint16_t) data[0] | ((uint16_t) data[1] << 8U));
    return 1U;
}

static uint8_t icm45686_calibrate_gyro_z(void)
{
    uint16_t i;
    int16_t gyro_z_raw;
    float sum = 0.0f;

    for (i = 0U; i < ICM45686_CALIBRATION_SAMPLES; i++) {
        if (icm45686_read_gyro_z_raw(&gyro_z_raw) == 0U) {
            return 0U;
        }

        sum += (float) gyro_z_raw;
        delay_ms(3U);
    }

    icm45686_gyro_z_bias_raw =
        sum / (float) ICM45686_CALIBRATION_SAMPLES;
    return 1U;
}

uint8_t ICM45686_Init(void)
{
    uint8_t reset_status;
    uint8_t who_am_i;

    icm45686_ready = 0U;
    icm45686_yaw_deg = 0.0f;
    icm45686_yaw_rate_dps = 0.0f;

    /*
     * PB6 is generated as SPI CS1 by SysConfig. Change only this pin back
     * to GPIO so one CS-low interval can cover an entire register transfer.
     */
    DL_GPIO_initDigitalOutput(GPIO_ICM_IOMUX_CS1);
    icm45686_cs_high();
    DL_GPIO_enableOutput(GPIO_ICM_CS1_PORT, GPIO_ICM_CS1_PIN);

    delay_ms(5U);

    /* Force the AP interface to four-wire SPI. */
    if (icm45686_write_register(
            ICM45686_REG_INTF_CONFIG1_OVRD, 0x0CU) == 0U) {
        return 0U;
    }

    if (icm45686_read_register(
            ICM45686_REG_WHO_AM_I, &who_am_i) == 0U) {
        return 0U;
    }
    icm45686_who_am_i = who_am_i;
    if (icm45686_who_am_i != ICM45686_WHO_AM_I_VALUE) {
        return 0U;
    }

    /* Software reset. */
    if (icm45686_write_register(ICM45686_REG_MISC2, 0x02U) == 0U) {
        return 0U;
    }
    delay_ms(2U);

    if (icm45686_write_register(
            ICM45686_REG_INTF_CONFIG1_OVRD, 0x0CU) == 0U) {
        return 0U;
    }

    if (icm45686_read_register(
            ICM45686_REG_INT1_STATUS0, &reset_status) == 0U) {
        return 0U;
    }
    if ((reset_status & 0x80U) == 0U) {
        return 0U;
    }

    if (icm45686_write_register(
            ICM45686_REG_GYRO_CONFIG0,
            ICM45686_GYRO_CONFIG0_VALUE) == 0U) {
        return 0U;
    }
    if (icm45686_write_register(
            ICM45686_REG_PWR_MGMT0,
            ICM45686_PWR_MGMT0_VALUE) == 0U) {
        return 0U;
    }

    delay_ms(50U);

    if (icm45686_calibrate_gyro_z() == 0U) {
        return 0U;
    }

    icm45686_yaw_deg = 0.0f;
    icm45686_yaw_rate_dps = 0.0f;
    icm45686_ready = 1U;
    return 1U;
}

void ICM45686_UpdateYaw(float dt_s)
{
    int16_t gyro_z_raw;
    float yaw_rate;

    if ((icm45686_ready == 0U) || (dt_s <= 0.0f)) {
        return;
    }

    if (icm45686_read_gyro_z_raw(&gyro_z_raw) == 0U) {
        return;
    }

    yaw_rate =
        ((float) gyro_z_raw - icm45686_gyro_z_bias_raw) *
        ICM45686_GYRO_SCALE_DPS;

    if ((yaw_rate > -ICM45686_YAW_RATE_DEADBAND_DPS) &&
        (yaw_rate < ICM45686_YAW_RATE_DEADBAND_DPS)) {
        yaw_rate = 0.0f;
    }

    icm45686_yaw_rate_dps = yaw_rate;
    icm45686_yaw_deg += yaw_rate * dt_s;

    while (icm45686_yaw_deg >= 180.0f) {
        icm45686_yaw_deg -= 360.0f;
    }
    while (icm45686_yaw_deg < -180.0f) {
        icm45686_yaw_deg += 360.0f;
    }
}

void ICM45686_SetYawZero(void)
{
    icm45686_yaw_deg = 0.0f;
}
