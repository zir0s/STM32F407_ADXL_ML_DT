#include "stm32f407xx.h"
#include "adxl345.h"
#include "i2c.h"

#define ADXL345_EXPECTED_ID 0xE5U

int adxl_read_register(uint8_t reg, uint8_t *value)
{
    return I2C1_byteRead(DEVICE_ADDR, reg, value);
}
//
//int adxl_init(void)
//{
//    uint8_t device_id;
//    uint8_t value;
//
//    I2C1_init();
//
//    if (adxl_read_register(DEVID_R, &device_id) != 0) return -1;
//    if (device_id != ADXL345_EXPECTED_ID) return -2;
//
//    /* Standby while configuring registers. */
//    value = 0x00U;
//    if (I2C1_burstWrite(DEVICE_ADDR, POWER_CTL_R, 1U, &value) != 0) return -3;
//
//    /* +/-4g, fixed 10-bit resolution. */
//    value = FOUR_G_10BIT;
//    if (I2C1_burstWrite(DEVICE_ADDR, DATA_FORMAT_R, 1U, &value) != 0) return -4;
//
//    /* ADXL345 output data rate = 100 Hz. */
//    value = RATE_100_HZ;
//    if (I2C1_burstWrite(DEVICE_ADDR, BW_RATE_R, 1U, &value) != 0) return -5;
//
//    /* Measurement mode. */
//    value = MEASURE_MODE;
//    if (I2C1_burstWrite(DEVICE_ADDR, POWER_CTL_R, 1U, &value) != 0) return -6;
//
//    return 0;
//}




int adxl_init(void)
{
    uint8_t device_id;
    uint8_t value;

    I2C1_init();

    printf("Checking ADXL345 Device ID...\r\n");

    if (adxl_read_register(DEVID_R, &device_id) != 0)
    {
        printf("I2C READ FAILED!\r\n");
        return -1;
    }

    printf("Device ID = 0x%02X\r\n", device_id);

    if (device_id != 0xE5U)
    {
        printf("INVALID DEVICE ID!\r\n");
        return -2;
    }

    printf("ADXL345 detected!\r\n");

    value = 0x00U;
    if (I2C1_burstWrite(DEVICE_ADDR, POWER_CTL_R, 1U, &value) != 0)
        return -3;

    value = FOUR_G_10BIT;
    if (I2C1_burstWrite(DEVICE_ADDR, DATA_FORMAT_R, 1U, &value) != 0)
        return -4;

    value = RATE_100_HZ;
    if (I2C1_burstWrite(DEVICE_ADDR, BW_RATE_R, 1U, &value) != 0)
        return -5;

    value = MEASURE_MODE;
    if (I2C1_burstWrite(DEVICE_ADDR, POWER_CTL_R, 1U, &value) != 0)
        return -6;

    return 0;
}

int adxl_data_ready(void)
{
    uint8_t status;

    if (adxl_read_register(DATA_READY_R, &status) != 0)
    {
        return -1;
    }

    /* INT_SOURCE bit 7 = DATA_READY */

    return ((status & 0x80U) != 0U) ? 1 : 0;
}
int adxl_read_xyz(int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t raw[6];
    uint16_t ux, uy, uz;

    if ((x == 0) || (y == 0) || (z == 0)) return -1;
    if (I2C1_burstRead(DEVICE_ADDR, DATA_START_ADDR, 6U, raw) != 0) return -2;

    ux = (uint16_t)(((uint16_t)raw[1] << 8U) | raw[0]);
    uy = (uint16_t)(((uint16_t)raw[3] << 8U) | raw[2]);
    uz = (uint16_t)(((uint16_t)raw[5] << 8U) | raw[4]);

    *x = (int16_t)ux;
    *y = (int16_t)uy;
    *z = (int16_t)uz;
    return 0;
}
