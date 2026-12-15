#ifndef ADXL345_H
#define ADXL345_H

#include <stdint.h>

#define DEVICE_ADDR       0x53U  /* SDO tied to GND */
#define DEVID_R           0x00U
#define BW_RATE_R         0x2CU
#define POWER_CTL_R       0x2DU
#define DATA_FORMAT_R     0x31U
#define DATA_START_ADDR   0x32U
#define DATA_READY_R     0x30U

#define RATE_100_HZ       0x0AU
#define FOUR_G_10BIT      0x01U
#define MEASURE_MODE      0x08U

int adxl_init(void);
int adxl_read_register(uint8_t reg, uint8_t *value);
int adxl_read_xyz(int16_t *x, int16_t *y, int16_t *z);
int adxl_data_ready(void);

#endif
