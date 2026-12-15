#ifndef I2C_H
#define I2C_H

#include <stdint.h>

void I2C1_init(void);
int I2C1_burstRead(uint8_t saddr, uint8_t maddr, uint8_t n, uint8_t *data);
int I2C1_burstWrite(uint8_t saddr, uint8_t maddr, uint8_t n, const uint8_t *data);
int I2C1_byteRead(uint8_t saddr, uint8_t maddr, uint8_t *data);

#endif
