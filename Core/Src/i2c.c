#include "stm32f407xx.h"
#include "i2c.h"

#define I2C_TIMEOUT 1000000U

static int wait_flag(uint32_t flag)
{
    uint32_t timeout = I2C_TIMEOUT;
    while ((I2C1->SR1 & flag) == 0U)
    {
        if ((I2C1->SR1 & (I2C_SR1_AF | I2C_SR1_BERR |
                          I2C_SR1_ARLO | I2C_SR1_OVR)) != 0U) return -1;
        if (--timeout == 0U) return -1;
    }
    return 0;
}

static int wait_bus_free(void)
{
    uint32_t timeout = I2C_TIMEOUT;
    while ((I2C1->SR2 & I2C_SR2_BUSY) != 0U)
        if (--timeout == 0U) return -1;
    return 0;
}

static void clear_errors(void)
{
    I2C1->SR1 &= ~(I2C_SR1_AF | I2C_SR1_BERR |
                   I2C_SR1_ARLO | I2C_SR1_OVR);
}

void I2C1_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB1ENR;

    /* PB8/PB9 alternate function, open-drain, AF4. */
    GPIOB->MODER &= ~((3U << 16U) | (3U << 18U));
    GPIOB->MODER |=  ((2U << 16U) | (2U << 18U));
    GPIOB->OTYPER |= (1U << 8U) | (1U << 9U);
    GPIOB->PUPDR &= ~((3U << 16U) | (3U << 18U));
    GPIOB->PUPDR |=  ((1U << 16U) | (1U << 18U));
    GPIOB->AFR[1] &= ~((0xFU << 0U) | (0xFU << 4U));
    GPIOB->AFR[1] |=  ((4U << 0U) | (4U << 4U));

    /* These timing values assume PCLK1 = 16 MHz. */
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0U;
    I2C1->CR2 = 16U;
    I2C1->CCR = 80U;  /* 16 MHz / (2 * 80) = 100 kHz */
    I2C1->TRISE = 17U;
    I2C1->CR1 = I2C_CR1_PE;
}
//
//int I2C1_burstRead(uint8_t saddr, uint8_t maddr, uint8_t n, uint8_t *data)
//{
//    volatile uint32_t dummy;
//    uint8_t i = 0U;
//
//    if ((n == 0U) || (data == 0) || (wait_bus_free() != 0)) return -1;
//
//    I2C1->CR1 |= I2C_CR1_START;
//    if (wait_flag(I2C_SR1_SB) != 0) goto error;
//    I2C1->DR = (uint8_t)(saddr << 1U);
//    if (wait_flag(I2C_SR1_ADDR) != 0) goto error;
//    dummy = I2C1->SR1; dummy = I2C1->SR2; (void)dummy;
//
//    if (wait_flag(I2C_SR1_TXE) != 0) goto error;
//    I2C1->DR = maddr;
//    if (wait_flag(I2C_SR1_BTF) != 0) goto error;
//
//    I2C1->CR1 |= I2C_CR1_START;
//    if (wait_flag(I2C_SR1_SB) != 0) goto error;
//    I2C1->CR1 |= I2C_CR1_ACK;
//    I2C1->CR1 &= ~I2C_CR1_POS;
//    I2C1->DR = (uint8_t)((saddr << 1U) | 1U);
//    if (wait_flag(I2C_SR1_ADDR) != 0) goto error;
//
//    if (n == 1U)
//    {
//        I2C1->CR1 &= ~I2C_CR1_ACK;
//        dummy = I2C1->SR1; dummy = I2C1->SR2; (void)dummy;
//        I2C1->CR1 |= I2C_CR1_STOP;
//        if (wait_flag(I2C_SR1_RXNE) != 0) goto error;
//        data[0] = (uint8_t)I2C1->DR;
//    }
//    else if (n == 2U)
//    {
//        I2C1->CR1 |= I2C_CR1_POS;
//        I2C1->CR1 &= ~I2C_CR1_ACK;
//        dummy = I2C1->SR1; dummy = I2C1->SR2; (void)dummy;
//        if (wait_flag(I2C_SR1_BTF) != 0) goto error;
//        I2C1->CR1 |= I2C_CR1_STOP;
//        data[0] = (uint8_t)I2C1->DR;
//        data[1] = (uint8_t)I2C1->DR;
//        I2C1->CR1 &= ~I2C_CR1_POS;
//    }
//    else
//    {
//        I2C1->CR1 &= ~I2C_CR1_POS;
//        dummy = I2C1->SR1; dummy = I2C1->SR2; (void)dummy;
//
//        while (n > 3U)
//        {
//            if (wait_flag(I2C_SR1_RXNE) != 0) goto error;
//            data[i++] = (uint8_t)I2C1->DR;
//            n--;
//        }
//
//        /* Correct STM32F4 I2C receive sequence for the final three bytes. */
//        if (wait_flag(I2C_SR1_BTF) != 0) goto error;
//        I2C1->CR1 &= ~I2C_CR1_ACK;
//        data[i++] = (uint8_t)I2C1->DR;
//        I2C1->CR1 |= I2C_CR1_STOP;
//        data[i++] = (uint8_t)I2C1->DR;
//        if (wait_flag(I2C_SR1_RXNE) != 0) goto error;
//        data[i] = (uint8_t)I2C1->DR;
//    }
//    return 0;
//
//error:
//    I2C1->CR1 |= I2C_CR1_STOP;
//    clear_errors();
//    return -1;
//}


int I2C1_burstRead(uint8_t saddr, uint8_t maddr,
                   uint8_t n, uint8_t *data)
{
    volatile uint32_t dummy;
    uint8_t i = 0U;
    int stage = 0;

    if ((n == 0U) || (data == 0))
        return -10;

    if (wait_bus_free() != 0)
        return -11;

    /* Generate START condition */
    stage = 1;
    I2C1->CR1 |= I2C_CR1_START;
    if (wait_flag(I2C_SR1_SB) != 0) goto error;

    /* Send slave address + Write */
    stage = 2;
    I2C1->DR = (uint8_t)(saddr << 1U);
    if (wait_flag(I2C_SR1_ADDR) != 0) goto error;

    dummy = I2C1->SR1;
    dummy = I2C1->SR2;
    (void)dummy;

    /* Send register address */
    stage = 3;
    if (wait_flag(I2C_SR1_TXE) != 0) goto error;

    I2C1->DR = maddr;

    stage = 4;
    if (wait_flag(I2C_SR1_BTF) != 0) goto error;

    /* Generate repeated START */
    stage = 5;
    I2C1->CR1 |= I2C_CR1_START;
    if (wait_flag(I2C_SR1_SB) != 0) goto error;

    /* Send slave address + Read */
    stage = 6;
    I2C1->CR1 |= I2C_CR1_ACK;
    I2C1->CR1 &= ~I2C_CR1_POS;

    I2C1->DR = (uint8_t)((saddr << 1U) | 1U);

    stage = 7;
    if (wait_flag(I2C_SR1_ADDR) != 0) goto error;

    if (n == 1U)
    {
        I2C1->CR1 &= ~I2C_CR1_ACK;

        dummy = I2C1->SR1;
        dummy = I2C1->SR2;
        (void)dummy;

        I2C1->CR1 |= I2C_CR1_STOP;

        stage = 8;
        if (wait_flag(I2C_SR1_RXNE) != 0) goto error;

        data[0] = (uint8_t)I2C1->DR;
    }
    else
    {
        /* Keep your original multi-byte receive
           implementation for later testing. */
        stage = 9;
        goto error;
    }

    return 0;

error:
    I2C1->CR1 |= I2C_CR1_STOP;
    clear_errors();

    return -(100 + stage);
}



int I2C1_burstWrite(uint8_t saddr, uint8_t maddr, uint8_t n, const uint8_t *data)
{
    volatile uint32_t dummy;
    uint8_t i;

    if ((n == 0U) || (data == 0) || (wait_bus_free() != 0)) return -1;

    I2C1->CR1 |= I2C_CR1_START;
    if (wait_flag(I2C_SR1_SB) != 0) goto error;
    I2C1->DR = (uint8_t)(saddr << 1U);
    if (wait_flag(I2C_SR1_ADDR) != 0) goto error;
    dummy = I2C1->SR1; dummy = I2C1->SR2; (void)dummy;

    if (wait_flag(I2C_SR1_TXE) != 0) goto error;
    I2C1->DR = maddr;

    for (i = 0U; i < n; i++)
    {
        if (wait_flag(I2C_SR1_TXE) != 0) goto error;
        I2C1->DR = data[i];
    }

    if (wait_flag(I2C_SR1_BTF) != 0) goto error;
    I2C1->CR1 |= I2C_CR1_STOP;
    return 0;

error:
    I2C1->CR1 |= I2C_CR1_STOP;
    clear_errors();
    return -1;
}

int I2C1_byteRead(uint8_t saddr, uint8_t maddr, uint8_t *data)
{
    return I2C1_burstRead(saddr, maddr, 1U, data);
}
