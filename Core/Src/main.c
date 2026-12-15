
#include "stm32f407xx.h"
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include "i2c.h"
#include "adxl345.h"

/* =========================================================
   ADXL345 CONFIGURATION
   ========================================================= */

#define ADXL_SCALE_G_PER_LSB    (1.0f / 128.0f)

#define ADXL_MIN_RAW             (-512)
#define ADXL_MAX_RAW             (511)

/* =========================================================
   TINYML MODEL PARAMETERS

   IMPORTANT:
   These are the previous model thresholds.
   They are provisional until the model is retrained
   using the same preprocessing as this firmware.
   ========================================================= */

#define WINDOW_SIZE              64U
#define WINDOW_STRIDE            32U

#define ALPHA                    0.939f

#define MAV_THRESHOLD            0.03902705f
#define P2P_THRESHOLD            0.82614258f

#define NORMAL                   0
#define ABNORMAL                 1
#define BUFFERING               -1

/* Print raw sensor data once every 10 samples */
#define RAW_PRINT_INTERVAL       10U

/* =========================================================
   GLOBAL VARIABLES
   ========================================================= */

static float vibration_buffer[WINDOW_SIZE];

static uint32_t buffer_index = 0U;
static uint32_t window_count = 0U;
static uint32_t sample_count = 0U;

/* High-pass filter state */

static float previous_raw_magnitude = 0.0f;
static float previous_filtered_vibration = 0.0f;

/* Latest calculated features */

static float last_rms = 0.0f;
static float last_std = 0.0f;
static float last_p2p = 0.0f;
static float last_mav = 0.0f;

/* =========================================================
   UART2 INITIALIZATION

   PA2 = USART2_TX
   Baud rate = 115200
   Assumes PCLK1 = 16 MHz
   ========================================================= */

static void UART2_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;

    /* PA2 alternate function mode */

    GPIOA->MODER &= ~(3U << 4U);
    GPIOA->MODER |=  (2U << 4U);

    /* AF7 for USART2 */

    GPIOA->AFR[0] &= ~(0xFU << 8U);
    GPIOA->AFR[0] |=  (7U << 8U);

    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;

    USART2->CR1 = 0U;
    USART2->CR2 = 0U;
    USART2->CR3 = 0U;

    USART2->BRR = 0x008BU;

    USART2->CR1 = USART_CR1_TE | USART_CR1_UE;
}

/* Redirect printf to USART2 */

int __io_putchar(int ch)
{
    while ((USART2->SR & USART_SR_TXE) == 0U)
    {
    }

    USART2->DR = (uint8_t)ch;

    return ch;
}

/* =========================================================
   LED INITIALIZATION

   STM32F407 Discovery Board

   PD12 = Green LED
   PD14 = Red LED
   ========================================================= */

static void LED_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    (void)RCC->AHB1ENR;

    GPIOD->MODER &= ~((3U << 24U) | (3U << 28U));

    GPIOD->MODER |=  ((1U << 24U) | (1U << 28U));

    /* Initially OFF */

    GPIOD->BSRR = (1U << (12U + 16U)) |
                  (1U << (14U + 16U));
}

/* =========================================================
   LED STATUS
   ========================================================= */

static void Update_LED(int classification)
{
    if (classification == NORMAL)
    {
        /* Green ON, Red OFF */

        GPIOD->BSRR = (1U << 12U) |
                      (1U << (14U + 16U));
    }
    else if (classification == ABNORMAL)
    {
        /* Red ON, Green OFF */

        GPIOD->BSRR = (1U << 14U) |
                      (1U << (12U + 16U));
    }
}

/* =========================================================
   ADXL345 REGISTER DIAGNOSTICS
   ========================================================= */

static void Print_ADXL345_Configuration(void)
{
    uint8_t value;

    if (adxl_read_register(0x2DU, &value) == 0)
    {
        printf("POWER_CTL   = 0x%02X\r\n", value);
    }

    if (adxl_read_register(0x2CU, &value) == 0)
    {
        printf("BW_RATE     = 0x%02X\r\n", value);
    }

    if (adxl_read_register(0x31U, &value) == 0)
    {
        printf("DATA_FORMAT = 0x%02X\r\n", value);
    }
}

/* =========================================================
   READ ACCELERATION DATA

   Read each data register separately using the existing
   single-byte register-read function.

   This temporarily avoids the six-byte burst-read path
   while debugging the I2C receive implementation.
   ========================================================= */
static int Read_ADXL345_XYZ(int16_t *x,
                            int16_t *y,
                            int16_t *z,
                            uint8_t raw_bytes[6])
{
    uint8_t i;

    if ((x == 0) || (y == 0) || (z == 0))
        return -1;

    if (raw_bytes == 0)
        return -1;

    /* Read six registers individually */

    for (i = 0U; i < 6U; i++)
    {
        if (adxl_read_register((uint8_t)(0x32U + i),
                               &raw_bytes[i]) != 0)
        {
            return -2;
        }
    }

    /* Combine low and high bytes */

    *x = (int16_t)((uint16_t)raw_bytes[0] |
                   ((uint16_t)raw_bytes[1] << 8U));

    *y = (int16_t)((uint16_t)raw_bytes[2] |
                   ((uint16_t)raw_bytes[3] << 8U));

    *z = (int16_t)((uint16_t)raw_bytes[4] |
                   ((uint16_t)raw_bytes[5] << 8U));

    return 0;
}


// Helper function
static void Recover_I2C(void)
{
    printf("Recovering I2C1...\r\n");

    I2C1_init();

    for (volatile uint32_t i = 0U;
         i < 100000U;
         i++)
    {
        __NOP();
    }

    printf("I2C1 reinitialized.\r\n");
}


/* =========================================================
   RAW SENSOR DATA VALIDATION
   ========================================================= */

static int Validate_ADXL345_Data(int16_t x,
                                 int16_t y,
                                 int16_t z)
{
    if ((x < ADXL_MIN_RAW) || (x > ADXL_MAX_RAW))
    {
        return 0;
    }

    if ((y < ADXL_MIN_RAW) || (y > ADXL_MAX_RAW))
    {
        return 0;
    }

    if ((z < ADXL_MIN_RAW) || (z > ADXL_MAX_RAW))
    {
        return 0;
    }

    return 1;
}

/* =========================================================
   HIGH-PASS IIR FILTER

   y[n] = alpha * (y[n-1] + x[n] - x[n-1])
   ========================================================= */

static float Apply_HPF(float raw_magnitude)
{
    float filtered;

    filtered = ALPHA *
               (previous_filtered_vibration +
                raw_magnitude -
                previous_raw_magnitude);

    previous_raw_magnitude = raw_magnitude;

    previous_filtered_vibration = filtered;

    return filtered;
}

/* =========================================================
   DECISION TREE CLASSIFIER

   Feature mapping:

   features[0] = RMS
   features[1] = STD
   features[2] = Peak-to-Peak
   features[3] = MAV

   0 = Normal
   1 = Abnormal
   ========================================================= */

static int Detect_Anomaly(float features[])
{
    float peak_to_peak;
    float mav;

    peak_to_peak = features[2];
    mav = features[3];

    if (mav <= MAV_THRESHOLD)
    {
        return ABNORMAL;
    }
    else if (peak_to_peak <= P2P_THRESHOLD)
    {
        return NORMAL;
    }
    else
    {
        return ABNORMAL;
    }
}

/* =========================================================
   FEATURE EXTRACTION AND CLASSIFICATION

   Window size  = 64 samples
   Window stride = 32 samples
   Overlap      = 50%
   ========================================================= */

static int Process_Vibration_Sample(float ax,
                                    float ay,
                                    float az)
{
    float raw_magnitude;
    float vibration_sample;

    float sum = 0.0f;
    float sum_sq = 0.0f;
    float sum_abs = 0.0f;

    float mean;
    float variance_sum = 0.0f;

    float max_val = -9999.0f;
    float min_val =  9999.0f;

    float features[4];

    uint32_t i;

    /* Calculate resultant acceleration magnitude */

    raw_magnitude = sqrtf(
        ax * ax +
        ay * ay +
        az * az
    );

    /* Remove gravity / slow-varying component */

    vibration_sample = Apply_HPF(raw_magnitude);

    /* Store filtered sample */

    vibration_buffer[buffer_index] = vibration_sample;

    buffer_index++;

    /* Wait for 64 samples */

    if (buffer_index < WINDOW_SIZE)
    {
        return BUFFERING;
    }

    /* =====================================================
       FEATURE EXTRACTION
       ===================================================== */

    for (i = 0U; i < WINDOW_SIZE; i++)
    {
        float value = vibration_buffer[i];

        sum += value;
        sum_sq += value * value;
        sum_abs += fabsf(value);

        if (value > max_val)
        {
            max_val = value;
        }

        if (value < min_val)
        {
            min_val = value;
        }
    }

    mean = sum / (float)WINDOW_SIZE;

    last_rms = sqrtf(sum_sq / (float)WINDOW_SIZE);

    last_mav = sum_abs / (float)WINDOW_SIZE;

    last_p2p = max_val - min_val;

    /* Standard deviation */

    for (i = 0U; i < WINDOW_SIZE; i++)
    {
        float difference = vibration_buffer[i] - mean;

        variance_sum += difference * difference;
    }

    last_std = sqrtf(variance_sum / (float)WINDOW_SIZE);

    /* Map features in the same order as Python */

    features[0] = last_rms;
    features[1] = last_std;
    features[2] = last_p2p;
    features[3] = last_mav;

    /* Run Decision Tree */

    {
        int classification = Detect_Anomaly(features);

        /*
           Shift the most recent 32 samples to the beginning.
           This implements 50% overlapping windows.
        */

        for (i = 0U; i < WINDOW_STRIDE; i++)
        {
            vibration_buffer[i] =
                vibration_buffer[i + WINDOW_STRIDE];
        }

        buffer_index = WINDOW_STRIDE;

        return classification;
    }
}

/* =========================================================
   UART STATUS REPORT
   ========================================================= */

static void Send_Status_UART(int classification)
{
    uint32_t mav_mg;
    uint32_t p2p_mg;

    window_count++;

    mav_mg = (uint32_t)(last_mav * 1000.0f + 0.5f);

    p2p_mg = (uint32_t)(last_p2p * 1000.0f + 0.5f);

    if (classification == ABNORMAL)
    {
        printf("WARNING: ABNORMAL VIBRATION DETECTED!");
    }
    else
    {
        printf("STATUS: NORMAL");
    }

    printf(",WINDOW=%lu,SAMPLES=%lu,"
           "RMS_mg=%lu,STD_mg=%lu,"
           "MAV_mg=%lu,P2P_mg=%lu\r\n",

           (unsigned long)window_count,
           (unsigned long)sample_count,
           (unsigned long)(last_rms * 1000.0f + 0.5f),
           (unsigned long)(last_std * 1000.0f + 0.5f),
           (unsigned long)mav_mg,
           (unsigned long)p2p_mg);
}

/* =========================================================
   MAIN FUNCTION
   ========================================================= */

int main(void)
{
    int16_t x_raw;
    int16_t y_raw;
    int16_t z_raw;

    float x_g;
    float y_g;
    float z_g;

    uint8_t raw_bytes[6];

    int status;
    int classification;

    /* Enable Cortex-M4 Floating Point Unit */

    SCB->CPACR |= ((3UL << 20U) | (3UL << 22U));

    __DSB();
    __ISB();

    /* Initialize peripherals */

    UART2_Init();

    LED_Init();

    printf("\r\n");
    printf("========================================\r\n");
    printf(" TINYML MOTOR VIBRATION DETECTION\r\n");
    printf(" STM32F407 + ADXL345\r\n");
    printf("========================================\r\n");

    printf("Sensor range: +/-4g\r\n");
    printf("Sensor resolution: 10-bit\r\n");
    printf("Sensor data rate: 100 Hz\r\n");

    printf("Window size: %u samples\r\n",
           (unsigned int)WINDOW_SIZE);

    printf("Window stride: %u samples\r\n",
           (unsigned int)WINDOW_STRIDE);

    printf("Window overlap: 50 percent\r\n");

    printf("MAV threshold: 0.03902705 g\r\n");
    printf("P2P threshold: 0.82614258 g\r\n");

    printf("\r\nInitializing ADXL345...\r\n");

    status = adxl_init();

    if (status != 0)
    {
        printf("ERROR: ADXL345 initialization failed: %d\r\n",
               status);

        Update_LED(ABNORMAL);

        while (1)
        {
        }
    }

    printf("ADXL345 detected and initialized.\r\n");

    /* Verify configuration register values */

    Print_ADXL345_Configuration();

    printf("\r\nWaiting for vibration samples...\r\n");

    /* =====================================================
       CONTINUOUS MONITORING LOOP
       ===================================================== */

    while (1)
    {
        /* 1. Check DATA_READY */

        status = adxl_data_ready();

        if (status < 0)
        {
            printf("ERROR: DATA_READY register read failed\r\n");

            Recover_I2C();

            continue;
        }

        if (status == 0)
        {
            continue;
        }

        /* 2. Read six acceleration bytes individually */

        status = Read_ADXL345_XYZ(
            &x_raw,
            &y_raw,
            &z_raw,
            raw_bytes
        );

        if (status != 0)
        {
            printf("ERROR: Acceleration register read failed: %d\r\n",
                   status);

            Recover_I2C();

            continue;
        }

        sample_count++;

        /* 3. Print raw data periodically */

        if ((sample_count % RAW_PRINT_INTERVAL) == 0U)
        {
            printf("RAW_BYTES=%02X %02X %02X %02X %02X %02X\r\n",
                   raw_bytes[0],
                   raw_bytes[1],
                   raw_bytes[2],
                   raw_bytes[3],
                   raw_bytes[4],
                   raw_bytes[5]);

            printf("RAW_XYZ=%d,%d,%d\r\n",
                   x_raw,
                   y_raw,
                   z_raw);
        }

        /* 4. Validate raw sensor readings */

        if (!Validate_ADXL345_Data(x_raw, y_raw, z_raw))
        {
            printf("WARNING: Raw data outside +/-4g 10-bit range.\r\n");
            printf("Check ADXL345 register data and I2C communication.\r\n");

            continue;
        }

        /* 5. Convert raw values into g */

        x_g = (float)x_raw * ADXL_SCALE_G_PER_LSB;

        y_g = (float)y_raw * ADXL_SCALE_G_PER_LSB;

        z_g = (float)z_raw * ADXL_SCALE_G_PER_LSB;

        /* 6. Process sample through TinyML pipeline */

        classification = Process_Vibration_Sample(
            x_g,
            y_g,
            z_g
        );

        /* 7. Wait until complete window is available */

        if (classification == BUFFERING)
        {
            continue;
        }

        /* 8. Update LED */

        Update_LED(classification);

        /* 9. Send classification and features through UART */

        Send_Status_UART(classification);
    }
}
