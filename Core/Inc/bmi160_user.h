#ifndef BMI160_USER_H
#define BMI160_USER_H

#include <stdint.h>
#include "bmi160_defs.h"
#include "bmi160.h"
#include "main.h"   // for SPI_HandleTypeDef, GPIO pin definitions
#include "stm32h7xx.h"

/* Maximum SPI transfer length: 1‐byte register + up to N data bytes */
#define MAX_SPI_TRANSFER_LEN  32

extern struct bmi160_dev bmi;

/* --- Function prototypes for bmi160_user.c --- */

/**
 * @brief  SPI write via DMA (non‑blocking)
 */
int8_t user_spi_write(uint8_t dev_id,
                      uint8_t reg_addr,
                      uint8_t *data,
                      uint16_t len);

/**
 * @brief  SPI read via DMA (non‑blocking)
 */
int8_t user_spi_read(uint8_t dev_id,
                     uint8_t reg_addr,
                     uint8_t *data,
                     uint16_t len);

/**
 * @brief  Minimal millisecond delay (used only during init)
 */
void user_delay_ms(uint32_t period_ms);

/**
 * @brief  Initialize and configure BMI160 (800 Hz accel/gyro + INT1)
 */
void bmi160_init_and_configure(void);

/* --- Data struct exposed to the rest of your application --- */
typedef struct {
    struct bmi160_sensor_data accel;
    struct bmi160_sensor_data gyro;
} bmi160_data_t;

/**
 * @brief  Latest sensor sample, updated in the INT1 EXTI callback
 */
extern  bmi160_data_t bmi160_data;

#endif /* BMI160_USER_H */
