// bmi160_user.c
#include "main.h"           // For SPI handle & GPIO definitions
#include "bmi160_defs.h"
#include "bmi160.h"
#include <string.h>         // For memcpy(), memset()
#include "bmi160_user.h"
/* SPI handle from CubeMX */
extern SPI_HandleTypeDef hspi1;

/* BMI160 chip‐select pin */
#define BMI160_CS_GPIO_Port   GPIOA
#define BMI160_CS_Pin         GPIO_PIN_4

/* Maximum bytes per SPI transaction (1 addr + N data) */
#define MAX_SPI_TRANSFER_LEN  32

/* DMA transfer buffers */
static uint8_t spi_tx_buf[MAX_SPI_TRANSFER_LEN];
static uint8_t spi_rx_buf[MAX_SPI_TRANSFER_LEN];

/* Flag set in SPI DMA complete callback */
volatile uint8_t spi_transfer_complete = 0;

/* BMI160 device instance */
struct bmi160_dev bmi;


/**
 * @brief  SPI DMA complete callback (get placed in stm32h7xx_it.c or callbacks.c)
 */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &hspi1) {
        spi_transfer_complete = 1;
    }
}

/**
 * @brief  User SPI write (non-blocking via DMA)
 */
int8_t user_spi_write(uint8_t dev_id, uint8_t reg_addr, uint8_t *data, uint16_t len)
{
    spi_transfer_complete = 0;

    /* Build transmit buffer: [reg_addr | write_mask][payload...] */
    spi_tx_buf[0] = reg_addr & 0x7F;
    memcpy(&spi_tx_buf[1], data, len);

    /* Assert CS, launch DMA, wait for completion, release CS */
    HAL_GPIO_WritePin(BMI160_CS_GPIO_Port, BMI160_CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit_DMA(&hspi1, spi_tx_buf, len + 1);
    while (!spi_transfer_complete) { __NOP(); }
    HAL_GPIO_WritePin(BMI160_CS_GPIO_Port, BMI160_CS_Pin, GPIO_PIN_SET);

    return 0;
}

/**
 * @brief  User SPI read (non-blocking via DMA)
 */
int8_t user_spi_read(uint8_t dev_id, uint8_t reg_addr, uint8_t *data, uint16_t len)
{
    spi_transfer_complete = 0;

    /* Build transmit buffer: [reg_addr|0x80][0xFF x len] */
    spi_tx_buf[0] = reg_addr | 0x80;
    memset(&spi_tx_buf[1], 0xFF, len);

    HAL_GPIO_WritePin(BMI160_CS_GPIO_Port, BMI160_CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive_DMA(&hspi1, spi_tx_buf, spi_rx_buf, len + 1);
    while (!spi_transfer_complete) { __NOP(); }
    HAL_GPIO_WritePin(BMI160_CS_GPIO_Port, BMI160_CS_Pin, GPIO_PIN_SET);

    /* Copy out the payload (skip the first returned byte) */
    memcpy(data, &spi_rx_buf[1], len);
    return 0;
}

/**
 * @brief  Minimal delay (used only during init)
 */
void user_delay_ms(uint32_t period)
{
    uint32_t start = HAL_GetTick();
    while ((HAL_GetTick() - start) < period) {
        __NOP();
    }
}

/**
 * @brief  Initialize BMI160 and configure 800 Hz accel/gyro + INT1
 */
void bmi160_init_and_configure(void)
{
    struct bmi160_int_settg int_config;

    /* Populate device structure */
    bmi.id        = 0;                   // not used for SPI
    bmi.intf = BMI160_SPI_INTF;
    bmi.read      = user_spi_read;
    bmi.write     = user_spi_write;
    bmi.delay_ms  = user_delay_ms;

    /* Initialize sensor */
    bmi160_init(&bmi);

    /* Configure accel @ 800 Hz, 2 g, normal averaging */
    bmi.accel_cfg.odr   = BMI160_ACCEL_ODR_800HZ;
    bmi.accel_cfg.range = BMI160_ACCEL_RANGE_2G;
    bmi.accel_cfg.bw    = BMI160_ACCEL_BW_NORMAL_AVG4;
    bmi.accel_cfg.power= BMI160_ACCEL_NORMAL_MODE;

    /* Configure gyro @ 800 Hz, 2000 dps */
    bmi.gyro_cfg.odr   = BMI160_GYRO_ODR_800HZ;
    bmi.gyro_cfg.range = BMI160_GYRO_RANGE_2000_DPS;
    bmi.gyro_cfg.bw    = BMI160_GYRO_BW_NORMAL_MODE;
    bmi.gyro_cfg.power = BMI160_GYRO_NORMAL_MODE;

    /* Apply configuration */
    bmi160_set_sens_conf(&bmi);

    /* Set up INT1 for data-ready interrupts */
    int_config.int_channel = BMI160_INT_CHANNEL_1;
    int_config.int_type    = BMI160_ACC_GYRO_DATA_RDY_INT;
    int_config.int_pin_settg.output_en   = BMI160_ENABLE;
    int_config.int_pin_settg.output_mode = BMI160_PUSH_PULL;
    int_config.int_pin_settg.output_type = BMI160_ACTIVE_HIGH;
    int_config.int_pin_settg.edge_ctrl   = BMI160_EDGE_TRIGGER;
    int_config.int_pin_settg.input_en    = BMI160_DISABLE;
    int_config.int_pin_settg.latch_dur   = BMI160_LATCH_DUR_NONE;

    /* Write INT config to sensor */
    bmi160_set_int_config(&int_config, &bmi);
}
