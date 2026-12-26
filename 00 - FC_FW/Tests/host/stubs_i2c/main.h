/* Host stand-in for the CubeMX main.h: only what bsp/imu_i2c.c uses of the HAL, given a behaviour by test_i2c.c. */
#ifndef I2C_STUB_MAIN_H
#define I2C_STUB_MAIN_H

#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { int busy; } I2C_HandleTypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
#define GPIOB                    2
#define GPIO_PIN_8               0x100u
#define GPIO_PIN_9               0x200u
#define GPIO_MODE_OUTPUT_OD      0x11u
#define GPIO_NOPULL              0u
#define GPIO_SPEED_FREQ_LOW      0u
#define I2C_MEMADD_SIZE_8BIT     1u
#define I2C_ANALOGFILTER_ENABLE  0u
#define __NOP()                  do { } while (0)

extern uint32_t SystemCoreClock;
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h, uint16_t a, uint16_t r, uint16_t s, uint8_t *d, uint16_t n, uint32_t ms);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h, uint16_t a, uint16_t r, uint16_t s, uint8_t *d, uint16_t n, uint32_t ms);
HAL_StatusTypeDef HAL_I2C_Mem_Read_DMA(I2C_HandleTypeDef *h, uint16_t a, uint16_t r, uint16_t s, uint8_t *d, uint16_t n);
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *h);
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *h);
HAL_StatusTypeDef HAL_I2CEx_ConfigAnalogFilter(I2C_HandleTypeDef *h, uint32_t f);
HAL_StatusTypeDef HAL_I2CEx_ConfigDigitalFilter(I2C_HandleTypeDef *h, uint32_t f);
void HAL_GPIO_Init(int port, GPIO_InitTypeDef *g);
void HAL_GPIO_WritePin(int port, uint16_t pin, GPIO_PinState v);
void HAL_Delay(uint32_t ms);

#endif /* I2C_STUB_MAIN_H */
