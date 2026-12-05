// PeraBots SIL: the subset of the STM32H7 HAL the app uses, implemented in stm32_core.cpp
#pragma once
#include "stm32h7xx.h"

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;

#define GPIO_PIN_0  ((uint16_t)0x0001)
#define GPIO_PIN_1  ((uint16_t)0x0002)
#define GPIO_PIN_2  ((uint16_t)0x0004)
#define GPIO_PIN_3  ((uint16_t)0x0008)
#define GPIO_PIN_8  ((uint16_t)0x0100)
#define GPIO_PIN_9  ((uint16_t)0x0200)
#define GPIO_PIN_10 ((uint16_t)0x0400)
#define GPIO_PIN_11 ((uint16_t)0x0800)
#define GPIO_PIN_12 ((uint16_t)0x1000)
#define GPIO_MODE_INPUT      0x0U
#define GPIO_MODE_OUTPUT_PP  0x1U
#define GPIO_MODE_OUTPUT_OD  0x11U
#define GPIO_MODE_AF_PP      0x2U
#define GPIO_NOPULL   0x0U
#define GPIO_PULLUP   0x1U
#define GPIO_PULLDOWN 0x2U
#define GPIO_SPEED_FREQ_LOW 0x0U
#define GPIO_SPEED_FREQ_VERY_HIGH 0x3U

typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
typedef struct {
    uint32_t Timing, OwnAddress1, AddressingMode, DualAddressMode, OwnAddress2, OwnAddress2Masks,
             GeneralCallMode, NoStretchMode;
} I2C_InitTypeDef;
typedef struct { I2C_TypeDef *Instance; I2C_InitTypeDef Init; uint32_t ErrorCode; } I2C_HandleTypeDef;
#define I2C_ADDRESSINGMODE_7BIT  1U
#define I2C_DUALADDRESS_DISABLE  0U
#define I2C_OA2_NOMASK           0U
#define I2C_GENERALCALL_DISABLE  0U
#define I2C_NOSTRETCH_DISABLE    0U

#define I2C_MEMADD_SIZE_8BIT 1U

typedef struct { uint32_t TypeErase, Banks, Sector, NbSectors, VoltageRange; } FLASH_EraseInitTypeDef;
#define FLASH_TYPEERASE_SECTORS     0U
#define FLASH_BANK_1                1U
#define FLASH_BANK_2                2U
#define FLASH_SECTOR_0              0U
#define FLASH_VOLTAGE_RANGE_3       3U
#define FLASH_TYPEPROGRAM_FLASHWORD 1U
#define FLASH_FLAG_ALL_ERRORS_BANK2 0U
#define __HAL_FLASH_CLEAR_FLAG_BANK2(x) ((void)(x))

#ifdef __cplusplus
extern "C" {
#endif
uint32_t HAL_GetTick(void);
void     HAL_IncTick(void);
void     HAL_Delay(uint32_t ms);
void     HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
void     HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
void     HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h, uint16_t dev, uint16_t reg, uint16_t regsz,
                                    uint8_t *data, uint16_t n, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h, uint16_t dev, uint16_t reg, uint16_t regsz,
                                   uint8_t *data, uint16_t n, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *h);
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASH_Lock(void);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t addr, uintptr_t data);
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *sector_error);
#ifdef __cplusplus
}
#endif
