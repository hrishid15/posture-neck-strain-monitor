// stand-in for the real main.h so app.c can be compiled and run on a laptop.
// only used by test/sim_posture.c
#ifndef MAIN_H
#define MAIN_H

#include <stdint.h>
#include <stddef.h>

typedef struct { int unused; } GPIO_TypeDef;
typedef struct { int unused; } ADC_HandleTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t TypeErase, Banks, Page, NbPages; } FLASH_EraseInitTypeDef;

extern GPIO_TypeDef fake_gpioa, fake_gpioc;
extern uint8_t fake_flash[4096];
extern uint16_t fake_flash_kb;

#define GPIOA (&fake_gpioa)
#define GPIOC (&fake_gpioc)
#define GPIO_PIN_4  0x0010
#define GPIO_PIN_5  0x0020
#define GPIO_PIN_6  0x0040
#define GPIO_PIN_13 0x2000

#define ADC_SINGLE_ENDED 0
#define FLASH_FLAG_ALL_ERRORS 0
#define FLASH_TYPEERASE_PAGES 0
#define FLASH_TYPEPROGRAM_DOUBLEWORD 0
#define FLASH_BANK_1 1
#define FLASH_PAGE_SIZE 0x800U
#define FLASH_BASE ((uintptr_t)fake_flash)
#define FLASHSIZE_BASE (&fake_flash_kb)
#define __HAL_FLASH_CLEAR_FLAG(x) ((void)0)
#define __WFI() fake_wfi()

void fake_wfi(void);
void work_begin(void);
uint32_t work_end(void);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState level);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
int HAL_ADC_Start(ADC_HandleTypeDef *h);
int HAL_ADC_PollForConversion(ADC_HandleTypeDef *h, uint32_t timeout);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h);
int HAL_ADC_Stop(ADC_HandleTypeDef *h);
int HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h, uint32_t mode);
int HAL_FLASH_Unlock(void);
int HAL_FLASH_Lock(void);
int HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *page_error);
int HAL_FLASH_Program(uint32_t type, uintptr_t addr, uint64_t data);

#endif
