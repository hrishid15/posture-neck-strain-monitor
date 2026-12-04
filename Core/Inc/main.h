#ifndef MAIN_H
#define MAIN_H

#include "stm32l4xx_hal.h"

// collar board pins (see Posture_Collar schematic)
// motor and leds sit behind p-mosfets with gate pull-ups, so LOW = on
#define MOTOR_GPIO_PORT   GPIOA
#define MOTOR_GPIO_PIN    GPIO_PIN_6
#define GREEN_GPIO_PORT   GPIOA
#define GREEN_GPIO_PIN    GPIO_PIN_5
#define RED_GPIO_PORT     GPIOA
#define RED_GPIO_PIN      GPIO_PIN_4
#define BUTTON_GPIO_PORT  GPIOC
#define BUTTON_GPIO_PIN   GPIO_PIN_13

// loop timing test point: PB3, which comes out on pad 6 of the SWD header J3
// (middle pad of the row nearest the top edge). high while a 10 ms cycle's work runs
#define SCOPE_GPIO_PORT   GPIOB
#define SCOPE_GPIO_PIN    GPIO_PIN_3

extern I2C_HandleTypeDef hi2c1;
extern ADC_HandleTypeDef hadc1;
extern UART_HandleTypeDef huart2;

// next byte received on the debug uart (J6), or -1 if there is none
int debug_getc(void);

// put work_begin and work_end around one cycle's work. the scope pin is high in
// between, and work_end returns how long that was in microseconds
void work_begin(void);
uint32_t work_end(void);

// reset into the chip's built in uart bootloader so it can be reflashed
void reboot_to_bootloader(void);

void Error_Handler(void);

#endif
