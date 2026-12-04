// interrupt handlers (USART2_IRQHandler lives in main.c next to the uart code)
#include "main.h"

// crashed: motor off, both leds solid on. stays like this until power cycled
static void crash(void)
{
    __disable_irq();
    MOTOR_GPIO_PORT->BSRR = MOTOR_GPIO_PIN;
    RED_GPIO_PORT->BRR = RED_GPIO_PIN;
    GREEN_GPIO_PORT->BRR = GREEN_GPIO_PIN;
    while (1) { }
}

void NMI_Handler(void)        { crash(); }
void HardFault_Handler(void)  { crash(); }
void MemManage_Handler(void)  { crash(); }
void BusFault_Handler(void)   { crash(); }
void UsageFault_Handler(void) { crash(); }

void SVC_Handler(void)      { }
void DebugMon_Handler(void) { }
void PendSV_Handler(void)   { }

// 1 ms tick used by HAL_GetTick and HAL_Delay
void SysTick_Handler(void)
{
    HAL_IncTick();
}
