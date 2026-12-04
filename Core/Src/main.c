// board setup for the collar pcb (STM32L452RCT6)
// this replaces the main.c that cubemx would generate: clocks, pins, i2c, adc, uart
#include <stdio.h>
#include "main.h"
#include "app.h"

void bringup_run(void);

I2C_HandleTypeDef hi2c1;
ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart2;

// ---------------------------------------------------------------------------
// getting into the ROM bootloader without a BOOT0 jumper
//
// the board ties BOOT0 low and usb is power only, so the only way to reflash
// over uart is to jump into ST's bootloader in system memory ourselves.
// three ways in:
//   1. blank chip: the chip does this on its own
//   2. hold the button while switching power on
//   3. stm32flash knocking on the uart (two 0x7F bytes), see USART2_IRQHandler
// ---------------------------------------------------------------------------
#define SYSTEM_MEMORY  0x1FFF0000UL
#define BOOT_MAGIC     0xB007104DUL

// .noinit is not cleared at startup so this survives a software reset
static volatile uint32_t boot_request __attribute__((section(".noinit")));

static void jump_to_rom_bootloader(void)
{
    uint32_t sp = *(volatile uint32_t *)SYSTEM_MEMORY;
    uint32_t pc = *(volatile uint32_t *)(SYSTEM_MEMORY + 4);

    // map system memory at address 0 like a real BOOT0 boot would
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    SYSCFG->MEMRMP = SYSCFG_MEMRMP_MEM_MODE_0;

    __asm volatile("msr msp, %0\n bx %1\n" : : "r"(sp), "r"(pc));
    while (1) { }
}

void reboot_to_bootloader(void)
{
    // reset first so the bootloader starts from a clean chip
    boot_request = BOOT_MAGIC;
    NVIC_SystemReset();
}

// runs first thing in main, before any other setup
static void early_boot_check(void)
{
    volatile uint32_t i;

    if (boot_request == BOOT_MAGIC) {
        boot_request = 0;
        jump_to_rom_bootloader();
    }
    boot_request = 0;

    // button held at power on? pins reset to analog so make PC13 an input first
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOCEN;
    (void)RCC->AHB2ENR;
    GPIOC->MODER &= ~GPIO_MODER_MODE13;

    // has to stay low the whole time (roughly 50 ms), any high = normal boot
    for (i = 0; i < 40000; i++) {
        if (GPIOC->IDR & GPIO_IDR_ID13)
            return;
    }
    jump_to_rom_bootloader();
}

// ---------------------------------------------------------------------------
// debug uart (J6 header): printf goes out, single key commands come in
// both directions go through small buffers and the interrupt, so a printf
// returns straight away instead of holding up the 10 ms loop while it sends
// ---------------------------------------------------------------------------
#define RX_BUF_SIZE 32
#define TX_BUF_SIZE 1024
static volatile uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint8_t rx_head, rx_tail;
static volatile uint8_t tx_buf[TX_BUF_SIZE];
static volatile uint16_t tx_head, tx_tail;

void USART2_IRQHandler(void)
{
    static uint32_t last_knock;
    static int knocked;
    uint32_t isr = USART2->ISR;
    uint8_t c, next;

    // clear overrun / framing / noise / parity so the receiver keeps going
    USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;

    // room for the next byte going out
    if ((isr & USART_ISR_TXE) && (USART2->CR1 & USART_CR1_TXEIE)) {
        if (tx_tail != tx_head) {
            USART2->TDR = tx_buf[tx_tail];
            tx_tail = (tx_tail + 1) % TX_BUF_SIZE;
        } else {
            // nothing left to send
            USART2->CR1 &= ~USART_CR1_TXEIE;
        }
    }

    if (!(isr & USART_ISR_RXNE))
        return;
    c = (uint8_t)USART2->RDR;

    // stm32flash starts by sending 0x7F. two of them within 3 s means someone
    // is trying to flash us, so hand over to the bootloader
    if (c == 0x7F) {
        if (knocked && HAL_GetTick() - last_knock < 3000)
            reboot_to_bootloader();
        knocked = 1;
        last_knock = HAL_GetTick();
        return;
    }
    knocked = 0;

    next = (rx_head + 1) % RX_BUF_SIZE;
    if (next != rx_tail) {
        rx_buf[rx_head] = c;
        rx_head = next;
    }
}

int debug_getc(void)
{
    uint8_t c;

    if (rx_tail == rx_head)
        return -1;
    c = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
    return c;
}

// printf ends up here. the bytes are queued and the interrupt sends them
int _write(int fd, char *data, int len)
{
    uint16_t next;
    int i;

    (void)fd;
    for (i = 0; i < len; i++) {
        next = (tx_head + 1) % TX_BUF_SIZE;

        // buffer full (a big register dump): wait for the interrupt to make room
        while (next == tx_tail) { }

        tx_buf[tx_head] = data[i];
        tx_head = next;

        __disable_irq();
        USART2->CR1 |= USART_CR1_TXEIE;
        __enable_irq();
    }
    return len;
}

// ---------------------------------------------------------------------------
// loop timing: scope pin plus the chip's own cycle counter
// ---------------------------------------------------------------------------
static uint32_t work_start;

static void timing_init(void)
{
    // the cycle counter counts cpu clock ticks, 16 per microsecond
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void work_begin(void)
{
    SCOPE_GPIO_PORT->BSRR = SCOPE_GPIO_PIN;
    work_start = DWT->CYCCNT;
}

uint32_t work_end(void)
{
    uint32_t cycles = DWT->CYCCNT - work_start;

    SCOPE_GPIO_PORT->BRR = SCOPE_GPIO_PIN;
    return cycles / (SystemCoreClock / 1000000U);
}

// ---------------------------------------------------------------------------
// peripheral setup
// ---------------------------------------------------------------------------

// no crystal on the board, so run everything from the internal 16 MHz HSI
static void clock_init(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_NONE;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK)
        Error_Handler();

    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0) != HAL_OK)
        Error_Handler();
}

static void gpio_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // set the level before making them outputs so the motor and leds never glitch on
    HAL_GPIO_WritePin(GPIOA, MOTOR_GPIO_PIN | GREEN_GPIO_PIN | RED_GPIO_PIN, GPIO_PIN_SET);
    gpio.Pin = MOTOR_GPIO_PIN | GREEN_GPIO_PIN | RED_GPIO_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);

    // scope test point for the loop timing check, idles low
    HAL_GPIO_WritePin(SCOPE_GPIO_PORT, SCOPE_GPIO_PIN, GPIO_PIN_RESET);
    gpio.Pin = SCOPE_GPIO_PIN;
    HAL_GPIO_Init(SCOPE_GPIO_PORT, &gpio);

    // button has its own 10k pull-up (R11)
    gpio.Pin = BUTTON_GPIO_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(BUTTON_GPIO_PORT, &gpio);
}

static void uart_init(void)
{
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK)
        Error_Handler();

    // receive with our own small interrupt handler above
    USART2->CR1 |= USART_CR1_RXNEIE;
    HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);

    setvbuf(stdout, NULL, _IONBF, 0);
}

// if we got reset in the middle of an i2c read, an imu can be left holding SDA
// low and the bus looks busy forever. clocking SCL by hand lets it finish.
static void i2c_unstick(void)
{
    GPIO_InitTypeDef gpio = {0};
    int i;

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    for (i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        HAL_Delay(1);
    }

    // stop condition: SDA goes high while SCL is high
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    HAL_Delay(1);
}

static void i2c_init(void)
{
    hi2c1.Instance = I2C1;
    // 400 kHz with a 16 MHz i2c clock, values from the RM0394 timing table:
    // PRESC=1 SCLDEL=3 SDADEL=2 SCLH=3 SCLL=9
    hi2c1.Init.Timing = 0x10320309;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
        Error_Handler();
    if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
        Error_Handler();
}

static void adc_init(void)
{
    ADC_ChannelConfTypeDef ch = {0};

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.OversamplingMode = DISABLE;
    if (HAL_ADC_Init(&hadc1) != HAL_OK)
        Error_Handler();

    // battery divider on PA0 = ADC1 channel 5. the divider is 470k/470k so use
    // the longest sample time
    ch.Channel = ADC_CHANNEL_5;
    ch.Rank = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
    ch.SingleDiff = ADC_SINGLE_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;
    ch.Offset = 0;
    if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK)
        Error_Handler();
}

// pin setup for each peripheral, called by the HAL init functions above
void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef gpio = {0};

    if (hi2c->Instance != I2C1)
        return;

    // PB8 = SCL, PB9 = SDA, pull-ups are on the board (R12, R13)
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &gpio);
    __HAL_RCC_I2C1_CLK_ENABLE();
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};

    if (huart->Instance != USART2)
        return;

    // PA2 = TX, PA3 = RX. pull-up on RX so it stays quiet with nothing plugged in
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
    GPIO_InitTypeDef gpio = {0};

    if (hadc->Instance != ADC1)
        return;

    __HAL_RCC_ADC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);
}

// something in setup failed: motor off, red led flashing fast
void Error_Handler(void)
{
    volatile uint32_t i;

    __disable_irq();
    while (1) {
        MOTOR_GPIO_PORT->BSRR = MOTOR_GPIO_PIN;
        RED_GPIO_PORT->ODR ^= RED_GPIO_PIN;
        for (i = 0; i < 200000; i++) { }
    }
}

int main(void)
{
    uint32_t i;

    early_boot_check();

    // put everything back to its reset state. this matters when the bootloader
    // starts us straight after flashing instead of through a real reset: it can
    // leave its own interrupts and peripherals switched on
    SysTick->CTRL = 0;
    for (i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFF;
        NVIC->ICPR[i] = 0xFFFFFFFF;
    }
    __enable_irq();
    __HAL_RCC_APB1_FORCE_RESET();
    __HAL_RCC_APB1_RELEASE_RESET();
    __HAL_RCC_APB2_FORCE_RESET();
    __HAL_RCC_APB2_RELEASE_RESET();
    __HAL_RCC_AHB2_FORCE_RESET();
    __HAL_RCC_AHB2_RELEASE_RESET();

    HAL_Init();
    clock_init();
    gpio_init();
    timing_init();
    uart_init();
    i2c_unstick();
    i2c_init();
    adc_init();

#ifdef BRINGUP
    bringup_run();
#else
    printf("\r\nposture monitor firmware (built %s %s)\r\n", __DATE__, __TIME__);
    app_init();
    while (1) {
        app_loop();
    }
#endif
}
