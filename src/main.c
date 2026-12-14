/**
 * STM32F401CCU6 — EXTI priority / nesting study + UART monitor
 *
 * Hardware:
 *   PB4  — button to GND, internal pull-up  → low-priority IRQ  (EXTI4)
 *   PB5  — button to GND, internal pull-up  → high-priority IRQ (EXTI9_5)
 *   PA12 — green LED (active high assumed)
 *   PA15 — red LED   (active high assumed)
 *   PA9  — USART1_TX → USB-UART RX
 *   PA10 — USART1_RX ← USB-UART TX (GND common)
 *
 * Serial: 115200 8N1 — one line per state change (current mode only).
 */

#include "stm32f4xx_hal.h"
#include <string.h>

/* ---- pins ---- */
#define LED_GREEN_PIN   GPIO_PIN_12
#define LED_GREEN_PORT  GPIOA
#define LED_RED_PIN     GPIO_PIN_15
#define LED_RED_PORT    GPIOA

#define BTN_LO_PIN      GPIO_PIN_4   /* PB4 — lower priority */
#define BTN_HI_PIN      GPIO_PIN_5   /* PB5 — higher priority */
#define BTN_PORT        GPIOB

/* Blink half-periods (toggle interval) for frequency F: T/2 = 1000/(2F) ms */
#define IDLE_HALF_MS    100U   /* 5 Hz  */
#define LO_HALF_MS      167U   /* ~3 Hz */
#define HI_HALF_MS       50U   /* 10 Hz */

#define LO_DURATION_MS  5000U
#define HI_DURATION_MS  3000U

/* NVIC preemption priorities (lower number = higher priority) */
#define PRIO_EXTI_HI    1U     /* PB5 / EXTI9_5 */
#define PRIO_EXTI_LO    2U     /* PB4 / EXTI4   */

typedef enum {
    MON_IDLE = 0,
    MON_EXTI4_ROUTINE,
    MON_EXTI9_5_ROUTINE,
} monitor_state_t;

static UART_HandleTypeDef huart1;
static volatile monitor_state_t g_mon_state = MON_IDLE;
static volatile uint8_t g_exti4_routine_active;

static void SystemClock_Config(void);
static void gpio_init(void);
static void uart_init(void);
static void exti_init(void);
static void dwt_init(void);
static void busy_delay_ms(uint32_t ms);
static void blink_for(GPIO_TypeDef *port, uint16_t pin,
                      uint32_t half_ms, uint32_t duration_ms);
static void monitor_show_state(monitor_state_t state);
void Error_Handler(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    dwt_init();
    gpio_init();
    uart_init();
    exti_init();
    monitor_show_state(MON_IDLE);

    /* Idle: both LEDs blink together at 5 Hz (same phase) */
    while (1) {
        HAL_GPIO_WritePin(GPIOA, LED_GREEN_PIN | LED_RED_PIN, GPIO_PIN_SET);
        HAL_Delay(IDLE_HALF_MS);
        HAL_GPIO_WritePin(GPIOA, LED_GREEN_PIN | LED_RED_PIN, GPIO_PIN_RESET);
        HAL_Delay(IDLE_HALF_MS);
    }
}

/* ---------- UART monitor (115200 on USART1 / PA9 TX) ---------- */

static void uart_init(void)
{
    __HAL_RCC_USART1_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &gpio);

    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        Error_Handler();
    }
}

static const char *state_line(monitor_state_t state)
{
    switch (state) {
    case MON_IDLE:
        return "Regular state\r\n";
    case MON_EXTI4_ROUTINE:
        return "Low priority interruption is active\r\n";
    case MON_EXTI9_5_ROUTINE:
        return "High priority interruption is active\r\n";
    default:
        return "Unknown state\r\n";
    }
}

static void monitor_show_state(monitor_state_t state)
{
    static monitor_state_t last = (monitor_state_t)-1;

    if (state == last) {
        return;
    }
    last = state;
    g_mon_state = state;

    const char *line = state_line(state);
    HAL_UART_Transmit(&huart1, (const uint8_t *)line, (uint16_t)strlen(line), 100);
}

/* ---------- DWT busy-wait (works inside ISRs; no SysTick needed) ---------- */

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void busy_delay_ms(uint32_t ms)
{
    uint32_t cycles = (SystemCoreClock / 1000U) * ms;
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < cycles) {
        /* higher-priority IRQs can still preempt this wait */
    }
}

static void blink_for(GPIO_TypeDef *port, uint16_t pin,
                      uint32_t half_ms, uint32_t duration_ms)
{
    uint32_t elapsed = 0;
    while (elapsed + (2U * half_ms) <= duration_ms) {
        HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
        busy_delay_ms(half_ms);
        HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
        busy_delay_ms(half_ms);
        elapsed += 2U * half_ms;
    }
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
}

/* ---------- GPIO ---------- */

static void gpio_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();

    /*
     * PA15 = JTDI, PB4 = NJTRST after reset.
     * Configuring them as GPIO releases JTAG; SWD (PA13/PA14) stays active.
     */
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = LED_GREEN_PIN | LED_RED_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);
    HAL_GPIO_WritePin(GPIOA, LED_GREEN_PIN | LED_RED_PIN, GPIO_PIN_RESET);

    /* Buttons: input + internal pull-up, falling edge = press to GND */
    gpio.Pin = BTN_LO_PIN | BTN_HI_PIN;
    gpio.Mode = GPIO_MODE_IT_FALLING;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(BTN_PORT, &gpio);
}

static void exti_init(void)
{
    /* Map EXTI4 → PB4, EXTI5 → PB5 */
    HAL_NVIC_SetPriority(EXTI4_IRQn, PRIO_EXTI_LO, 0);
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);

    HAL_NVIC_SetPriority(EXTI9_5_IRQn, PRIO_EXTI_HI, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

/* ---------- EXTI callbacks (called from HAL IRQ handlers) ---------- */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    /* Simple debounce: wait and confirm pin still low (pressed) */
    busy_delay_ms(20);
    if (HAL_GPIO_ReadPin(BTN_PORT, GPIO_Pin) != GPIO_PIN_RESET) {
        return;
    }

    if (GPIO_Pin == BTN_LO_PIN) {
        monitor_show_state(MON_EXTI4_ROUTINE);
        g_exti4_routine_active = 1U;

        HAL_GPIO_WritePin(LED_RED_PORT, LED_RED_PIN, GPIO_PIN_RESET);
        blink_for(LED_GREEN_PORT, LED_GREEN_PIN, LO_HALF_MS, LO_DURATION_MS);

        g_exti4_routine_active = 0U;
        monitor_show_state(MON_IDLE);
    } else if (GPIO_Pin == BTN_HI_PIN) {
        monitor_show_state(MON_EXTI9_5_ROUTINE);

        HAL_GPIO_WritePin(LED_GREEN_PORT, LED_GREEN_PIN, GPIO_PIN_RESET);
        blink_for(LED_RED_PORT, LED_RED_PIN, HI_HALF_MS, HI_DURATION_MS);

        if (g_exti4_routine_active) {
            monitor_show_state(MON_EXTI4_ROUTINE);
        } else {
            monitor_show_state(MON_IDLE);
        }
    }

    /* Clear any bounce edges queued while we were blinking */
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_Pin);
}

void EXTI4_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(BTN_LO_PIN);
}

void EXTI9_5_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(BTN_HI_PIN);
}

/* ---------- Clock: HSI 16 MHz → PLL → 84 MHz ---------- */

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM = 16;
    osc.PLL.PLLN = 336;
    osc.PLL.PLLP = RCC_PLLP_DIV4; /* 84 MHz */
    osc.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        while (1) {
        }
    }

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                  | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) {
        while (1) {
        }
    }
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif