/**
 * STM32F401CCU6 — EXTI nesting + timing; motor follows LED active state
 *
 * Hardware:
 *   PB4  — button → low-priority IRQ  (EXTI4)
 *   PB5  — button → high-priority IRQ (EXTI9_5)
 *   PA12 / PA15 — green / red LED
 *   PA7..PA4 — 28BYJ-48 IN1..IN4 (half-step)
 *
 * LED states (restored interrupt lesson):
 *   Regular: both LEDs blink 5 Hz     (main, HAL_GetTick)
 *   Low:     green blinks ~3 Hz / 5 s (EXTI4 ISR)
 *   High:    red blinks 10 Hz / 3 s   (EXTI9_5 ISR, can preempt Low)
 *
 * Motor follows the same active state (always rotating):
 *   Regular → left  @ 300 pps
 *   Low     → left  @ 100 pps (rated)
 *   High    → right @ 500 pps (pull-in)
 */

#include "stm32f4xx_hal.h"

#define LED_GREEN_PIN   GPIO_PIN_12
#define LED_GREEN_PORT  GPIOA
#define LED_RED_PIN     GPIO_PIN_15
#define LED_RED_PORT    GPIOA

#define BTN_LO_PIN      GPIO_PIN_4
#define BTN_HI_PIN      GPIO_PIN_5
#define BTN_PORT        GPIOB

#define STEP_IN1_PIN    GPIO_PIN_7
#define STEP_IN2_PIN    GPIO_PIN_6
#define STEP_IN3_PIN    GPIO_PIN_5
#define STEP_IN4_PIN    GPIO_PIN_4
#define STEP_PORT       GPIOA
#define STEP_PINS       (STEP_IN1_PIN | STEP_IN2_PIN | STEP_IN3_PIN | STEP_IN4_PIN)

#define IDLE_HALF_MS    100U   /* regular: 5 Hz  */
#define LO_HALF_MS      167U   /* low:     ~3 Hz */
#define HI_HALF_MS       50U   /* high:    10 Hz */

#define LO_DURATION_MS  5000U
#define HI_DURATION_MS  3000U

#define PRIO_EXTI_HI    1U
#define PRIO_EXTI_LO    2U

/* 28BYJ-48 half-step; 4096 steps/rev → RPM ≈ pps * 60 / 4096 */
#define MOTOR_REGULAR_PPS  300U
#define MOTOR_LOW_PPS      100U
#define MOTOR_HIGH_PPS     500U

typedef enum {
    STATE_REGULAR = 0,
    STATE_LOW,
    STATE_HIGH,
} app_state_t;

typedef enum {
    DIR_LEFT = 0,
    DIR_RIGHT,
} direction_t;

static const uint8_t STEP_SEQ[8] = {
    0x08, 0x0C, 0x04, 0x06, 0x02, 0x03, 0x01, 0x09
};

static volatile app_state_t g_state = STATE_REGULAR;
static volatile uint8_t g_low_active;

static direction_t g_dir = DIR_LEFT;
static uint32_t g_step_cycles;
static uint32_t g_next_step_cy;
static int8_t g_step_idx;

static uint32_t g_next_idle_ms;
static uint8_t g_idle_led_on;

static void SystemClock_Config(void);
static void gpio_init(void);
static void exti_init(void);
static void dwt_init(void);
static void busy_delay_ms(uint32_t ms);
static void blink_for(GPIO_TypeDef *port, uint16_t pin,
                      uint32_t half_ms, uint32_t duration_ms);
static void idle_leds_update(uint32_t now);
static void motor_apply_state(app_state_t state);
static void stepper_write_phase(uint8_t phase);
static void stepper_update(void);
void Error_Handler(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    dwt_init();
    gpio_init();
    exti_init();

    g_next_idle_ms = HAL_GetTick();
    motor_apply_state(STATE_REGULAR);

    while (1) {
        idle_leds_update(HAL_GetTick());
        stepper_update();
    }
}

/* ---------- regular LEDs (timing) ---------- */

static void idle_leds_update(uint32_t now)
{
    if (g_state != STATE_REGULAR) {
        return;
    }

    if ((int32_t)(now - g_next_idle_ms) < 0) {
        return;
    }

    g_next_idle_ms += IDLE_HALF_MS;
    if ((int32_t)(now - g_next_idle_ms) > 0) {
        g_next_idle_ms = now + IDLE_HALF_MS;
    }

    g_idle_led_on ^= 1U;
    HAL_GPIO_WritePin(GPIOA, LED_GREEN_PIN | LED_RED_PIN,
                      g_idle_led_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ---------- DWT wait (ISR-safe; motor keeps stepping) ---------- */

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
        stepper_update();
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

/* ---------- motor follows LED active state ---------- */

static void motor_apply_state(app_state_t state)
{
    uint32_t pps;

    g_state = state;

    switch (state) {
    case STATE_LOW:
        g_dir = DIR_LEFT;
        pps = MOTOR_LOW_PPS;
        break;
    case STATE_HIGH:
        g_dir = DIR_RIGHT;
        pps = MOTOR_HIGH_PPS;
        break;
    case STATE_REGULAR:
    default:
        g_dir = DIR_LEFT;
        pps = MOTOR_REGULAR_PPS;
        break;
    }

    g_step_cycles = SystemCoreClock / pps;
    if (g_step_cycles == 0U) {
        g_step_cycles = 1U;
    }
    g_next_step_cy = DWT->CYCCNT;
}

static void stepper_write_phase(uint8_t phase)
{
    HAL_GPIO_WritePin(STEP_PORT, STEP_IN1_PIN,
                      (phase & 0x08U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STEP_PORT, STEP_IN2_PIN,
                      (phase & 0x04U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STEP_PORT, STEP_IN3_PIN,
                      (phase & 0x02U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STEP_PORT, STEP_IN4_PIN,
                      (phase & 0x01U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void stepper_update(void)
{
    if ((int32_t)(DWT->CYCCNT - g_next_step_cy) < 0) {
        return;
    }

    g_next_step_cy += g_step_cycles;
    if ((int32_t)(DWT->CYCCNT - g_next_step_cy) > 0) {
        g_next_step_cy = DWT->CYCCNT + g_step_cycles;
    }

    if (g_dir == DIR_LEFT) {
        g_step_idx++;
        if (g_step_idx > 7) {
            g_step_idx = 0;
        }
    } else {
        g_step_idx--;
        if (g_step_idx < 0) {
            g_step_idx = 7;
        }
    }

    stepper_write_phase(STEP_SEQ[g_step_idx]);
}

/* ---------- GPIO + EXTI ---------- */

static void gpio_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = LED_GREEN_PIN | LED_RED_PIN | STEP_PINS;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);
    HAL_GPIO_WritePin(GPIOA, LED_GREEN_PIN | LED_RED_PIN | STEP_PINS, GPIO_PIN_RESET);

    gpio.Pin = BTN_LO_PIN | BTN_HI_PIN;
    gpio.Mode = GPIO_MODE_IT_FALLING;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(BTN_PORT, &gpio);
}

static void exti_init(void)
{
    HAL_NVIC_SetPriority(EXTI4_IRQn, PRIO_EXTI_LO, 0);
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);

    HAL_NVIC_SetPriority(EXTI9_5_IRQn, PRIO_EXTI_HI, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    busy_delay_ms(20);
    if (HAL_GPIO_ReadPin(BTN_PORT, GPIO_Pin) != GPIO_PIN_RESET) {
        return;
    }

    if (GPIO_Pin == BTN_LO_PIN) {
        g_low_active = 1U;
        motor_apply_state(STATE_LOW);
        HAL_GPIO_WritePin(LED_RED_PORT, LED_RED_PIN, GPIO_PIN_RESET);
        blink_for(LED_GREEN_PORT, LED_GREEN_PIN, LO_HALF_MS, LO_DURATION_MS);
        g_low_active = 0U;
        motor_apply_state(STATE_REGULAR);
    } else if (GPIO_Pin == BTN_HI_PIN) {
        motor_apply_state(STATE_HIGH);
        HAL_GPIO_WritePin(LED_GREEN_PORT, LED_GREEN_PIN, GPIO_PIN_RESET);
        blink_for(LED_RED_PORT, LED_RED_PIN, HI_HALF_MS, HI_DURATION_MS);
        /* resume Low if it was preempted, else Regular */
        motor_apply_state(g_low_active ? STATE_LOW : STATE_REGULAR);
    }

    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_Pin);
    g_next_idle_ms = HAL_GetTick();
    g_idle_led_on = 0U;
}

void EXTI4_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(BTN_LO_PIN);
}

void EXTI9_5_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(BTN_HI_PIN);
}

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
    osc.PLL.PLLP = RCC_PLLP_DIV4;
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
