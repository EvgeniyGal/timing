/**
 * STM32F401CCU6 — cooperative timing (no blocking delays)
 *
 * Hardware:
 *   PB4  — green button to GND, internal pull-up
 *   PB5  — red button to GND, internal pull-up
 *   PA12 — green LED
 *   PA15 — red LED
 *   PA7  — stepper IN1
 *   PA6  — stepper IN2
 *   PA5  — stepper IN3
 *   PA4  — stepper IN4
 *
 * Buttons (held):
 *   green only  → rotate left
 *   red only    → rotate right
 *   both        → rotate left
 *   neither     → stop (coils off)
 *
 * Timing: SysTick → HAL_GetTick(); main loop schedules work by deadlines.
 */

#include "stm32f4xx_hal.h"

/* ---- LEDs ---- */
#define LED_GREEN_PIN   GPIO_PIN_12
#define LED_GREEN_PORT  GPIOA
#define LED_RED_PIN     GPIO_PIN_15
#define LED_RED_PORT    GPIOA

/* ---- buttons (active low) ---- */
#define BTN_GREEN_PIN   GPIO_PIN_4   /* PB4 */
#define BTN_RED_PIN     GPIO_PIN_5   /* PB5 */
#define BTN_PORT        GPIOB

/* ---- stepper (ULN2003 / 28BYJ-48 style) ---- */
#define STEP_IN1_PIN    GPIO_PIN_7   /* PA7 */
#define STEP_IN2_PIN    GPIO_PIN_6   /* PA6 */
#define STEP_IN3_PIN    GPIO_PIN_5   /* PA5 */
#define STEP_IN4_PIN    GPIO_PIN_4   /* PA4 */
#define STEP_PORT       GPIOA
#define STEP_PINS       (STEP_IN1_PIN | STEP_IN2_PIN | STEP_IN3_PIN | STEP_IN4_PIN)

#define STEP_INTERVAL_MS   2U   /* time between successive half-steps */
#define DEBOUNCE_MS       20U

typedef enum {
    DIR_STOP = 0,
    DIR_LEFT,
    DIR_RIGHT,
} direction_t;

/* Half-step sequence: bit3=IN1 … bit0=IN4 */
static const uint8_t STEP_SEQ[8] = {
    0x08, /* 1000 */
    0x0C, /* 1100 */
    0x04, /* 0100 */
    0x06, /* 0110 */
    0x02, /* 0010 */
    0x03, /* 0011 */
    0x01, /* 0001 */
    0x09, /* 1001 */
};

static direction_t g_dir = DIR_STOP;
static int8_t g_step_idx;
static uint32_t g_next_step_ms;
static uint32_t g_btn_stable_ms;
static uint8_t g_btn_raw;
static uint8_t g_btn_stable;

static void SystemClock_Config(void);
static void gpio_init(void);
static void buttons_update(uint32_t now);
static void direction_apply(direction_t dir);
static void stepper_coils_off(void);
static void stepper_write_phase(uint8_t phase);
static void stepper_update(uint32_t now);
void Error_Handler(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    gpio_init();

    g_next_step_ms = HAL_GetTick();
    g_btn_stable_ms = HAL_GetTick();
    stepper_coils_off();
    direction_apply(DIR_STOP);

    while (1) {
        uint32_t now = HAL_GetTick();
        buttons_update(now);
        stepper_update(now);
    }
}

/* ---------- buttons: sample + debounce by timestamp ---------- */

static uint8_t buttons_read_raw(void)
{
    uint8_t raw = 0;
    if (HAL_GPIO_ReadPin(BTN_PORT, BTN_GREEN_PIN) == GPIO_PIN_RESET) {
        raw |= 1U; /* green */
    }
    if (HAL_GPIO_ReadPin(BTN_PORT, BTN_RED_PIN) == GPIO_PIN_RESET) {
        raw |= 2U; /* red */
    }
    return raw;
}

static direction_t direction_from_buttons(uint8_t stable)
{
    /* both → left; green → left; red → right; none → stop */
    if (stable == 0U) {
        return DIR_STOP;
    }
    if ((stable & 1U) != 0U) {
        return DIR_LEFT;   /* green alone or both */
    }
    return DIR_RIGHT;      /* red only */
}

static void buttons_update(uint32_t now)
{
    uint8_t raw = buttons_read_raw();

    if (raw != g_btn_raw) {
        g_btn_raw = raw;
        g_btn_stable_ms = now;
        return;
    }

    if ((now - g_btn_stable_ms) < DEBOUNCE_MS) {
        return;
    }

    if (raw == g_btn_stable) {
        return;
    }

    g_btn_stable = raw;
    direction_apply(direction_from_buttons(g_btn_stable));
}

static void direction_apply(direction_t dir)
{
    g_dir = dir;

    switch (dir) {
    case DIR_LEFT:
        HAL_GPIO_WritePin(LED_GREEN_PORT, LED_GREEN_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(LED_RED_PORT, LED_RED_PIN, GPIO_PIN_RESET);
        break;
    case DIR_RIGHT:
        HAL_GPIO_WritePin(LED_GREEN_PORT, LED_GREEN_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(LED_RED_PORT, LED_RED_PIN, GPIO_PIN_SET);
        break;
    default:
        HAL_GPIO_WritePin(LED_GREEN_PORT, LED_GREEN_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(LED_RED_PORT, LED_RED_PIN, GPIO_PIN_RESET);
        stepper_coils_off();
        break;
    }
}

/* ---------- stepper: advance only when deadline reached ---------- */

static void stepper_coils_off(void)
{
    HAL_GPIO_WritePin(STEP_PORT, STEP_PINS, GPIO_PIN_RESET);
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

static void stepper_update(uint32_t now)
{
    if (g_dir == DIR_STOP) {
        return;
    }

    if ((int32_t)(now - g_next_step_ms) < 0) {
        return;
    }

    /* Schedule next step from the deadline to keep average rate stable */
    g_next_step_ms += STEP_INTERVAL_MS;
    if ((int32_t)(now - g_next_step_ms) > 0) {
        /* fell behind: resync so we do not catch up in a burst */
        g_next_step_ms = now + STEP_INTERVAL_MS;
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

/* ---------- GPIO ---------- */

static void gpio_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /*
     * PA15 = JTDI, PB4 = NJTRST after reset.
     * Configuring them as GPIO releases JTAG; SWD (PA13/PA14) stays active.
     */
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = LED_GREEN_PIN | LED_RED_PIN | STEP_PINS;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);
    HAL_GPIO_WritePin(GPIOA, LED_GREEN_PIN | LED_RED_PIN | STEP_PINS, GPIO_PIN_RESET);

    gpio.Pin = BTN_GREEN_PIN | BTN_RED_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(BTN_PORT, &gpio);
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
