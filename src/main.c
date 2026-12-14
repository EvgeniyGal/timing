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
 * Buttons (held) — LEDs use original blink rates from interrupt lesson:
 *   none   → both LEDs blink 5 Hz; motor stop
 *   green  → green blinks ~3 Hz; motor left  @ 5.00 Hz  (500 x100 Hz)
 *   red    → red blinks 10 Hz;   motor right @ 30.00 Hz (3000 x100 Hz)
 *   both   → both LEDs blink 5 Hz; motor left @ 10.00 Hz (1000 x100 Hz)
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

/*
 * LED blink half-periods from repo (toggle interval).
 * Frequency F → T/2 = 1000/(2F) ms
 */
#define IDLE_HALF_MS    100U   /* 5 Hz  — idle / both */
#define LO_HALF_MS      167U   /* ~3 Hz — green        */
#define HI_HALF_MS       50U   /* 10 Hz — red          */

/*
 * Motor step rates in x100 Hz (value / 100 = Hz).
 * Interval ms = 100000 / rate_x100
 */
#define MOTOR_RED_X100    3000U  /* 30.00 Hz */
#define MOTOR_GREEN_X100   500U  /*  5.00 Hz */
#define MOTOR_BOTH_X100   1000U  /* 10.00 Hz */

#define DEBOUNCE_MS       20U

typedef enum {
    MODE_IDLE = 0,
    MODE_GREEN,
    MODE_RED,
    MODE_BOTH,
} mode_t;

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

static mode_t g_mode = MODE_IDLE;
static direction_t g_dir = DIR_STOP;
static uint32_t g_step_interval_ms;
static int8_t g_step_idx;
static uint32_t g_next_step_ms;

static uint32_t g_led_half_ms = IDLE_HALF_MS;
static uint32_t g_next_led_ms;
static uint8_t g_led_on;

static uint32_t g_btn_stable_ms;
static uint8_t g_btn_raw;
static uint8_t g_btn_stable;

static void SystemClock_Config(void);
static void gpio_init(void);
static void buttons_update(uint32_t now);
static void mode_apply(mode_t mode);
static void leds_update(uint32_t now);
static void leds_set_level(uint8_t on);
static void stepper_coils_off(void);
static void stepper_write_phase(uint8_t phase);
static void stepper_update(uint32_t now);
static uint32_t motor_interval_ms(uint32_t rate_x100);
void Error_Handler(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    gpio_init();

    g_btn_stable_ms = HAL_GetTick();
    mode_apply(MODE_IDLE);

    while (1) {
        uint32_t now = HAL_GetTick();
        buttons_update(now);
        leds_update(now);
        stepper_update(now);
    }
}

static uint32_t motor_interval_ms(uint32_t rate_x100)
{
    /* f_Hz = rate_x100 / 100 → T_ms = 1000 / f = 100000 / rate_x100 */
    return 100000U / rate_x100;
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

static mode_t mode_from_buttons(uint8_t stable)
{
    switch (stable) {
    case 1U:
        return MODE_GREEN;
    case 2U:
        return MODE_RED;
    case 3U:
        return MODE_BOTH;
    default:
        return MODE_IDLE;
    }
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
    mode_apply(mode_from_buttons(g_btn_stable));
}

static void mode_apply(mode_t mode)
{
    g_mode = mode;
    g_led_on = 0U;
    g_next_led_ms = HAL_GetTick();
    g_next_step_ms = HAL_GetTick();

    switch (mode) {
    case MODE_GREEN:
        g_led_half_ms = LO_HALF_MS;
        g_dir = DIR_LEFT;
        g_step_interval_ms = motor_interval_ms(MOTOR_GREEN_X100);
        break;
    case MODE_RED:
        g_led_half_ms = HI_HALF_MS;
        g_dir = DIR_RIGHT;
        g_step_interval_ms = motor_interval_ms(MOTOR_RED_X100);
        break;
    case MODE_BOTH:
        g_led_half_ms = IDLE_HALF_MS;
        g_dir = DIR_LEFT;
        g_step_interval_ms = motor_interval_ms(MOTOR_BOTH_X100);
        break;
    default:
        g_led_half_ms = IDLE_HALF_MS;
        g_dir = DIR_STOP;
        g_step_interval_ms = 0U;
        stepper_coils_off();
        break;
    }

    leds_set_level(0U);
}

/* ---------- LEDs: same blink rates as repo, non-blocking ---------- */

static void leds_set_level(uint8_t on)
{
    GPIO_PinState level = on ? GPIO_PIN_SET : GPIO_PIN_RESET;

    switch (g_mode) {
    case MODE_GREEN:
        HAL_GPIO_WritePin(LED_GREEN_PORT, LED_GREEN_PIN, level);
        HAL_GPIO_WritePin(LED_RED_PORT, LED_RED_PIN, GPIO_PIN_RESET);
        break;
    case MODE_RED:
        HAL_GPIO_WritePin(LED_GREEN_PORT, LED_GREEN_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(LED_RED_PORT, LED_RED_PIN, level);
        break;
    case MODE_BOTH:
    case MODE_IDLE:
    default:
        /* both LEDs same phase (idle / both buttons) */
        HAL_GPIO_WritePin(GPIOA, LED_GREEN_PIN | LED_RED_PIN, level);
        break;
    }
}

static void leds_update(uint32_t now)
{
    if ((int32_t)(now - g_next_led_ms) < 0) {
        return;
    }

    g_next_led_ms += g_led_half_ms;
    if ((int32_t)(now - g_next_led_ms) > 0) {
        g_next_led_ms = now + g_led_half_ms;
    }

    g_led_on ^= 1U;
    leds_set_level(g_led_on);
}

/* ---------- stepper: own rate, independent of LED timing ---------- */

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
    if (g_dir == DIR_STOP || g_step_interval_ms == 0U) {
        return;
    }

    if ((int32_t)(now - g_next_step_ms) < 0) {
        return;
    }

    g_next_step_ms += g_step_interval_ms;
    if ((int32_t)(now - g_next_step_ms) > 0) {
        g_next_step_ms = now + g_step_interval_ms;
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
