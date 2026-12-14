# STM32F401CCU6 — Timing (non-blocking) + stepper

Learn **cooperative timing** with `HAL_GetTick()` instead of `HAL_Delay()`.
A 4-wire stepper is stepped on a schedule; buttons and LEDs share the same loop.

## Wiring

| Signal        | Pin  | Connection                                      |
|---------------|------|-------------------------------------------------|
| Green button  | PB4  | Button to **GND**, internal pull-up             |
| Red button    | PB5  | Button to **GND**, internal pull-up             |
| Green LED     | PA12 | LED (+ resistor) to GND                         |
| Red LED       | PA15 | LED (+ resistor) to GND                         |
| Stepper IN1   | PA7  | Driver IN1                                      |
| Stepper IN2   | PA6  | Driver IN2                                      |
| Stepper IN3   | PA5  | Driver IN3                                      |
| Stepper IN4   | PA4  | Driver IN4                                      |

> **Note:** PA15 / PB4 are JTAG pins after reset; firmware reassigns them as
> GPIO. **SWD** (PA13/PA14) still works.

## Behavior

| Buttons held     | Motor        | LEDs        |
|------------------|--------------|-------------|
| Green only       | Rotate left  | Green on    |
| Red only         | Rotate right | Red on      |
| Both             | Rotate left  | Green on    |
| Neither          | Stop         | Both off    |

Step rate: one half-step every **2 ms** (`STEP_INTERVAL_MS`).

## Timing idea

`SysTick` fires every 1 ms and `HAL_IncTick()` advances a free-running
millisecond counter (`HAL_GetTick()`).

The main loop never waits. It only asks “is it time yet?”:

1. **Buttons** — raw sample must stay unchanged for `DEBOUNCE_MS` before a
   direction change is accepted.
2. **Stepper** — when `now >= g_next_step_ms`, advance one phase and set the
   next deadline to `g_next_step_ms + STEP_INTERVAL_MS`.

That replaces `delay()`: CPU stays free to poll buttons while the motor turns.

## Build & flash

```bash
pio run -t upload
```

## Layout

```
platformio.ini
src/main.c
README.md
```
