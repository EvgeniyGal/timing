# STM32F401CCU6 — Timing + EXTI nesting + stepper

Combines the **interrupt priority** LED lesson with **non-blocking timing** for
idle blink / motor steps.

## Wiring

| Signal        | Pin  | Connection                          |
|---------------|------|-------------------------------------|
| Button LO     | PB4  | To **GND**, internal pull-up        |
| Button HI     | PB5  | To **GND**, internal pull-up        |
| Green LED     | PA12 | LED (+ resistor) to GND             |
| Red LED       | PA15 | LED (+ resistor) to GND             |
| Stepper IN1–4 | PA7–PA4 | Driver IN1..IN4                  |

## LED / interruption (restored)

| State | Trigger | LEDs |
|-------|---------|------|
| Idle | — | Both blink **5 Hz** (`HAL_GetTick` in main) |
| Low-priority | PB4 → `EXTI4` | Green **~3 Hz** for **5 s** (inside ISR) |
| High-priority | PB5 → `EXTI9_5` | Red **10 Hz** for **3 s** (inside ISR) |

Press PB5 while PB4’s routine runs — red preempts, then green resumes (NVIC
priorities 1 vs 2). ISR waits use the **DWT** cycle counter so preemption works.

## Motor — 28BYJ-48 (held buttons, DWT timing)

Half-step drive (8-phase), **4096** steps per output revolution (64× gearbox).

Typical datasheet limits: rated **~100 pps**, pull-in **>500 pps**, pull-out **>900 pps**.

| Buttons held | Direction | Rate | ≈ RPM |
|--------------|-----------|------|-------|
| Green | Left | **100 pps** (rated) | ~1.5 |
| Red | Right | **500 pps** (pull-in) | ~7.3 |
| Both | Left | **300 pps** | ~4.4 |
| Neither | Stop | — | — |

`RPM ≈ pps × 60 / 4096`. Motor stepping also runs inside ISR `busy_delay_ms`.

## Build & flash

```bash
pio run -t upload
```
