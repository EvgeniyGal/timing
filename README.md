# STM32F401CCU6 — Interrupt Priority Study

Learn **NVIC preemption** with two EXTI button IRQs and two LEDs.

## Wiring

| Signal        | Pin  | Connection                                      |
|---------------|------|-------------------------------------------------|
| Button LO     | PB4  | Button to **GND**, internal pull-up enabled     |
| Button HI     | PB5  | Button to **GND**, internal pull-up enabled     |
| Green LED     | PA12 | LED (+ resistor) to GND, pin drives anode       |
| Red LED       | PA15 | LED (+ resistor) to GND, pin drives anode       |

Use ~220–1 kΩ series resistors with the LEDs.

> **Note:** PA15 (JTDI) and PB4 (NJTRST) are JTAG pins after reset. Firmware
> reconfigures them as GPIO; **SWD** (PA13/PA14) still works for debug/upload.

## Behavior

| State              | Trigger                         | LEDs                         |
|--------------------|---------------------------------|------------------------------|
| Idle               | —                               | Both blink **5 Hz**          |
| Low-priority prog  | Press PB4 → `EXTI4`             | Green blinks **3 Hz** for **5 s** |
| High-priority prog | Press PB5 → `EXTI9_5`           | Red blinks **10 Hz** for **3 s**  |

### Nesting experiment

1. Press **PB4** — green starts the 5 s / 3 Hz sequence (runs *inside* the ISR).
2. While green is still blinking, press **PB5**.
3. Red should take over immediately (3 s / 10 Hz), then green **resumes**.

That works because NVIC priorities are:

| IRQ         | Pin | Preemption priority | Meaning        |
|-------------|-----|---------------------|----------------|
| `EXTI9_5`   | PB5 | **1**               | Higher priority |
| `EXTI4`     | PB4 | **2**               | Lower priority  |

(Lower number = higher priority on Cortex-M.)

Delays inside ISRs use the **DWT cycle counter** (busy-wait), so timing does not
depend on SysTick and higher-priority IRQs can still preempt the wait loop.

## Build & flash (PlatformIO)

```bash
pio run -t upload
```

Needs ST-Link (or change `upload_protocol` in `platformio.ini` to `dfu` for
USB DFU on Black Pill).

## Project layout

```
platformio.ini
src/main.c      ← all application + EXTI handlers
README.md
```
