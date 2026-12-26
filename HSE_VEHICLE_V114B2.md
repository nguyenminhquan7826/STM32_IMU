# V11.4B.2 — vehicle firmware with 8 MHz HSE bypass

Base: experimental-speed020 @ 888d1b1a38e14a8a8c579e004fd480dc7b75d96f.
Independent HSE bench B.1 @ 13ffb6d753c870141177c6e638f51246ea12dfd0;
bench is not merged into vehicle firmware.

## Clock and control contract

- HSE bypass 8 MHz (Nucleo ST-LINK MCO), PLL M=4 N=84 P=2 Q=4.
- HCLK 84 MHz, APB1 42 MHz, APB2 84 MHz, timer clock 84 MHz.
- HAL tick TIM4 PSC=83 ARR=999 (1 ms); RTOS clock remains SystemCoreClock.
- TIM1 motor PWM PSC=0 ARR=8399 (10 kHz). TIM2 servo PWM PSC=83
  ARR=19999 (50 Hz, 1 us per compare count). No angle, PID or motor
  calibration changes. Encoder, IMU, telemetry, protocol and safety
  command logic are untouched.
- HSE_VALUE=8 MHz in both HAL and CMSIS system configuration.
- HSI remains on for boot/fault only. Before PWM start, clock readback
  must confirm PLL/HSE/CSS, 84 MHz, bus dividers and TIM4 1 ms tick.
- PA4/PA5 motor enables are kept low at boot. Existing actuator task
  enables them after initialization. On startup error or NMI, force
  motor enables and all three PWM GPIO outputs low; CSS NMI clears its
  pending flag and fail-stops, no automatic continuation on a bad clock.
  This is a software mechanism, not an independently validated hardware
  interlock. Servo loss of PWM is not a command to return to center.
- The existing Bosch.ioc is intentionally NOT regenerated or edited:
  it already differs from the compiled vehicle C sources in timer and
  UART settings. Do not run CubeMX Generate Code. Build the existing
  STM32CubeIDE project from C sources. The IOC does not describe the
  new HSE configuration and needs a separate regeneration audit.

## Verification and bench acceptance

Host tests (fake HAL/RTOS; no device or full ARM build):
```
python3 tests/run_host_checks.py
python3 tests/test_tel2_clock.py
```
12 host test groups and 9 Python tests pass. Clock tests include rejection
of missing HSE ready/bypass/CSS/PLL flags, wrong PLLM/Q, HSI source,
wrong SystemCoreClock and timer config. They do not exercise a real CSS
fault or electrical output shutdown.

1. Disconnect motor and servo power (and commands from Pi); flash via
   CubeIDE after Project Clean + Build. Confirm debugger returns to normal
   RTOS operation and inspect g_clock_config_latest if necessary.
2. On Pi with pyserial, stop the deployment process; capture 120 s then
   300 s with the existing startup-aware audit. Do not transmit commands.
```sh
STAMP=$(date +%Y%m%d_%H%M%S)
python3 tools/audit_v114a1.py --bench /dev/ttyACM0 120 "clock_V114B2_${STAMP}.jsonl" 2>&1 | tee "clock_V114B2_${STAMP}.txt"
```
3. Repeat for 300 s and after a complete power cycle of MCU + ST-LINK.
   Preserve all raw logs, even if the original diagnostic prints DEGRADED
   due to stale buffered frames at initial port open. Review post-lock
   separately; a partial capture tail may also affect the exit code.
4. Proposed stationary target: absolute MCU-versus-Pi drift <=100 ppm
   (0.01%), zero post-lock CRC errors or sequence gaps, no fusion faults
   and no UART TX drops after lock; encoder dt nominal 10 ms.
   These are bench targets, not a certification or absolute calibration.
5. Only after bench acceptance, reconnect actuators with wheels lifted
   and verify STOP, steering center/limits, and low-speed response.
   Keep physical power cutoff available. No moving test until verified.

Rollback: reflash the last known-good experimental-speed020 build;
no Pi protocol migration is required.
