# V11.4B.0 – STM32F411RE HSE presence probe (bench image only)

This branch is intentionally NOT a vehicle firmware. It holds the current
vehicle's enable, motor PWM and servo GPIOs low, initializes USART2 only
(after the existing 84 MHz HSI PLL timebase), and never starts the control
scheduler, PWM, or UART command receiver. Physically disconnect motor and
servo power and secure the vehicle before flashing or power cycling. Do not
reconnect actuator power with this image. Keep the previous known-good
vehicle image/commit for rollback. Do not merge this branch into the driving
branch.

ST UM1724 section 7.9.1: MB1136 C-01 defaults to no HSE input; C-02 and
higher default to the ST-LINK 8 MHz MCO route (if unchanged). Check the actual
board sticker. No soldering is requested in this test.
https://www.st.com/resource/en/user_manual/um1724-stm32-nucleo64-boards-mb1136-stmicroelectronics.pdf

RM0383: HSEBYP is set while HSE is off. The probe checks for HSI PLL system
clock, enables HSE bypass, waits for HSERDY with 100 MCU ms timeout plus an
independent finite polling bound, and leaves HSE on if ready, otherwise
turns HSE off. SYSCLK/PLL parameters and the clock tree remain unchanged.
No measurement of actual HSE frequency is made. HSERDY is a readiness
flag, not a frequency counter.
https://www.st.com/resource/en/reference_manual/rm0383-stm32f411xce-advanced-armbased-32bit-mcus-stmicroelectronics.pdf

## Build / flash
Checkout experimental-speed020-hse-probe-v114b0 into a separate clone.
Import Bosch_update as the existing STM32CubeIDE project, clean and build
the STM32F411RE target without regenerating the .ioc or changing clock
settings. Flash via ST-LINK. If the project fails to build, do not flash
a stale binary; report the build error. Do not launch nmpc_rl.
Host module tests do not substitute for an ARM build or board test.

## Read-only Pi test
Close other serial clients. Use the established venv and run:

    timeout 20s python3 -u -m serial.tools.miniterm /dev/ttyACM0 115200 --raw

Alternatively use the read-only tools/read_hse_probe.py script (no writes).
The image prints HSEPROBE once per approximately 1 second. Fields:
- status: 0 tick timeout, 1 ready, 2 unsafe/unexpected precondition, 3 finite polling bound.
- ready, bypass: live RCC flags; ready=1 and bypass=1 expected for a successful probe.
- sysclk_src=2 means PLL, pll_hse=0 means HSI PLL. nominal_hclk=84000000
  and tick_ok=1 are configuration checks, not actual measured frequencies.
- cr/cfgr/pll and tick_ms are register/timestamp evidence.
- probe_only=1 identifies this non-driving image.

Reset the MCU once with ST-LINK powered and run again. Capture outputs on
the Pi with the exact vehicle logic-power configuration. Report the results
from both starts. If status != 1 or ready drops, do not switch to HSE.
Do not use audit_v114a1.py on this image: it has no TEL2 frames. Only the
normal vehicle firmware produces TEL2.

## Rollback
Reflash the previously verified vehicle image from experimental-speed020
before restoring actuator power. Recheck STOP/ACK, steering centre and PWM
with the actuator power disconnected. There is no automatic switch or
fallback to vehicle operation.
