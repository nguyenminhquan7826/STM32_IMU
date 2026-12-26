# STM32 timing and TEL2 verification

The speed020 image uses HSI 16 MHz nominal, PLL M=8 N=84 P=2,
APB1 at 42 MHz and TIM4 at 84 MHz. PSC=83 and ARR=999 generate
a nominal 1 ms HAL tick. The boot check runs before PWM starts.
If it fails, inspect g_clock_config_latest in the debugger. A passing
check validates register settings only. Clock accuracy requires an
independent reference.

## Host regression

    python3 tests/run_host_checks.py
    python3 tests/test_tel2_clock.py

## Existing Pi logs

    python3 tools/audit_tel2_clock.py /path/to/run_A /path/to/run_B

Supply extracted directories with rx.log and tracking_states.csv.
The script verifies TEL2 CRC and joins accepted packets by sequence,
encoder time and IMU time. A gap in this sequence fails the audit.
Use a continuous run under one hour. IMU time stays at read completion
for Pi compatibility. Freshness includes the complete I2C transaction.

## Stationary reference measurement

Disconnect motor and servo power, keep logic power, secure the vehicle
and close hardware_runner and all other UART clients. Use the existing
Pi Python environment with pyserial installed. Opening a serial port may
toggle DTR. Wait for stable telemetry. The script sends no commands.

    python3 tools/audit_tel2_clock.py --bench /dev/ttyACM0 --seconds 120

Repeat before and after warm-up. Record the debugger snapshot and verify
the actual clock independently with a calibrated frequency counter or
scope. TIM2 when running is nominally 50 Hz with PSC 83 and ARR 19999.
Check the Pi reference too. A slope of 0.981 means the MCU counts
approximately 1.94 percent more milliseconds per host second. The
on-board timers share a source, so agreement cannot isolate HSI drift.

Keep VEHICLE_HSI_TRIM at its HAL default (16) unless a board-specific
trim has been independently established. It is a compile-time integer
code, not a scale factor. Do not apply the fitted ratio to wheel distance,
yaw, PWM, or watchdog constants. A change to HSI affects the entire board.
Rebuild Bosch_update cleanly in CubeIDE. Before restoring actuator power,
verify the oscillator, UART, STOP/ACK, watchdog, PWM periods and pulse
widths with independent equipment. Keep the prior image for rollback.
