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

## V11.4A: loss-aware stationary capture (no firmware flash)

Keep actuator power disconnected and all other UART clients closed, as
above. This is opt-in; the original strict audit remains unchanged.

    python3 tests/test_tel2_clock.py
    python3 tools/audit_tel2_clock.py --bench /dev/ttyACM0 --seconds 120 --diagnostic --raw-capture clock_1.jsonl
    python3 tools/audit_tel2_clock.py --replay clock_1.jsonl

Choose a new capture filename for every measurement. JSONL records contain
exact read bytes (hex), including incomplete reads, and the host monotonic
raw timestamp at read completion. No control commands are transmitted.
Closing/opening the port may affect modem control lines; this is not a
live-vehicle diagnostic. Both live and replay modes enforce zero PWM,
zero encoder delta and zero reported speed.

Exit 0 means CLEAN_CAPTURE (not a clock-accuracy or vehicle safety PASS);
exit 2 means DEGRADED, including insufficient clock data. Exceptions still
fail the audit. A degraded capture can contain usable clock estimates.
Forward sequence gaps are counted, and clock regression can span them
because it uses actual MCU timestamps, not assumed packet periods.
Duplicates are skipped. Backward/implausible sequence changes and
non-increasing timestamps split the fit; discontinuities suggest a reboot
or reordering but do not prove either. Natural uint32 wraps are supported.
Each fitted segment needs at least 250 samples and 10 seconds. The loss
percentage is an observed sequence-gap estimate, not an end-to-end loss
rate across resets, startup, or capture boundaries.

The reader counts CRC-invalid and malformed TEL2 candidates separately.
Lines with unrecognizable prefixes are counted as other_lines; CRC errors
cannot account for every corrupted wire record. Packet gaps are receiver
read-completion intervals, not physical UART timing; the 80 ms flag is
diagnostic, not a watchdog change. Startup delay is relative to the first
read timestamp. Trailing silence is relative to the final read timestamp.
UARTDIAG CRC and cumulative MCU TX drop counters are reported when available;
the delta spans consecutive valid diagnostic samples, not necessarily the
entire capture. The counter includes all TX messages, not only TEL2, and
does not identify the exact lost record. A zero delta does not prove a
healthy physical link. Use raw JSONL plus the terminal report for follow-up.
