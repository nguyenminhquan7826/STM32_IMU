# Test-only branch -- never use for vehicle driving

Base production commit 6b4035e5100796f98f9acadb92d846d52e9976c4.
Physically disconnect motor AND servo power, secure the vehicle, logic/IMU
only. In CubeIDE Debug configuration add NMPC_OVERSPEED_TEST_BUILD=1 to
MCU GCC Compiler > Preprocessor defined symbols. Clean build, flash and run.
The macro gates both automatic injection and a neutral-only command check.
The production branch is unchanged; do not merge this test branch.

Encoder task passes an artificial 0.16 m/s only into the existing measured
speed guard after 1000 MCU ms continuously armed at neutral and zero
encoder movement. Does not alter real encoder speed/ticks/telemetry,
PID gains, watchdog or latch implementation. One injection per boot.
Inspect g_overspeed_test_injected=1, g_overspeed_test_guard_input=0.16,
g_overspeed_test_injection_ms, g_command_guard.speed_fault_latched=1,
g_command_guard.speed_faults=1, g_command_guard.armed=0, motorSpeed=0.
Use Pi existing hardware_watchdog_check --confirm-disconnected
--overspeed-check. Ignore its manual-turn prompt; do NOT turn wheels.
Expect RUN reject reason2 and later ARM reject reason2 after STOP,
PASS_OVERSPEED_LATCH. The real speed observation should remain zero.
Verify injected flag through debugger without breakpoints if possible.
This checks on-target logic, not physical encoder overspeed or electrical
PWM cutoff time; no motion is intended.

Host regressions: python3 tests/run_host_checks.py (14 groups).
After test, keep power disconnected, checkout sensor-config-diagnostics,
remove macro from Debug/Release settings, clean rebuild and flash original
production firmware. Verify no g_overspeed_test_* symbols in production ELF
with arm-none-eabi-nm (no matches), and run existing neutral watchdog check.
Never drive with test image. No physical drive release follows from this
test alone.
