# STM32_IMU
tích hợp đọc imu

## USART2 RX / STOP-ACK diagnostics (sensor-config-diagnostics)

Disconnect motor and servo power, retain logic power. Clean/build Bosch_update
in STM32CubeIDE and flash the newly built ELF. Do not use a previously compiled
binary. No changes to PID, motor/servo calibration, watchdog or CTL/ACK/TEL2 wire
formats. RX errors and FIFO overflow disarm the command guard; recovery aborts
RX only, clears hardware error flags and rearms interrupt reception in the
communication task. Discard the damaged line through the next newline. A
fresh ARM is required after a fault. Do not treat an ACK as proof of actuation.

The diagnostic branch emits UARTDIAG once per second while disarmed (CRC16
CCITT-FALSE). Disable with -DUART_RX_DIAGNOSTICS=0 in the compiler defines after
diagnosis. TEL2 is unchanged; existing Pi parsers may count UARTDIAG as an
unknown/invalid frame, so exclude these lines from sensor-only audit logs.

Fields in order:
`UARTDIAG,1,ms,rx_bytes,rx_lines,rx_errors,last_error,rearm_fail,recoveries,overflow,rx_ready,ctl_parsed,ack_queued,ack_tx_done,tx_drop,stop_generation,CRC`.
Counters are cumulative since boot. ACK queued is not ACK transmitted; tx_done
counts the HAL TX-completion callback, not receipt on Pi. Counters are also
visible individually as g_uart_rx_*, g_command_parse_count, g_ack_* in
STM32CubeIDE Live Expressions. If rx_bytes does not increase when Pi sends a
known STOP, inspect ST-LINK VCP / PA3 RX hardware and board connection.

Host regression (Linux/Pi with gcc): `python3 tests/run_host_checks.py`.
This compiles the firmware modules with fake HAL, including initial RX-arm
failure, overflow, and ORE during ARM/RUN. It does not validate the physical
UART or the ARM binary.

STOP-only Pi test (motor/servo power disconnected; close hardware_runner):
```sh
(
  exec 3<>/dev/ttyACM0
  flock -n 3 || exit 1
  stty 115200 raw -echo -crtscts <&3
  timeout 5s cat <&3 > ack_test.log &
  RX=$!
  sleep 1.2
  printf '\r\nCTL,1,0,STOP,0.000000,75,BAE9\r\n' >&3
  wait "$RX"
)
grep -aE '^(ACK|UARTDIAG),' ack_test.log
```
The initial blank line resynchronizes RX after a fault. Expected valid
`ACK,1,0,0,0,...` and increasing RX/CTL/ACK counters. Do not send ARM/RUN
until STOP/ACK is validated. No motor power until independent safety checks.
