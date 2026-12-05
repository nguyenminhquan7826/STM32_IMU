#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "pid.h"
#include "command_guard.h"

#include <stdint.h>

extern volatile CommandGuard g_command_guard;
void Control_GetCommand(CommandGuard *output);
void Control_Stop(uint8_t reason);
/* Atomic measured-speed interlock; returns nonzero when speed fault latched. */
int Control_CheckMeasuredSpeed(float measured_mps);
void Control_ActuatorStep(void);

/* Pi -> STM32 command receiver. */
void Communication_Task(void const *argument);
void Parse_Command(char *rx_buffer);

/* Non-blocking USART2 transmitter. Call from task context only. */
void UART_Send_IT(const char *message);


/* UART diagnostics for STM32CubeIDE Live Expressions. */
extern volatile uint32_t g_uart_tx_drop_count;
extern volatile uint32_t g_uart_tx_truncate_count;
extern volatile uint32_t g_uart_rx_byte_count;
extern volatile uint32_t g_uart_rx_line_count;
extern volatile uint32_t g_uart_rx_error_count;
extern volatile uint32_t g_uart_rx_last_error;
extern volatile uint32_t g_uart_rx_rearm_fail_count;
extern volatile uint32_t g_uart_rx_recovery_count;
extern volatile uint32_t g_uart_rx_overflow_count;
extern volatile uint32_t g_uart_rx_ready;
extern volatile uint32_t g_command_parse_count;
extern volatile uint32_t g_ack_queued_count;
extern volatile uint32_t g_ack_tx_count;

#ifdef __cplusplus
}
#endif

#endif /* COMMUNICATION_H */
