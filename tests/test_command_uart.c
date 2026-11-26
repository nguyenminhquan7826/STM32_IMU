#include "communication.h"
#include "encoder.h"
#include "imu.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
UART_HandleTypeDef huart2 = {.Instance=USART2};
PID_Handle_t pid;
int steerAngle = 75, motorSpeed;
extern uint8_t rx_byte;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
static jmp_buf done;
static uint32_t now;
static const char *input;
static size_t offset;
static int pending;
static char replies[4096];
static size_t used;
static uint32_t limit = 100;
static int inject_overflow, fail_rearm;
static size_t error_offset;
static unsigned abort_count;
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u) {
  abort_count++; u->ErrorCode=0; return HAL_OK;
}
uint32_t HAL_GetTick(void) { return now; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u, uint8_t *p,
                                      uint16_t n) {
  (void)u;
  (void)p;
  assert(n == 1);
  if (fail_rearm) { fail_rearm=0; return HAL_ERROR; }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *u, uint8_t *p,
                                       uint16_t n) {
  (void)u;
  assert(used + n < sizeof(replies));
  memcpy(replies + used, p, n);
  used += n;
  replies[used] = 0;
  pending = 1;
  return HAL_OK;
}
uint8_t Encoder_GetLatest(Encoder_Data_t *s, uint32_t a) {
  (void)a;
  memset(s, 0, sizeof(*s));
  return 0;
}
uint8_t IMU_GetLatest(BNO055_Data_t *s, uint32_t a) {
  (void)a;
  memset(s, 0, sizeof(*s));
  return 0;
}
int32_t osDelay(uint32_t ms) {
  now += ms;
  if (pending) {
    pending = 0;
    HAL_UART_TxCpltCallback(&huart2);
  }
  if (now > limit)
    longjmp(done, 1);
  if (inject_overflow) {
    unsigned i;
    inject_overflow = 0;
    for (i = 0; i < 200; i++) {
      rx_byte = 'X';
      HAL_UART_RxCpltCallback(&huart2);
    }
    return 0;
  }
  if (error_offset && offset == error_offset) {
    error_offset = 0;
    huart2.ErrorCode = HAL_UART_ERROR_ORE;
    /* HAL can invoke completion on the erroneous byte before error callback. */
    rx_byte = 'X';
    HAL_UART_RxCpltCallback(&huart2);
    HAL_UART_ErrorCallback(&huart2);
  }
  /* One byte per task iteration exercises split commands and CRLF. */
  if (input[offset]) {
    rx_byte = (uint8_t)input[offset++];
    HAL_UART_RxCpltCallback(&huart2);
  }
  return 0;
}
static void frame(char *s, size_t n, const char *p) {
  snprintf(s, n, "%s,%04X\r\n", p, Command_CRC(p, strlen(p)));
}
int main(void) {
  char arm[96], run[96], stream[512];
  frame(arm, sizeof(arm), "CTL,1,1,ARM,0,75");
  frame(run, sizeof(run), "CTL,1,2,RUN,0.1,90");
  snprintf(stream, sizeof(stream), "%s%s", arm, run);
  input = stream;
  if (setjmp(done) == 0)
    Communication_Task(NULL);
  assert(g_command_guard.armed && g_command_guard.sequence == 2 &&
         g_command_guard.speed > .09f);
  assert(strstr(replies, "ACK,1,1,1,0,") && strstr(replies, "ACK,1,2,1,0,"));
  assert(pid.setpoint == 0);
  /* An oversized line containing a valid ARM suffix must not arm. */
  memset(stream, 'X', 140);
  snprintf(stream + 140, sizeof(stream) - 140, "%s%s", arm, run);
  now = 0;
  offset = 0;
  used = 0;
  pending = 0;
  limit = (uint32_t)strlen(stream) + 30U;
  if (setjmp(done) == 0)
    Communication_Task(NULL);
  assert(!g_command_guard.armed && g_command_guard.sequence == 0);
  /* A full RX ring loses framing: ignore through newline, then accept a
     complete subsequent command. No suffix recovery within a damaged line. */
  snprintf(stream, sizeof(stream), "%s%s%s", arm, arm, run);
  now = 0;
  offset = 0;
  used = 0;
  pending = 0;
  limit = (uint32_t)strlen(stream) + 30U;
  inject_overflow = 1;
  if (setjmp(done) == 0)
    Communication_Task(NULL);
  assert(g_command_guard.armed && g_command_guard.sequence == 2);
  /* Failed startup receive must recover, resynchronize on newline, and ACK STOP. */
  snprintf(stream, sizeof(stream), "\r\nCTL,1,0,STOP,0.000000,75,BAE9\r\n");
  now=0; offset=0; used=0; pending=0; limit=100; fail_rearm=1;
  uint32_t prior_fail=g_uart_rx_rearm_fail_count, prior_recovery=g_uart_rx_recovery_count;
  if (setjmp(done)==0) Communication_Task(NULL);
  assert(!g_command_guard.armed && strstr(replies,"ACK,1,0,0,0,"));
  assert(g_uart_rx_rearm_fail_count==prior_fail+1);
  assert(g_uart_rx_recovery_count==prior_recovery+1 && g_uart_rx_ready);
  /* ORE after an accepted ARM: discard damaged RUN, disarm, and accept STOP.
     Subsequent RUN without a fresh ARM must still be rejected. */
  snprintf(stream, sizeof(stream), "%s%s%sCTL,1,0,STOP,0.000000,75,BAE9\r\n",arm,run,run);
  now=0; offset=0; used=0; pending=0; limit=(uint32_t)strlen(stream)+30U;
  error_offset=strlen(arm)+5;
  uint32_t prior_error=g_uart_rx_error_count;
  prior_recovery=g_uart_rx_recovery_count;
  if (setjmp(done)==0) Communication_Task(NULL);
  assert(g_uart_rx_error_count==prior_error+1 && g_uart_rx_last_error==HAL_UART_ERROR_ORE);
  assert(g_uart_rx_recovery_count==prior_recovery+1 && abort_count>0);
  assert(!g_command_guard.armed && g_command_guard.speed==0);
  assert(strstr(replies,"ACK,1,1,1,0,") && strstr(replies,"ACK,1,2,0,3,"));
  assert(!strstr(replies,"ACK,1,2,1,0,") && strstr(replies,"ACK,1,0,0,0,"));
  puts("Actual UART framing, overflow, RX rearm and ORE recovery PASS");
}
