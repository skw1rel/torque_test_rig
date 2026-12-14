
#include "PID_control.h"
#include "bldc_commands.h"
#include <stdint.h>
#include <stdio.h>


#define UART_BUFFER_SIZE 50
#define UART_PLOT_CH     4

extern uint8_t rx_char;
extern volatile float position_command;
extern volatile float target_speed;
extern volatile int8_t brake_flag;
extern volatile float brake_pwm;
extern volatile int8_t magtrol_flag;

void uart_print(int32_t val1, int32_t val2);
void uart_print_float(float val);
void uart_process_command(void);
void uart_plot_register(uint8_t ch, volatile float *src, float scale);
void uart_plot_send(void);
