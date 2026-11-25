/*
 * uart.h
 *
 *  Created on: 21 Oct 2026
 *      Author: kw1
 */

#ifndef INC_UART_H_
#define INC_UART_H_

#include "main.h"
#include "config.h"
#include "stm32g4xx_hal.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>

#define UART_PLOT_CH 4

extern volatile uint8_t command_index;
extern uint8_t rx_char;
extern volatile char command_buffer[UART_BUFFER_SIZE];
extern volatile int command_flag;
extern volatile float position_command;

void process_command(char *command);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
void uart_print(int32_t val1, int32_t val2);
void uart_print_float(float val);
void uart_process_command(void);


void uart_plot_register(uint8_t ch, volatile float *src, float scale);
void uart_plot_send(void);

#endif /* INC_UART_H_ */
