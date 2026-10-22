/*
 * uart.c
 *
 *  Created on: 21 Oct 2026
 *      Author: kw1
 */


#include "uart.h"
//#include "config.h"

//#define UART_BUFFER_SIZE 50
extern UART_HandleTypeDef huart2;

// Variable definitions
uint8_t rx_char = 0;
volatile char command_buffer[UART_BUFFER_SIZE];
volatile uint8_t command_index = 0;
volatile int command_flag = 0;

// UART callback function, form string using command sent using UART
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (rx_char == '\r' || rx_char == '\n')
    {
        command_buffer[command_index] = '\0'; // new string based on message sent

        command_flag = 1; // raise flag to say command has been sent (interrupt)

        command_index = 0;
    }
    else
    {
        if (command_index < UART_BUFFER_SIZE - 1)
        {
            command_buffer[command_index++] = rx_char;
        }
    }

    HAL_UART_Receive_IT(huart, &rx_char, 1);
}

// transmit random variable over uart
void uart_print(int32_t val)
{
    char buf[32];
    int len = sprintf(buf, "%ld\r\n", (long)val);
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, HAL_MAX_DELAY);
}

void uart_print_float(float val)
{
    char buf[32];
    val = val*1000;
    val = (uint32_t)val;
    int len = sprintf(buf, "%ld\r\n", (long)val);
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, HAL_MAX_DELAY);
}
