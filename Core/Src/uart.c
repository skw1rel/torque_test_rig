/*
 * uart.c
 */

#include "uart.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include "tim.h"                // htim8 (brake)
#include "bldc_commands.h"      // bldc_start, bldc_stop, nema17
#include "encoder_abz.h"        // AM4096Q, pll
#include "StepDir_commands.h"
// #include "pid.h"             // whichever header defines PID

extern UART_HandleTypeDef huart2;
extern PID pid_vd, pid_vq, pid_speed;
extern volatile float target_speed;      // defined in main.c
extern volatile int   foc_flag;          // defined in main.c

/* variables */
uint8_t rx_char = 0;
volatile char command_buffer[UART_BUFFER_SIZE];
volatile uint8_t command_index = 0;
volatile int command_flag = 0;

volatile float position_command = 0.0f;

static volatile float *plot_src[UART_PLOT_CH];
static float           plot_scale[UART_PLOT_CH];

volatile float target_speed = 1.0f;
volatile int8_t brake_flag = 0;
volatile float brake_pwm = 0;
volatile int8_t magtrol_flag = 0;

/* ---------- receive: build a line, raise a flag on CR or LF ---------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (rx_char == '\r' || rx_char == '\n')
    {
        command_buffer[command_index] = '\0';
        command_flag = 1;
        command_index = 0;
    }
    else if (command_index < UART_BUFFER_SIZE - 1)
    {
        command_buffer[command_index++] = rx_char;
    }

    HAL_UART_Receive_IT(huart, &rx_char, 1);
}

/* commands to transmit an input */
void uart_print(int32_t val1, int32_t val2)
{
    char buf[32];
    int len = sprintf(buf, "%ld\r\n", (long)val1);
//    int len = sprintf(buf, "%ld,%ld\r\n", (long)val1, (long)val2);
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 10);
}

void uart_print_float(float val)
{
    char buf[32];
    int len = sprintf(buf, "%ld\r\n", (long)(int32_t)(val * 1000.0f));   // signed cast
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 10);
}

static void uart_puts(const char *s)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)s, strlen(s), 20);
}

/* uart plotting */
void uart_plot_register(uint8_t ch, volatile float *src, float scale)
{
    if (ch < UART_PLOT_CH) {
        plot_src[ch]   = src;
        plot_scale[ch] = scale;
    }
}

void uart_plot_send(void)
{
    char buf[64];
    int len = 0;

    for (uint8_t i = 0; i < UART_PLOT_CH; i++) {
        if (plot_src[i] == NULL) continue;
        int32_t v = (int32_t)(*plot_src[i] * plot_scale[i]);
        int n = snprintf(buf + len, sizeof(buf) - len, "%s%ld", (len > 0) ? "," : "", (long)v);
        if (n < 0 || n >= (int)(sizeof(buf) - len)) return;
        len += n;
    }
    if (len == 0) return;

    buf[len++] = '\r';
    buf[len++] = '\n';
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 10);
}

/* extra helpful commands */
static void speed_pid_set(char which, float v)
{
    if      (which == 'p') pid_speed.Kp = v;
    else if (which == 'i') { pid_speed.Ki = v; pid_speed.integral = 0.0f; }   // I term = Ki * integral
    else                   pid_speed.Kd = v;
}

static void pid_clear(PID *p)
{
    p->integral = 0.0f;
    p->prev_error = 0.0f;
}

// brake PWM duty in percent on TIM8 CH1 (change the channel to match your wiring)
static void set_brake(float pct)
{
    if (pct < 0.0f)   pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim8);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, (uint32_t)(pct * 0.01f * (float)(arr + 1)));
}

/* command parser */
static void handle_command(char *line)
{
    char *sv;
    char *cmd = strtok_r(line, " \t", &sv);
    if (cmd == NULL) return;
    char *a1 = strtok_r(NULL, " \t", &sv);
    char msg[56];

    if (strcmp(cmd, "stop") == 0) {
        bldc_stop(&nema17);
        uart_puts("stopped\r\n");
    }
    else if (strcmp(cmd, "start") == 0) {
        bldc_start(&nema17);
        uart_puts("started\r\n");
    }
    else if (strcmp(cmd, "speed") == 0 && a1) {
        target_speed = strtof(a1, NULL);
        snprintf(msg, sizeof(msg), "speed = %ld (rad/s)\r\n", (long)(target_speed));
        uart_puts(msg);
    }
    else if (strcmp(cmd, "pos") == 0 && a1) {
        position_command = strtof(a1, NULL);
        uart_puts("OK pos\r\n");
    }
    else if (strcmp(cmd, "kp") == 0 || strcmp(cmd, "ki") == 0 || strcmp(cmd, "kd") == 0) {
        if (a1 == NULL) { uart_puts("ERR need a value\r\n"); return; }
        float v = strtof(a1, NULL);
        speed_pid_set(cmd[1], v);
        snprintf(msg, sizeof(msg), "%s = %ld (x1000)\r\n", cmd, (long)(v * 1000.0f));
        uart_puts(msg);
    }
    else if (strcmp(cmd, "show") == 0) {
        snprintf(msg, sizeof(msg), "kp=%ld ki=%ld kd=%ld (x1000) \r\n",
                 (long)(pid_speed.Kp * 1000), (long)(pid_speed.Ki * 1000), (long)(pid_speed.Kd * 1000));
        uart_puts(msg);
    }
    else if (strcmp(cmd, "brake") == 0 && a1) {
        brake_pwm = strtof(a1, NULL);
        if (brake_pwm < 0){
        	brake_pwm = 0;
        }
        else if (brake_pwm > 100){
        	brake_pwm = 99;
        }
        brake_flag = 1;
        snprintf(msg, sizeof(msg), "brake_pwm = %ld (x100)\r\n", (long)(brake_pwm * 100.0f));
        uart_puts(msg);
    }
    else if (strcmp(cmd, "magtrol") == 0 && a1) {
        if (strcmp(a1, "on") == 0) {
            magtrol_flag = 1;
            uart_puts("magtrol on\r\n");
        }
        else if (strcmp(a1, "off") == 0) {
            magtrol_flag = 0;
            uart_puts("magtrol off\r\n");
        }
        else {
            uart_puts("ERROR magtrol start/stop \r\n");
        }
    }
    else if (strcmp(cmd,"stepdir") == 0 && a1){
    	if (strcmp(a1, "start") == 0){
    		StepDir_start(&DRV8849);
            uart_puts("step/dir started \r\n");
    	}
    	else if (strcmp(a1, "stop") == 0){
    		StepDir_stop(&DRV8849);
            uart_puts("step/dir stopped \r\n");
    	}
    	else{
    		float arr_received = strtof(a1, NULL);
    		StepDir_speed(&DRV8849, (uint32_t)arr_received);
            snprintf(msg, sizeof(msg), "arr = %ld \r\n", (long)arr_received);
            uart_puts(msg);
    	}
    }
    else if (strcmp(cmd, "help") == 0) {
        uart_puts("command  	   ||  explanation \r\n");
        uart_puts("start    	   ||  start motor \r\n");
        uart_puts("stop     	   ||  stop motor \r\n");
        uart_puts("speed x  	   ||  set motor speed (rad/s) \r\n");
        uart_puts("kx y     	   ||  sets kp/ki/kd to y \r\n");
        uart_puts("show      	   ||  shows values kp/ki/kd \r\n");
        uart_puts("brake x		   ||  sets braking torque (0-100) \r\n");
        uart_puts("magtrol on/off  ||  magtrol readings at 50ms increments \r\n");

    }
    else {
        uart_puts("ERR unknown\r\n");
    }
}

void uart_process_command(void)
{
    if (!command_flag) return;

    char local[UART_BUFFER_SIZE];
    __disable_irq();
    strncpy(local, (const char *)command_buffer, UART_BUFFER_SIZE);
    command_flag = 0;
    __enable_irq();
    local[UART_BUFFER_SIZE - 1] = '\0';

    for (char *p = local; *p; p++) *p = (char)tolower((unsigned char)*p);

    // "kp 1, ki 2.4, kd 0" runs as three separate commands
    char *sv;
    for (char *c = strtok_r(local, ",;", &sv); c != NULL; c = strtok_r(NULL, ",;", &sv)) {
        handle_command(c);
    }
}
