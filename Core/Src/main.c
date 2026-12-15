/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include "bldc_commands.h"
#include "config.h"
#include "current_sense.h"
#include "uart.h"
#include "encoder_abz.h"
#include "foc_control.h"
#include "magtrol.h"
#include "StepDir_commands.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//TIM_HandleTypeDef htim1;
//TIM_HandleTypeDef htim3;

//#define VREF_V            3.3f
//#define R_EQ_OHM          2495.0f   /* 4.99k || 4.99k */
//#define SENSE_RATIO_A     9200.0f   /* nominal, trim per channel */
//#define SENSE_RATIO_B     9200.0f
//#define SIGN              (-1.0f)   /* flip if the polarity reads backwards */
//#define N_OFFSET_SAMPLES  512U      /* about 25.6 ms at 20 kHz */
//#define AMPS_PER_COUNT(r) (SIGN * (VREF_V / 4095.0f) / R_EQ_OHM * (r))
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
  volatile int foc_flag;
  volatile uint32_t foc_overruns = 0;
  volatile float target_pos = 6.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_ADC3_Init();
  MX_TIM8_Init();
  MX_TIM20_Init();
  /* USER CODE BEGIN 2 */




  /* MAGTROL INIT */

  HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED);
  HAL_ADC_Start_DMA(&hadc3, (uint32_t *)&adc3_raw, 1);
  __HAL_DMA_DISABLE_IT(hadc3.DMA_Handle, DMA_IT_TC | DMA_IT_HT);
  HAL_Delay(6000);   // sensor outputs zero for ~5.5 s after power-up

  float sum = 0.0f;
  for (int i = 0; i < 200; i++) { sum += read_torque_nm(); HAL_Delay(5); }
  torque_offset = sum / 200.0f;

  /* MOSFET PWM INIT */

  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 0); //4250 = 50%




  /* ---- motor / driver init ---- */
//  bldc_init(&maxon, maxon_npp, maxon_inductance, maxon_phase_resistance, maxon_Vnominal, maxon_Imax,
//            &htim1, &htim3, TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3,
//            GPIOA, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7);
  bldc_init(&nema17, nema17_npp, nema17_inductance, nema17_phase_resistance, nema17_Vnominal, nema17_Imax,
            &htim1, &htim3, TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3,
            GPIOA, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7);

  StepDir_init(&DRV8849, &htim20, TIM_CHANNEL_1,
                    GPIOB, GPIO_PIN_1, GPIOB, GPIO_PIN_11);

  /* ---- ADC ---- */
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
  HAL_ADCEx_InjectedStart(&hadc1);
  HAL_ADCEx_InjectedStart_IT(&hadc2);

  /* ---- zero-current offset capture ---- */
  // all three legs at 50% BEFORE the bridge is enabled, so no coil sees any voltage
  uint32_t mid = (uint32_t)(nema17.arr * 0.5f);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, mid);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, mid);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, mid);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 8299);

  bldc_start(&nema17);                         // enables bridge, starts PWM and TIM3
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);   // starts the ADC trigger

  HAL_Delay(50);                              // let outputs and current settle

  // restart the averaging now that the real current is zero
  cs.acc_a = 0; cs.acc_b = 0; cs.acc_n = 0;
  cs.offset_done = 0;                         // set last
  current_sense_fault_check(&cs);             // waits for the offset, stops and errors on timeout

  /* ---- encoder ---- */
  encoder_init(&AM4096Q, &htim2, "AM4096Q");
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  encoder_start(&AM4096Q);

  /* ---- uart timing ---- */
  uint32_t last_uart_time = 0;
  HAL_UART_Receive_IT(&huart2, &rx_char, 1);

  /* ---- foc init ---- */
  ParkTransform_init(&pc);
//  LPF_init(&lp1, 0.2); //0.27
  LPF_init(&lp1, LP_alpha); //0.136 previously worked at 6 rad/s
  LPF_init(&lp2, LP_alpha);
  foc_bldc_init(&foc_nema17, FF_vd, FF_vq, FF_id, FF_iq);

  /* ---- align rotor to the d-axis and store the electrical offset ---- */
  foc_stepper_align(&nema17, &AM4096Q, &pc, nema17_Vnominal, Valign);

  /* ---- PIDs: init AFTER the alignment so the integrators start at zero ---- */

  // Kp = L*w, Ki = R*w (w = 1000 rad/s); clamps +/-2 V until sign and offset are verified
  PID_init(&pid_vd, kp_current, ki_current, kd_current, -(nema17_Vnominal * 0.5), (nema17_Vnominal * 0.5)); // 0.5 multiplier because we want half the supply voltage
  PID_init(&pid_vq, kp_current, ki_current, kd_current, -(nema17_Vnominal * 0.5), (nema17_Vnominal * 0.5)); // 0.5 multiplier because we want half the supply voltage
  PID_init(&pid_speed, kp_speed, ki_speed, kd_speed, -nema17_Imax, nema17_Imax);

  encoder_update(&AM4096Q); // update encoder essential for PLL initialisation
  encoder_pll_init(&AM4096Q, &pll); // sets up Phase Locked Loop for measured speed estimation
  foc_flag = 0; // interrupt flag initialisation for foc control function


  uint32_t last_speed_change = HAL_GetTick();
  uint8_t speed_index = 0;

//  uart_plot_register(0, &pc.Iq,                     1000.0f);  // measured Iq, mA
//  uart_plot_register(1, &target_Iq_cmd,             1000.0f);  // target Iq, mA
//  uart_plot_register(2, &AM4096Q.angular_velocity,   100.0f);  // speed, 0.01 rad/s
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  /* uart */
	  uart_process_command();


	  if (magtrol_flag) {
		  uint32_t current_time = HAL_GetTick(); // timer executes every x ms

		  if (current_time - last_uart_time >= uart_reading_sampling_period) {
			  last_uart_time = current_time;

	    	//encoder_update(&AM4096Q);

	    	//uart_print((uint32_t)(LPF_update(&lp1, pc.Iq * 10000)));
	    	//uart_print((int32_t)(LPF_update(&lp2, target_Iq_cmd*10000)), (uint32_t)(LPF_update(&lp1, pc.Iq * 10000)));
			  torque_nm = read_torque_nm() - torque_offset;
			  uart_print(torque_nm * 100000,0);
		  //uart_print((uint32_t)LPF_update(&lp1,AM4096Q.angular_velocity * 100),0);
	    	//uart_print_float(fabsf(cs.i_c));
	  	  }
	  }


	  if (brake_flag) {
		  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, tim8_arr * (brake_pwm / 100)); // change duty cycle based on uart command
		  brake_flag = 0;
	  }

	  /* control updates */
	  if (foc_flag){
	    	//foc_stepper(&foc_maxon, &maxon, &AM4096Q, &lp1, &pc, &cs, &pid_vd, &pid_vq, iq_target, nema17_Vnominal, dt_foc);
	    	stepper_speed_foc(target_speed, &pid_speed, &foc_nema17, &nema17, &AM4096Q, &lp1, &pc, &cs, &pid_vd, &pid_vq, nema17_Vnominal, dt_foc);
	    	//stepper_position_foc(target_pos, &pid_speed, &foc_maxon, &maxon, &AM4096Q, &lp1, &pc, &cs, &pid_vd, &pid_vq, nema17_Vnominal, dt_foc);

		 // stepper_position_foc(position_command, &pid_speed, &foc_nema17, &nema17, &AM4096Q, &lp1, &pc, &cs, &pid_vd, &pid_vq, nema17_Vnominal, dt_foc);
	    	foc_flag = 0;
	    }


    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3){
//    	bldc_update(&maxon);
    	if (foc_flag) foc_overruns++;
    	foc_flag = 1;
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
