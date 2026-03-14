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
#include "dac.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "ssd1306.h"
#include "pid_controller.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// https://sekigon-gonnoc.github.io/web-serial-plotter/
#define SERIAL_PLOTTER_REFRESH_RATE 5 // ms
#define OLED_REFRESH_RATE 250 // ms
#define UPDATE_OLED 1

#define SLAVE_TICKS_PER_SECOND 200000
#define TICKS_PER_REVOLUTION 4  // just guessing :)

#define PWM_ARR 1000
#define PWM_MID_CCR 500

#define SAMPLING_TIME 0.001f

#define TIME_CONSTANT_MEASUREMENT 0.01f
#define BETA_COEFF_MEASUREMENT ( SAMPLING_TIME / TIME_CONSTANT_MEASUREMENT )
#define FILTER_MEASURED 1

#define TIME_CONSTANT_REFERENCE 0.1f
#define BETA_COEFF_REFERENCE ( SAMPLING_TIME / TIME_CONSTANT_REFERENCE )

#define PID_KP 0.1f
#define PID_KI 0.5f
#define PID_KD 0.0f  // OFF
#define PID_TAU 0.06f  // does not matter if OFF
#define CONTROL_SIGNAL_MAX 500.0f
#define CONTROL_SIGNAL_MIN -500.0f
#define REF_SPEED_MAX 6001.0f
#define REF_SPEED_MIN -6001.0f
#define REF_SPEED_INCRENEMT 500.0f
#define REF_PRESET_STEPS 8
#define REF_PRESET_STEP_LENGTH 3000  // ms

#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif /* __GNUC__ */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

uint32_t softTimerOLED;
char lcd_line[32];

uint32_t softTimerUART;
float systick_time;  // for serial plotter

uint32_t softTimerREF;
volatile uint32_t softTimerDebounce;
volatile uint8_t up_down_dir = 0;
volatile uint8_t preset_ref_sequence_flag = 1;
volatile float preset_ref_sequence[REF_PRESET_STEPS] =
{ 0, 3000, 6000, -6000, 0, 3000, -3000, -1500 };
uint8_t preset_idx = 0;

PID_t pid;

volatile float ref_speed;
volatile float ref_speed_shaped;
volatile float motor_speed;
volatile float motor_speed_measured;
volatile int16_t control_signal;
volatile uint16_t pwm_ccr = PWM_MID_CCR;

volatile uint32_t enc_period;
volatile uint32_t enc_period_previous;
volatile uint32_t enc_period_in_the_making;
volatile uint16_t overflow_cnt = 0;
volatile int8_t enc_dir;
volatile int8_t enc_dir_previous;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

PUTCHAR_PROTOTYPE
{
	HAL_UART_Transmit(&huart2, (uint8_t*) &ch, 1, HAL_MAX_DELAY);
	return ch;
}

float LowPassFilterStage1(float _in_lpf, float _beta_coeff);

float LowPassFilterStage2(float _in_lpf, float _beta_coeff);

float LowPassFilterRefStage1(float _in_lpf, float _beta_coeff);

float LowPassFilterRefStage2(float _in_lpf, float _beta_coeff);

int8_t TIM_ReadEncDir(TIM_TypeDef *TIMx);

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
	MX_USART2_UART_Init();
	MX_I2C1_Init();
	MX_TIM1_Init();
	MX_TIM15_Init();
	MX_TIM2_Init();
	MX_TIM6_Init();
	MX_DAC1_Init();
	/* USER CODE BEGIN 2 */

	HAL_TIM_Encoder_Start_IT(&htim1, TIM_CHANNEL_ALL); // quadrature encoder peripheral

	HAL_TIM_IC_Start_IT(&htim15, TIM_CHANNEL_1);  // pulse timing for encoder

	HAL_TIM_OC_Start_IT(&htim15, TIM_CHANNEL_2); // cascaded software counter (overflow counter)

	HAL_TIM_Base_Start_IT(&htim6);  // control loop pacing

	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, PWM_MID_CCR);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); // PWM_L
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, PWM_ARR - PWM_MID_CCR);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4); // PWM_R

	HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);  // you can "send" sth to scope
	HAL_DAC_Start(&hdac1, DAC_CHANNEL_2);  // you can "send" sth to scope

	ssd1306_Init();
	ssd1306_Fill(Black);
	ssd1306_SetCursor(22, 2);
	ssd1306_WriteString("ufnalski.edu.pl", Font_6x8, White);
	ssd1306_SetCursor(10, 14);
	ssd1306_WriteString("LEGO EV3 Mindstorms", Font_6x8, White);
	ssd1306_SetCursor(10, 24);
	ssd1306_WriteString("large motor control", Font_6x8, White);
	ssd1306_UpdateScreen();

	softTimerOLED = HAL_GetTick();
	softTimerUART = HAL_GetTick();
	softTimerREF = HAL_GetTick();

	ref_speed = preset_ref_sequence[0];

	PID_Init_Bartek_s_Lab(&pid, PID_KP, PID_KI, PID_KD, PID_TAU,
	CONTROL_SIGNAL_MIN, CONTROL_SIGNAL_MAX);

	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1)
	{

		if (((HAL_GetTick() - softTimerREF) > REF_PRESET_STEP_LENGTH)
				&& (preset_ref_sequence_flag == 1))
		{
			softTimerREF = HAL_GetTick();

			preset_idx++;
			preset_idx %= REF_PRESET_STEPS;
			ref_speed = preset_ref_sequence[preset_idx];
		}

		if ((HAL_GetTick() - softTimerUART) > SERIAL_PLOTTER_REFRESH_RATE)
		{
			softTimerUART = HAL_GetTick();

			// Web Serial Plotter (sekigon-gonnoc)
			// https://github.com/sekigon-gonnoc/web-serial-plotter
			systick_time = ((float) HAL_GetTick()) / 1000.0f;
			printf(
					"Systick_time:%.3f,Ref_speed_shaped:%.2f,Angular_speed_measured:%.2f,Control_signal:%d,Enc_period:%lu\r\n",
					systick_time, ref_speed_shaped, motor_speed_measured,
					control_signal, enc_period);
		}

		if (((HAL_GetTick() - softTimerOLED) > OLED_REFRESH_RATE) && UPDATE_OLED)
		{
			softTimerOLED = HAL_GetTick();

			HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);

			ssd1306_Fill(Black);
			ssd1306_SetCursor(22, 2);
			ssd1306_WriteString("ufnalski.edu.pl", Font_6x8, White);
			ssd1306_SetCursor(10, 14);
			ssd1306_WriteString("LEGO EV3 Mindstorms", Font_6x8, White);
			ssd1306_SetCursor(10, 24);
			ssd1306_WriteString("large motor control", Font_6x8, White);
			ssd1306_SetCursor(6, 40);
			sprintf(lcd_line, "REF     = %.0f  ", ref_speed_shaped);
			ssd1306_WriteString(lcd_line, Font_6x8, White);
			ssd1306_SetCursor(6, 52);
			sprintf(lcd_line, "SPEED_F = %.0f  ", motor_speed_measured);
			ssd1306_WriteString(lcd_line, Font_6x8, White);
			ssd1306_UpdateScreen();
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
	RCC_OscInitTypeDef RCC_OscInitStruct =
	{ 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct =
	{ 0 };

	/** Configure the main internal regulator output voltage
	 */
	if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
	{
		Error_Handler();
	}

	/** Configure LSE Drive Capability
	 */
	HAL_PWR_EnableBkUpAccess();
	__HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE
			| RCC_OSCILLATORTYPE_MSI;
	RCC_OscInitStruct.LSEState = RCC_LSE_ON;
	RCC_OscInitStruct.MSIState = RCC_MSI_ON;
	RCC_OscInitStruct.MSICalibrationValue = 0;
	RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
	RCC_OscInitStruct.PLL.PLLM = 1;
	RCC_OscInitStruct.PLL.PLLN = 16;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
	RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
	RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
	{
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
	{
		Error_Handler();
	}

	/** Enable MSI Auto calibration
	 */
	HAL_RCCEx_EnableMSIPLLMode();
}

/* USER CODE BEGIN 4 */

int8_t TIM_ReadEncDir(TIM_TypeDef *TIMx)
{
	if (((TIMx->CR1) & (0x00000001 << 4)) == 0)  // DIR bit
	{
		return -1;
	}
	else
	{
		return 1;
	}
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM15)
	{
//		HAL_GPIO_TogglePin(LOGIC_ANALYZER_GPIO_Port, LOGIC_ANALYZER_Pin);
		enc_dir = TIM_ReadEncDir(TIM1);

		if (enc_dir == enc_dir_previous)
		{
			enc_period = TIM15->CCR1 + (PULSE_TIMING_ARR * overflow_cnt);
		}
		else
		{
			enc_period = enc_period_previous;
		}

		overflow_cnt = 0;
		enc_dir_previous = enc_dir;
		enc_period_previous = enc_period;
	}
}

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM15)
	{
		overflow_cnt++;
	}
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if ((GPIO_Pin == WHITE_BUTTON_Pin)
			&& (HAL_GetTick() - softTimerDebounce > 200))
	{
		preset_ref_sequence_flag = 0;
		softTimerDebounce = HAL_GetTick();
		if (up_down_dir == 0)
		{
			if (ref_speed >= REF_SPEED_MIN + REF_SPEED_INCRENEMT)
			{
				ref_speed -= REF_SPEED_INCRENEMT;
			}
			else
			{
				up_down_dir = 1;
			}
		}
		else
		{
			if (REF_SPEED_MAX - ref_speed >= REF_SPEED_INCRENEMT)
			{
				ref_speed += REF_SPEED_INCRENEMT;
			}
			else
			{
				up_down_dir = 0;
			}
		}
	}
}

float LowPassFilterStage1(float _in_lpf, float _beta_coeff)
{
	static float out_lpf = 0;
	if ((_in_lpf == INFINITY) || (_in_lpf == -INFINITY))
	{
		_in_lpf = 0;
	}
	out_lpf = _in_lpf * _beta_coeff + out_lpf * (1 - _beta_coeff);
	return out_lpf;
}

float LowPassFilterStage2(float _in_lpf, float _beta_coeff)
{
	static float out_lpf = 0;
	if ((_in_lpf == INFINITY) || (_in_lpf == -INFINITY))
	{
		_in_lpf = 0;
	}
	out_lpf = _in_lpf * _beta_coeff + out_lpf * (1 - _beta_coeff);
	return out_lpf;
}

float LowPassFilterRefStage1(float _in_lpf, float _beta_coeff)
{
	static float out_lpf = 0;
	if ((_in_lpf == INFINITY) || (_in_lpf == -INFINITY))
	{
		_in_lpf = 0;
	}
	out_lpf = _in_lpf * _beta_coeff + out_lpf * (1 - _beta_coeff);
	return out_lpf;
}

float LowPassFilterRefStage2(float _in_lpf, float _beta_coeff)
{
	static float out_lpf = 0;
	if ((_in_lpf == INFINITY) || (_in_lpf == -INFINITY))
	{
		_in_lpf = 0;
	}
	out_lpf = _in_lpf * _beta_coeff + out_lpf * (1 - _beta_coeff);
	return out_lpf;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM6) // SAMPLING_TIME
	{
		enc_period_in_the_making = TIM15->CNT
				+ (PULSE_TIMING_ARR * overflow_cnt);
		ref_speed_shaped = LowPassFilterRefStage1(
				ref_speed * (HAL_GPIO_ReadPin(SPEED_SELECT_GPIO_Port,
				SPEED_SELECT_Pin) == 1 ? 1.0f : -1.0f), BETA_COEFF_REFERENCE);
		ref_speed_shaped = LowPassFilterRefStage2(ref_speed_shaped,
		BETA_COEFF_REFERENCE);

		if (enc_period_previous > enc_period_in_the_making)
		{
			motor_speed = ((float) TIM_ReadEncDir(TIM1))
					* SLAVE_TICKS_PER_SECOND / TICKS_PER_REVOLUTION
					/ enc_period_previous * 60.0f;
		}
		else
		{
			motor_speed = ((float) TIM_ReadEncDir(TIM1))
					* SLAVE_TICKS_PER_SECOND / TICKS_PER_REVOLUTION
					/ enc_period_in_the_making * 60.0f;
		}

#if FILTER_MEASURED
		motor_speed_measured = LowPassFilterStage1(motor_speed,
		BETA_COEFF_MEASUREMENT);
		motor_speed_measured = LowPassFilterStage2(motor_speed_measured,
		BETA_COEFF_MEASUREMENT);
#else
		motor_speed_measured = motor_speed;
#endif

		control_signal = (int16_t) PID_Controller_Bartek_s_Lab(&pid,
				ref_speed_shaped, motor_speed_measured, SAMPLING_TIME);

		pwm_ccr = control_signal + PWM_MID_CCR;

		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pwm_ccr);
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, PWM_ARR - pwm_ccr);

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
