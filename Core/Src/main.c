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
#include "i2c.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MT6701_ADDR     (0x06u << 1)
#define PID_DT          0.001f        // 1ms loop (1kHz)
#define PWM_MIN         800.0f
#define PWM_MAX         2200.0f
#define PWM_CENTER      1500.0f
#define DEG_MAX         75.0f
#define TIM1_ARR        900          // 20kHz center-aligned
#define POLE_PAIRS      4
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
//mt6701
volatile uint8_t  mt_ok   = 0;

volatile float    mt_deg  = 0.0f;

volatile uint8_t  i2c_found = 0;

//Position control
volatile uint16_t pid_setpoint = 1500; // center
volatile float    pid_output   = 0.0f;


//PID gains
volatile float Kp = 2.0f;
volatile float Ki = 0.05f;
volatile float Kd = 0.3f;

//PID internals
float pid_integral = 0.0f;
float pid_prev_err = 0.0f;

//foc
volatile float elec_angle =0.0f;

//Hall sensor
volatile uint8_t hall_state   = 0;
volatile float   hall_angle   = 0.0f;

// PWM Input Capture
volatile uint32_t pwm_rising  = 0;
volatile uint32_t pwm_falling = 0;
volatile uint16_t pwm_pulse   = 1500;  //center
volatile uint8_t  pwm_ready   = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM3)
  {
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6))  // Rising edge
    {
      pwm_rising = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
      __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1,
                                    TIM_INPUTCHANNELPOLARITY_FALLING);
    }
    else  // Falling edge
    {
      pwm_falling = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
      __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1,
                                    TIM_INPUTCHANNELPOLARITY_RISING);

      // محاسبه pulse width
      if (pwm_falling >= pwm_rising)
        pwm_pulse = (uint16_t)(pwm_falling - pwm_rising);
      else
        pwm_pulse = (uint16_t)(65535 - pwm_rising + pwm_falling);

      // clamp به رنج HJ
      if (pwm_pulse <  800) pwm_pulse =  800;
      if (pwm_pulse > 2200) pwm_pulse = 2200;

      pid_setpoint = pwm_pulse;
      pwm_ready    = 1;
    }
  }
}


static uint16_t MT6701_ReadRaw14(void)
{
  uint8_t msb = 0, lsb = 0;

  if (HAL_I2C_Mem_Read(&hi2c2, MT6701_ADDR, 0x03,
        I2C_MEMADD_SIZE_8BIT, &msb, 1, 50) != HAL_OK)
    return 0xFFFF;

  if (HAL_I2C_Mem_Read(&hi2c2, MT6701_ADDR, 0x04,
        I2C_MEMADD_SIZE_8BIT, &lsb, 1, 50) != HAL_OK)
    return 0xFFFF;

  return ((uint16_t)msb << 6 | (lsb >> 2)) & 0x3FFF;
}

// Convert PWM setpoint (750–2250)to angle in degrees (-75 to +75)

static float Setpoint_To_Deg(uint16_t sp)
{
  if (sp < (uint16_t)PWM_MIN) sp = (uint16_t)PWM_MIN;
  if (sp > (uint16_t)PWM_MAX) sp = (uint16_t)PWM_MAX;
  return ((float)(sp - (uint16_t)PWM_CENTER) / 700.0f) * DEG_MAX;
}


//PID
static float Update_PID(float target_deg , float measured_deg)
{
	float err = target_deg - measured_deg;

	 // clamp error to mechanical range to avoid windup

	  if (err >  180.0f) err -= 360.0f;
	  if (err < -180.0f) err += 360.0f;

	  if (err >  150.0f) err =  150.0f;
	  if (err < -150.0f) err = -150.0f;

	  // Anti-windup
	  pid_integral += err * PID_DT;
	  if (pid_integral >  100.0f) pid_integral =  100.0f;
	  if (pid_integral < -100.0f) pid_integral = -100.0f;

	  float deriv  = (err - pid_prev_err) / PID_DT;
	  pid_prev_err = err;

	  // Output
	  float out =  Kp * err + Ki * pid_integral + Kd * deriv;


	  // Clamp to -1.0 to +1.0
	  if (out >  1.0f) out =  1.0f;
	  if (out < -1.0f) out = -1.0f;

	   return out;

}
static void FOC_SetDuty(float Vd, float Vq, float angle_deg)
{
	     float angle_rad = angle_deg * 3.14159265f / 180.0f;

	     // Inverse Park: dq → αβ
	     float Va = Vd * cosf(angle_rad) - Vq * sinf(angle_rad);
	     float Vb = Vd * sinf(angle_rad) + Vq * cosf(angle_rad);

	     // Clarke inverse: αβ → 3-phase
	     float A  =  Va;
	     float B  = -0.5f * Va + 0.8660f * Vb;
	     float C  = -0.5f * Va - 0.8660f * Vb;

	     // Shift to 0–1 range (center offset)

	     float offset = 0.5f;
	     float dA = offset + 0.5f * A;
	     float dB = offset + 0.5f * B;
	     float dC = offset + 0.5f * C;

	     // Clamp
	     if (dA > 1.0f) dA = 1.0f; if (dA < 0.0f) dA = 0.0f;
	     if (dB > 1.0f) dB = 1.0f; if (dB < 0.0f) dB = 0.0f;
	     if (dC > 1.0f) dC = 1.0f; if (dC < 0.0f) dC = 0.0f;

	     // Write to TIM1 CCR registers
	     TIM1->CCR1 = (uint16_t)(dA * TIM1_ARR);
	     TIM1->CCR2 = (uint16_t)(dB * TIM1_ARR);
	     TIM1->CCR3 = (uint16_t)(dC * TIM1_ARR);
	   }
static uint8_t Read_Hall(void)
{
  uint8_t h1 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6);
  uint8_t h2 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7);
  uint8_t h3 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
  return (h3 << 2) | (h2 << 1) | h1;
}

static float Hall_To_Angle(uint8_t state)
{
  switch(state)
  {
    case 1: return   0.0f;   // 001
    case 3: return  60.0f;   // 011
    case 2: return 120.0f;   // 010
    case 6: return 180.0f;   // 110
    case 4: return 240.0f;   // 100
    case 5: return 300.0f;   // 101
    default: return -1.0f;   // خطا
  }
}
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
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_1);

  // Scan to confirm sensor is visible
  for (uint8_t addr = 1; addr < 128; addr++) {
    if (HAL_I2C_IsDeviceReady(&hi2c2, addr << 1, 2, 20) == HAL_OK) {
      i2c_found = addr;
      break;
    }
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */


  while (1)
  {



    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  //test connection
	    /*HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
	    HAL_Delay(200);
	    */

	    uint16_t raw = MT6701_ReadRaw14();
	    if (raw != 0xFFFF)
	    {
	      mt_ok  = 1;
	      mt_deg = 360.0f * (float)raw / 16384.0f;
	    } else
	    {
	      mt_ok = 0;
	    }

	    hall_state = Read_Hall();
	    hall_angle = Hall_To_Angle(hall_state);



	      // PID
	      float target = Setpoint_To_Deg(pwm_ready ? pid_setpoint : 1500);
	      pid_output     = Update_PID(target, mt_deg);

	      // output FOC

	      if (mt_ok)
	      {
	        elec_angle = fmodf(mt_deg * POLE_PAIRS, 360.0f);
	        FOC_SetDuty(0.0f, pid_output, elec_angle);
	      }
	      else if (hall_angle >= 0.0f)
	      {
	        elec_angle = hall_angle;  // fallback
	        FOC_SetDuty(0.0f, pid_output, elec_angle);
	      }
	      else
	      {
	        FOC_SetDuty(0.0f, 0.0f, 0.0f); // هر دو خطا

	      }
	      HAL_Delay(1);
/*	  for (uint32_t pw_us = 1000; pw_us <= 2000; pw_us += 100) {
	    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pw_us); // CCR1 = pulse width in us
	    HAL_Delay(500);
	  }
	  */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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

#ifdef  USE_FULL_ASSERT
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
