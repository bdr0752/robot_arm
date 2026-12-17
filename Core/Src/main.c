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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_board.h"
#include "ft_Servo.h"
#include "ft_servo_defs.h"
#include "ft_servo_protocol.h"
#include "ft_servo_types.h"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_uart.h"
#include "vofa.h"
#include "ws2812.h"
#include "vofa.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdint.h>
#include "servo_speed_loop.h"
#include <string.h>
#include <math.h>
#include "servo_angle_loop.h"
#include "gravity_compensation.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static volatile FtServoResult r_mode;
// static volatile FtServoResult r_position;
static volatile FtServoResult r_torque;
static volatile FtServoResult r_setmiddle;




const Struct_PID_Config *speed_config = &(Struct_PID_Config){
    .K_P = 6.0f,
    .K_I = 2.5f,
    .K_D = 0.05f,
    .K_F = 9.5f,
    .Out_Min = -1000.0f,
    .Out_Max = 1000.0f,
    .I_Out_Min = -500.0f,
    .I_Out_Max = 500.0f,
    .D_Filter_Enable = true,
    .D_Filter_Time = 0.01f,
    .Error_Period = 0.0f,
};

const Struct_PID_Config *config = &(Struct_PID_Config){
    .K_P = 0.4f,
    .K_I =0.0f,
    .K_D = 0.0001f,
    .K_F = 0.0f,
    .Out_Min = -32767.0f,
    .Out_Max = 32767.0f,
    .I_Out_Min = -32767.0f,
    .I_Out_Max = 32767.0f,
    .D_Filter_Enable = true,
    .D_Filter_Time = 0.01f,
    .Error_Period = 65536.0f,
};

ServoSpeedLoop *loop = &(ServoSpeedLoop){
    .id = 0x05U,
    .pid = (Struct_PID){0},
    .target_speed = 0.0f,
    .measured_speed = 0,
    .pwm = 0
};

ServoAngleLoop *angle_loop = &(ServoAngleLoop){
    .pid = (Struct_PID){0},
    .speed_loop = 0,
    .target_position = 0.0f,
    .measured_position = 0.0f,
    .target_speed = 0.0f
};

float Channel[5] = {0};
// static volatile float target_speed = 25.0f;
static volatile int16_t target_position = 0;
uint32_t time_now = 0.0f;
uint32_t time_last = 0.0f;
float Kp = 0.4f;
float Ki = 0.0f;
float Kd = 0.0001f;
float Kf = 0.0f;
int16_t measured_speed = 0;
int16_t measured_position = 0;
int16_t pwm = 0;
float error = 0.0f;

float P_OUT = 0.0f;
float I_OUT = 0.0f;
float D_OUT = 0.0f;
float F_OUT = 0.0f;
uint16_t raw_position = 0;
int16_t position = 0;
float Angle = 0.0f;

float measured_angle = 0.0f;

volatile float target_angle = 0.0f; /* 调试器修改的最终目标，单位度。 */

float reference_angle = 0.0f;     /* 斜坡生成的参考角度。 */
float ramp_speed = 360.0f;         /* 示例：参考速度上限，单位度/秒。 */

static uint16_t current = 0;
uint8_t current_status = 0xFFU;
FtServoResult read_result;

float gravity_angle[GRAVITY_JOINT_COUNT] = {0};
float gravity_output[GRAVITY_JOINT_COUNT] = {0};
static volatile float angle = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief  按限定速度，将参考位置推进到最终目标。
 * @param  Reference: 上一周期的参考位置。
 * @param  Target: 最终目标，与 Reference 使用相同单位。
 * @param  Speed: 变化速度幅值，单位为位置单位/秒，必须大于零。
 * @param  D_T: 本周期时间，单位秒，必须大于零。
 * @retval 本周期参考位置，不会越过最终目标。
 */
static float PositionRamp_Update(float Reference, float Target,
                                 float Speed, float D_T)
{
    float difference = Target - Reference;
    float step = Speed * D_T;

    if (difference > step) {
        return Reference + step;
    }

    if (difference < -step) {
        return Reference - step;
    }

    return Target;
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

  /* Enable the CPU Cache */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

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
  /* USER CODE BEGIN 2 */
  /* 板级初始化配置 GPIO、DMA、USART3/USART1，并启动 C++ BSP 模块。 */
  Bsp_Board_Init();
  
//  ping_first  = ft_servo_ping(3U, &status_first);
//  ping_second = ft_servo_ping(3U, &status_second);

//  BspUartManager *Debug_Uart = Bsp_Board_DebugUart();
//  Bsp_Uart_SetRxCallback(Debug_Uart, Vofa_RxCallback);
  Vofa_Init();

  ServoSpeedLoop_Init(loop, 0x01, speed_config);
  ServoAngleLoop_Init(angle_loop, loop, config);

  ws2812_init();
  ws2812_set_pixel(0U, (Ws2812Color){.red = 0U, .green = 255U, .blue = 0U});
  ws2812_show();

  HAL_Delay(100);

  uint8_t status = 0;
  
  uint8_t torque_status = 0xFFU;
  uint8_t pid_status = 0xFFU;
  uint8_t pwm_status = 0xFFU;
  uint8_t raw_position_status = 0xFFU;
  



  float D_T = 0.0f;

  // // /* ID 3：读取一次初始位置，并用位置模式保持。 */
  // for(int id = 2;id <= 3;id++){
  // ft_servo_set_torque(id, 0U, &torque_status);
  // ft_servo_set_mode(id, FT_SMS_MODE_POSITION, &status);
  // ft_servo_read_position(id, &raw_position, &raw_position_status);
  // ft_servo_write_word(id, FT_SMS_REG_GOAL_POS_L, raw_position, &status);
  // ft_servo_set_torque(id, 1U, &torque_status);
  // }
  // r_torque = ft_servo_set_torque(loop->id, 0U, &torque_status);
  // r_mode = ft_servo_set_mode(loop->id, FT_SMS_MODE_PWM, &status);
  // ft_servo_write_pwm(loop->id, 0, &pwm_status);
  // r_torque = ft_servo_set_torque(loop->id, 1U, &torque_status);

  /* 初始化 ID 3、4：PWM 模式，先清零输出再开启扭矩。 */
  for (uint8_t id = 1U; id <= 4U; ++id) {
    r_torque = ft_servo_set_torque(id, 0U, &torque_status);
    r_mode = ft_servo_set_mode(id, FT_SMS_MODE_PWM, &status);
    ft_servo_write_pwm(id, 0, &pwm_status);
    // r_torque = ft_servo_set_torque(id, 1U, &torque_status);
  }
  // r_setmiddle = ft_servo_calibrate_offset(0x05, &status);
  time_last = HAL_GetTick();
  
  
//  uint8_t torque_value = 0xFFU;
//  uint8_t read_status = 0xFFU;

//    read_result = ft_servo_read_byte(
//    loop->id, FT_SMS_REG_TORQUE_ENABLE,
//    &torque_value, &read_status);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

//    Channel[0] = (float)loop->measured_speed;
//    Channel[1] = (float)loop->pid.Config.K_P;
//    Channel[2] = (float)loop->pid.Config.K_I;
//    Channel[3] = (float)loop->pid.Config.K_D;
//    Channel[4] = target_speed;

    
    time_now = HAL_GetTick();
    
    // D_T = (float)(time_now - time_last);
    // if(D_T >= 10.0f){
    //   time_last = time_now; 
    //   angle_loop->pid.Config.K_P = Kp;
    //   angle_loop->pid.Config.K_I = Ki;
    //   angle_loop->pid.Config.K_D = Kd;
    //   angle_loop->pid.Config.K_F = Kf;

    //   float dt_s= D_T/1000.0f;

    //   reference_angle = PositionRamp_Update(reference_angle, target_angle, ramp_speed, dt_s);
    //   target_position = (int16_t)(reference_angle / 0.087f);

    //   read_result = ServoAngleLoop_Update(angle_loop,target_position,dt_s,&pid_status);
    //   // read_result = ft_servo_read_position(loop->id, &(angle_loop->raw_position), &pid_status);
      
    //   raw_position = angle_loop->raw_position;
    //   measured_position = angle_loop->measured_position;

    //   error = angle_loop->pid.Error;
    //   P_OUT = angle_loop->pid.P_Out;
    //   I_OUT = angle_loop->pid.I_Out;
    //   D_OUT = angle_loop->pid.D_Out;
    //   F_OUT = angle_loop->pid.F_OUT;
    //   measured_angle = (float)measured_position * 0.087f;
    //   target_angle = target_angle + 0.2f;

		
    // }
//    Vofa_Send(Channel, 5U);
    
    // ft_servo_write_pwm(loop->id, pwm, &pwm_status);
    
    
    // ft_servo_read_position(loop->id, &raw_position, &raw_position_status);
    // position = raw_position -2048;
    // Angle = (float)position *0.087;
    // ft_servo_write_pwm(loop->id, pwm, &pwm_status);
    
    // ft_servo_read_current(loop->id, &current, &current_status);


    /* 读取 ID 1～4 的局部角度，沿用现有 2048 零位及正方向。 */
    for (uint8_t id = 1U; id <= 4U; ++id) {
      ft_servo_read_position(id, &raw_position, &raw_position_status);

      position = raw_position & 0x7FFFU;
      if (raw_position & 0x8000U) {
        position = -position;
      }

      Angle = ((float)position - 2048.0f) * 0.087f;
      gravity_angle[id] = Angle * 0.01745329252f;
    }

    GravityCompensation_Calculate(gravity_angle, gravity_output);
    angle = actual_angle[3];

    /* 本次仅测试 ID 3、4，清除向 ID 1、2 递推的输出。 */
    // gravity_output[1] = 0.0f;
    

    Gravity_Control(gravity_output);
    HAL_Delay(20);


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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 3;
  RCC_OscInitStruct.PLL.PLLN = 68;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 6144;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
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
