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
#include "cmsis_os.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
<<<<<<< HEAD
#include "mpu6050.h"
#include "CANSPI.h"
#include "debug.h"

=======
#include "CANSPI.h"
//#include <string.h>
>>>>>>> 3faaadd85c5af9eca4ef6b0895f32306aa979a87
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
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
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_SPI2_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  /* USER CODE BEGIN 2 */
<<<<<<< HEAD
  if (MPU6050_Init() == false) {
    debug_printf("ERROR: MPU6050 initialization failed!\r\n");
  } else {
    debug_printf("OK: MPU6050 initialized\r\n");
  }
  
  if (CANSPI_Initialize() == true) {
    debug_printf("OK: CAN (MCP2515) initialized\r\n");
  } else {
    debug_printf("ERROR: CAN (MCP2515) initialization failed!\r\n");
  }
  
  debug_printf("\r\n========== SYSTEM STARTED ==========\r\n");
  /* USER CODE END 2 */
  /*
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    // 2. KHÓA CPU LẠI VÀ ÉP SERVO QUÉT LIÊN TỤC
    while (1) {
        // Ép quay 0 độ (Độ rộng xung 1ms = 1000)

        //__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 200);
        //HAL_Delay(1000);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 800);
        HAL_Delay(1000); // Đợi 1 giây

        // Ép quay 90 độ (Độ rộng xung 1.5ms = 1500)
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 1500);
        HAL_Delay(1000);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 2200);
        HAL_Delay(1000);
        // Ép quay 180 độ (Độ rộng xung 2ms = 2000)

    }
    */
=======
  // Khai báo biến gói tin ở ngoài vòng lặp
  /*=========================================================test can
  uCAN_MSG tx_frame;
  tx_frame.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
  tx_frame.frame.id = 0x123; // ID tùy chọn để test
  tx_frame.frame.dlc = 8;    // Gửi 8 byte

  // Điền data rác (dummy data) cho dễ nhìn trên màn hình
  tx_frame.frame.data0 = 0xAA;
  tx_frame.frame.data1 = 0xBB;
  tx_frame.frame.data2 = 0xCC;
  tx_frame.frame.data3 = 0xDD;
  tx_frame.frame.data4 = 0x11;
  tx_frame.frame.data5 = 0x22;
  tx_frame.frame.data6 = 0x33;
  tx_frame.frame.data7 = 0x44;


  for(;;)
  {
      // Bắn gói tin ra đường truyền
      uint8_t status = CANSPI_Transmit(&tx_frame);
	  if (CANSPI_Initialize() == true) {
	      char msg[] = "Khoi tao MCP2515 THANH CONG!\n";
	      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

	  } else {
	      char msg[] = "LOI: Khong tim thay MCP2515. Kiem tra day SPI!\n";
	      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
	  }
      // Báo cáo qua UART để biết STM32 vẫn đang sống
      if(status == 1) {
          HAL_UART_Transmit(&huart1, (uint8_t*)"[OK] Da gui vao hom thu MCP2515\n", 32, 100);
      } else {
          HAL_UART_Transmit(&huart1, (uint8_t*)"[LOI] Hom thu TX bi tran (Thieu ACK)\n", 37, 100);
      }

      // Gửi chậm lại: Mỗi 1 giây mới bắn 1 lần để dễ quan sát
      HAL_Delay(1000); // Nếu chạy bare-metal không RTOS thì dùng HAL_Delay(1000);
    }
  ===============================================================================*/
  if (CANSPI_Initialize() == true) {
        HAL_UART_Transmit(&huart1, (uint8_t*)"[SYS] Khoi tao MCP2515 THANH CONG!\n", 35, 100);
    } else {
        HAL_UART_Transmit(&huart1, (uint8_t*)"[SYS] LOI: Khong tim thay MCP2515!\n", 35, 100);
    }

  /* ===========================================TEST ĐỘNG CƠ l298N
  // 1. KHỞI ĐỘNG CÁC KÊNH PWM CỦA TIMER 2
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1); // Chân ENA - Điều khiển tốc độ Bánh Phải
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); // Chân ENB - Điều khiển tốc độ Bánh Trái

    // 2. VÒNG LẶP KHÓA CỨNG ĐỂ ÉP BÁNH XE QUAY TIẾN CHẠY THỬ

    while (1)
    {
        // ====== ĐIỀU KHIỂN BÁNH PHẢI (ENA, IN1, IN2) ======
        // Cấu hình chân IN1 = SET, IN2 = RESET để bánh quay tiến
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);   // Chân IN1
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET); // Chân IN2

        // Xuất xung PWM cho mạch L298N (Thử với mức ga mạnh 800)
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);


        // ====== ĐIỀU KHIỂN BÁNH TRÁI (ENB, IN3, IN4) ======
        // Cấu hình chân IN3 = SET, IN4 = RESET để bánh quay tiến
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);   // Chân IN3
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET); // Chân IN4

        // Xuất xung PWM cho mạch L298N
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 800);


        // Giữ nguyên trạng thái chạy tiến
        HAL_Delay(1000);
    }
    %/


>>>>>>> 3faaadd85c5af9eca4ef6b0895f32306aa979a87
  /* USER CODE END 2 */

  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
<<<<<<< HEAD
=======

	  }
>>>>>>> 3faaadd85c5af9eca4ef6b0895f32306aa979a87
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
<<<<<<< HEAD
}
=======

>>>>>>> 3faaadd85c5af9eca4ef6b0895f32306aa979a87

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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 84;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM9 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM9)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
