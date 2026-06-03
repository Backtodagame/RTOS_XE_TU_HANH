/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
//#include "MCP2515.h" // THÊM DÒNG NÀY VÀO
#include "CANSPI.h"
#include "stdio.h"
#include "string.h" // Thư viện để dùng hàm memcpy ép kiểu dữ liệu
#include "math.h"
#include "stdbool.h"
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
/* USER CODE BEGIN Variables */
// Lấy "tay cầm" (handle) của UART và Timer từ file main.c sang
extern UART_HandleTypeDef huart1;
extern SPI_HandleTypeDef hspi2; // Sử dụng SPI2 cho MCP2515
// Biến đếm xung từ Ngắt (Bắt buộc phải có volatile)
// --- Cờ giao tiếp giữa SensorTask và ControlTask ---
volatile bool obstacle_detected = false;
volatile float current_distance_cm = 999.0f; // Mặc định là rất xa
volatile uint32_t pulse_left = 0;
volatile uint32_t pulse_right = 0;

// Các biến toàn cục để hệ thống trao đổi dữ liệu
float speed_left = 0.0f;  // Vận tốc bánh trái (m/s)
float speed_right = 0.0f; // Vận tốc bánh phải (m/s)
float total_distance = 0.0f; // Quãng đường tổng (mét)

// Lệnh mục tiêu nhận từ ESP32 qua mạng CAN
float target_velocity = 0.0f; // Vận tốc tịnh tiến mục tiêu (m/s)
float target_angular = 0.0f;  // Vận tốc góc mục tiêu (rad/s)
const float DISTANCE_PER_PULSE = 0.01021f;
//HC-SR05
volatile uint32_t echo_time = 0;       // Thời gian sóng bay (µs)
volatile bool echo_done = false;       // Cờ báo hiệu đã nhận xong sóng

extern TIM_HandleTypeDef htim1; // Servo
extern TIM_HandleTypeDef htim2; // Động cơ L298N
extern TIM_HandleTypeDef htim3; // Encoder Trái
extern TIM_HandleTypeDef htim4; // Encoder Phải
extern TIM_HandleTypeDef htim5;
osSemaphoreId canRxSemaphoreHandle;
osSemaphoreId canTxSemaphoreHandle; // Cờ hiệu đồng bộ luồng gửi CAN
osMutexId spiMutexHandle;
volatile uint8_t turn_state = 0;
/* USER CODE END Variables */
osThreadId ControlTaskHandle;
osThreadId CanTXHandle;
osThreadId CanRXHandle;
osThreadId SensorTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void Servo_SetAngle(uint8_t angle);
void Motor_SetSpeed(int16_t speed_left, int16_t speed_right);
void Robot_TurnLeft(void);
void Robot_TurnRight(void);
void Robot_TurnAround(void);
void delay_us(uint16_t us);
float HCSR04_GetDistance(void);
/* USER CODE END FunctionPrototypes */

void StartControlTask(void const * argument);
void StartCanTX(void const * argument);
void StartCanRX(void const * argument);
void StartSensorTask(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
	osMutexDef(spiMutex);
	spiMutexHandle = osMutexCreate(osMutex(spiMutex));
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  osSemaphoreDef(canRxSem);
  canRxSemaphoreHandle = osSemaphoreCreate(osSemaphore(canRxSem), 1);
  osSemaphoreWait(canRxSemaphoreHandle, 0); // Khóa cờ ban đầu

  osSemaphoreDef(canTxSem);
  canTxSemaphoreHandle = osSemaphoreCreate(osSemaphore(canTxSem), 1);
  osSemaphoreWait(canTxSemaphoreHandle, 0); // Ép khóa cờ ban đầu để CanTX đi ngủ
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of ControlTask */
  osThreadDef(ControlTask, StartControlTask, osPriorityNormal, 0, 256);
  ControlTaskHandle = osThreadCreate(osThread(ControlTask), NULL);

  /* definition and creation of CanTX */
  osThreadDef(CanTX, StartCanTX, osPriorityLow, 0, 256);
  CanTXHandle = osThreadCreate(osThread(CanTX), NULL);

  /* definition and creation of CanRX */
  osThreadDef(CanRX, StartCanRX, osPriorityHigh, 0, 256);
  CanRXHandle = osThreadCreate(osThread(CanRX), NULL);

  /* definition and creation of SensorTask */
  osThreadDef(SensorTask, StartSensorTask, osPriorityAboveNormal, 0, 256);
  SensorTaskHandle = osThreadCreate(osThread(SensorTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartControlTask */
/**
  * @brief  Function implementing the ControlTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartControlTask */
void StartControlTask(void const * argument)
{
  /* USER CODE BEGIN StartControlTask */
	char log_ctrl[] = "[SYS] ControlTask bắt đầu khởi động...\n";
	  // HAL_UART_Transmit(&huart1, (uint8_t*)log_ctrl, strlen(log_ctrl), 100);
	  /* Khởi động các Timer (Thường gọi ở main.c, nhưng gọi ở đây cho chắc) */
	  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1); // Mở điện Motor L298N
	  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
	  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4); // Mở điện Servo
	  __HAL_TIM_MOE_ENABLE(&htim1);
	  // Khởi động chế độ đếm xung ngoài cho Encoder
	  HAL_TIM_Base_Start(&htim3);
	  HAL_TIM_Base_Start(&htim4);
	  /* Infinite loop */
	  for(;;)
	  {

          int16_t cmd_left = 600;
          int16_t cmd_right = 600;
	      // 1. LUÔN LUÔN ĐỌC ENCODER DÙ XE CHẠY HAY DỪNG
	      // (Để phục vụ cho bài toán tính tọa độ Odometry)
          //HAL_UART_Transmit(&huart1, (uint8_t*)"[CTRL] 1. Đọc Encoder...\n", 25, 100);
	      pulse_left = __HAL_TIM_GET_COUNTER(&htim3);
	      pulse_right = __HAL_TIM_GET_COUNTER(&htim4);

	      // Reset Counter cho chu kỳ 20ms tiếp theo
	      __HAL_TIM_SET_COUNTER(&htim3, 0);
	      __HAL_TIM_SET_COUNTER(&htim4, 0);

	      // --- Ở đây bạn tính toán V_left và V_right thực tế ---
	      float v_L_raw = ((float)pulse_left * DISTANCE_PER_PULSE) / 0.1f;
	      float v_R_raw = ((float)pulse_right * DISTANCE_PER_PULSE) / 0.1f;

	      	      // ⚠️ MẸO BÙ DẤU: Vì bộ đếm đơn chân luôn tăng dương, ta cần dựa vào
	      	      // chiều điều khiển (ga âm hay dương) để gán lại dấu âm/dương cho vận tốc thực
	      if (cmd_left < 0)  speed_left = -v_L_raw;
	      else               speed_left = v_L_raw;

	      if (cmd_right < 0) speed_right = -v_R_raw;
	      else               speed_right = v_R_raw;
	      osSemaphoreRelease(canTxSemaphoreHandle);

	      char log_enc[100];

	            // MẸO: Vì STM32 thường tắt tính năng in số thực (%f) để tiết kiệm bộ nhớ,
	            // ta sẽ nhân speed với 100 và ép kiểu (int) để hiển thị dưới đơn vị cm/s.
	            sprintf(log_enc, "[ENCODER] Xung: L=%lu, R=%lu | V: L=%d cm/s, R=%d cm/s\n",
	                    pulse_left, pulse_right,
	                    (int)(speed_left * 100), (int)(speed_right * 100));

	           // HAL_UART_Transmit(&huart1, (uint8_t*)log_enc, strlen(log_enc), 100);
	      // 2. LOGIC ĐIỀU KHIỂN (Chỉ chạy khi không có vật cản)
	      //HAL_UART_Transmit(&huart1, (uint8_t*)"[CTRL] 2. Kiểm tra cờ vật cản...\n", 33, 100);
	      if (obstacle_detected == false) {

	          // Giả sử có lệnh vận tốc truyền từ CAN Bus xuống
	          // Ví dụ: Target_V_Left, Target_V_Right

	          // --- Ở đây bạn chạy thuật toán PID để ra cmd_left, cmd_right ---
	          // Lỗi = Target_V - V_thực_tế
	          // cmd_left = Kp * Lỗi + Ki * Tích_phân + Kd * Đạo_hàm;

	          // Giả lập code đang chạy thẳng bằng open-loop

	          // Xuất tín hiệu ra bánh xe
	          Motor_SetSpeed(cmd_left, cmd_right);
	      }
	      else {
	          // Bắt buộc Reset bộ tính Tích Phân (Integral) của PID ở đây
	          // Nếu không, khi xe dừng vì vật cản, PID sẽ cộng dồn lỗi khổng lồ,
	          // lúc xe chạy lại sẽ bị giật vọt lên!
	          // PID_Error_Sum = 0;
	    	  speed_left = 0.0f;
	    	  speed_right = 0.0f;

	      }

	      // Chu kỳ Control Loop = 20ms (50Hz) chuẩn công nghiệp
	     // HAL_UART_Transmit(&huart1, (uint8_t*)"[CTRL] 3. Hoàn thành chu kỳ, đi ngủ 20ms...\n\n", 45, 100);
	      osDelay(100);

	  }
  /* USER CODE END StartControlTask */
}

/* USER CODE BEGIN Header_StartCanTX */
/**
* @brief Function implementing the CanTX thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCanTX */
void StartCanTX(void const * argument)
{
  /* USER CODE BEGIN StartCanTX */
	uCAN_MSG tx_frame;
	tx_frame.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B; // Báo cho MCP2515 biết đây là khung chuẩn 11-bit
	tx_frame.frame.id = 0x201; // ID định danh dữ liệu STM32 phát ra
	tx_frame.frame.dlc = 8;    // Gửi toàn bộ 8 byte dữ liệu liên tục
	  /* Infinite loop */
	  for(;;)
	  {
		  if (osSemaphoreWait(canTxSemaphoreHandle, osWaitForever) == osOK){
	        memcpy(&tx_frame.frame.data0, &speed_left, 4);
	        memcpy(&tx_frame.frame.data4, &speed_right, 4);
	        if (osMutexWait(spiMutexHandle, 10) == osOK) {
	            uint8_t tx_status = CANSPI_Transmit(&tx_frame);
	            osMutexRelease(spiMutexHandle);
	        }
	        // --- TRẠM GÁC 1: Báo cáo trước khi chui vào hàm gửi ---
	      char log_start[] = ">> Dang chuan bi gui CAN...\n";
          HAL_UART_Transmit(&huart1, (uint8_t*)log_start, strlen(log_start), 100);
//
//	       Lấy chìa khóa trước khi gửi
//	        uint8_t tx_status = CANSPI_Transmit(&tx_frame);
//	              IN CON SỐ TRẠNG THÁI THỰC TẾ RA MÀN HÌNH
	     // char tx_log[60];
	    //  sprintf(tx_log, "[CAN TX] Ma trang thai tra ve: %d\n", tx_status);
//	       HAL_UART_Transmit(&huart1, (uint8_t*)tx_log, strlen(tx_log), 100);
//	        //--- TRẠM GÁC 2: Nếu thoát ra được hàm gửi thì in dòng này ---
//	       char log_end[] = "<< Da thoat khoi ham gui!\n";
//	       HAL_UART_Transmit(&huart1, (uint8_t*)log_end, strlen(log_end), 100);


		  }
	    }
  /* USER CODE END StartCanTX */
}

/* USER CODE BEGIN Header_StartCanRX */
/**
* @brief Function implementing the CanRX thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCanRX */
void StartCanRX(void const * argument)
{
  /* USER CODE BEGIN StartCanRX */
	// Lấy chìa khóa trước khi gửi

	  // Dùng cấu trúc của thư viện Eziya
	  uCAN_MSG rx_frame;

	  /* Infinite loop */
	  for(;;)
	  {
	    // Đợi tín hiệu gậy tiếp sức giải phóng từ hàm ngắt ngoài
	    if (osSemaphoreWait(canRxSemaphoreHandle, osWaitForever) == osOK)
	    {
	      // Dùng hàm Receive của thư viện Eziya
	    	// Lấy chìa khóa trước khi đọc
	    	    CANSPI_Receive(&rx_frame);

	      // Kiểm tra gói tin có chính xác là ID điều khiển từ ESP32 gửi xuống (0x101)
	      if (rx_frame.frame.id == 0x101)
	      {
	        // Giải mã mảng 8 byte thô thu được thành 2 biến float mục tiêu
	        memcpy(&target_velocity, &rx_frame.frame.data0, 4);
	        memcpy(&target_angular, &rx_frame.frame.data1, 4);
	      }
	    }
	  }
  /* USER CODE END StartCanRX */
}

/* USER CODE BEGIN Header_StartSensorTask */
/**
* @brief Function implementing the SensorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void const * argument)
{
  /* USER CODE BEGIN StartSensorTask */
	//char log_sens[] = "[SYS] SensorTask bắt đầu khởi động...\n";
	  // // HAL_UART_Transmit(&huart1, (uint8_t*)log_sens, strlen(log_sens), 100);
	  // Khởi động nhìn thẳng
	  Servo_SetAngle(90);
	  osDelay(500);

	  /* Infinite loop */
	  for(;;)
	  {
		  // HAL_UART_Transmit(&huart1, (uint8_t*)"[SENS] Chuẩn bị đo khoảng cách thẳng...\n", 41, 100);
		        float dist_front = HCSR04_GetDistance();
		        char log_dist[50];
		        sprintf(log_dist, "[SENS] Khoảng cách trước: %d cm\n", (int)dist_front);
		         HAL_UART_Transmit(&huart1, (uint8_t*)log_dist, strlen(log_dist), 100);

		        if (dist_front > 0.0f && dist_front < 25.0f) {
		            // HAL_UART_Transmit(&huart1, (uint8_t*)"[⚠️ WARNING] PHÁT HIỆN VẬT CẢN! Dừng xe!\n", 43, 100);
		            obstacle_detected = true;
		            Motor_SetSpeed(0, 0);
		            osDelay(1000);

		            // HAL_UART_Transmit(&huart1, (uint8_t*)"[SENS] Quay Servo sang TRÁI (180 deg)...\n", 42, 100);
		            Servo_SetAngle(180);
		            osDelay(1000);
		            float dist_left = HCSR04_GetDistance();

		            // HAL_UART_Transmit(&huart1, (uint8_t*)"[SENS] Quay Servo sang PHẢI (0 deg)...\n", 40, 100);
		            Servo_SetAngle(0);
		            osDelay(1000);
		            float dist_right = HCSR04_GetDistance();

		            // HAL_UART_Transmit(&huart1, (uint8_t*)"[SENS] Trả Servo về GIỮA (90 deg)...\n", 39, 100);
		            Servo_SetAngle(90);
		            osDelay(1000);

		            if (dist_left > dist_right && dist_left > 30.0f) {
		                // HAL_UART_Transmit(&huart1, (uint8_t*)"[ACTION] Đường bên TRÁI thoáng -> Rẽ trái\n", 44, 100);
		                Robot_TurnLeft();
		            }
		            else if (dist_right > dist_left && dist_right > 30.0f) {
		                // HAL_UART_Transmit(&huart1, (uint8_t*)"[ACTION] Đường bên PHẢI thoáng -> Rẽ phải\n", 44, 100);
		                Robot_TurnRight();
		            }
		            else {
		                // HAL_UART_Transmit(&huart1, (uint8_t*)"[ACTION] Ngõ cụt! Quay đầu 180 độ\n", 36, 100);
		                Robot_TurnAround();
		            }

		            obstacle_detected = false;
		            // HAL_UART_Transmit(&huart1, (uint8_t*)"[SENS] Đã né xong, trả quyền cho ControlTask.\n", 47, 100);
		        }

		        osDelay(50);
	  }
  /* USER CODE END StartSensorTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
// ==========================================
// 1. ĐIỀU KHIỂN SERVO QUÉT RADAR
// ==========================================
void Servo_SetAngle(uint8_t angle) {
    // Ép góc trong giới hạn cơ khí an toàn
    if(angle > 180) angle = 180;

    // Toán học nội suy (Linear Interpolation)
    // Mốc: 0 deg = 800 | 90 deg = 1500 | 180 deg = 2200
    // Pulse = 800 + (angle * (2200 - 800) / 180)
    uint32_t pulse = 800 + ((uint32_t)angle * 70) / 9;

    // Chân tín hiệu là PA11 (Kênh 4)
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, pulse);
}

// ==========================================
// 2. ĐIỀU KHIỂN ĐỘNG CƠ L298N
// ==========================================
// Tốc độ truyền vào: -999 (Lùi max) đến 999 (Tiến max)
// ==========================================
// 2. ĐIỀU KHIỂN ĐỘNG CƠ L298N (ĐÃ FIX LẠI DÂY)
// ==========================================
// Tốc độ truyền vào: -999 (Lùi max) đến 999 (Tiến max)
void Motor_SetSpeed(int16_t speed_left, int16_t speed_right) {
    char log_motor[60];

    // Bù sai số cơ khí (nếu cần thiết, bạn có thể chỉnh lại cho bánh trái hoặc phải)

    if (speed_right != 0) {
        speed_left += 38;
    }

    sprintf(log_motor, "    [MOTOR] Cấp ga -> Trái: %d | Phải: %d\n", speed_left, speed_right);
     HAL_UART_Transmit(&huart1, (uint8_t*)log_motor, strlen(log_motor), 100);

    // --- Bánh Trái (Điều khiển qua ENB - Kênh 2 và PA4, PA5) ---
    if (speed_left >= 0) {
        // Chạy tới
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, speed_left);
    } else {
        // Chạy lùi (Lưu ý: Truyền -speed_left để biến số thành số dương)
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, -speed_left);
    }

    // --- Bánh Phải (Điều khiển qua ENA - Kênh 1 và PA2, PA3) ---
    if (speed_right >= 0) {
        // Chạy tới
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, speed_right);
    } else {
        // Chạy lùi
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, -speed_right);
    }
}

// Các hàm rẽ cơ bản (Sử dụng Tank Turn / Spin Turn)
void Robot_TurnLeft() {
	turn_state=1;
	Send_Event_CAN(turn_state); // Bắn tín hiệu: [BẮT ĐẦU RẼ TRÁI] lên ESP32
    Motor_SetSpeed(0,999); // Trái lùi, Phải tiến
    osDelay(300);              // Tùy chỉnh osDelay để ra góc rẽ 90 độ
    Motor_SetSpeed(0, 0);
    turn_state =0;
    Send_Event_CAN(turn_state); // Bắn tín hiệu: [RẼ XONG, ĐI THẲNG] lên ESP32
}

void Robot_TurnRight() {
	turn_state=2;
	Send_Event_CAN(turn_state);
    Motor_SetSpeed(999,0); // Trái tiến, Phải lùi
    osDelay(300);
    Motor_SetSpeed(0, 0);
    turn_state=0;
    Send_Event_CAN(turn_state);
}

void Robot_TurnAround() {
	turn_state=3;
	Send_Event_CAN(turn_state);
    Motor_SetSpeed(999, 0);
    osDelay(600);              // Xoay 180 độ
    Motor_SetSpeed(0, 0);
    turn_state=0;
    Send_Event_CAN(turn_state);
}

// Hàm Callback này nằm ngoài các Task, tự động chạy khi có ngắt EXTI
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == GPIO_PIN_0) // Nếu ngắt đến từ chân Echo PB0
    {
        if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_SET)
        {
            // SÓNG BẮT ĐẦU BAY (Cạnh Lên) -> Khởi động đồng hồ bấm giờ
            __HAL_TIM_SET_COUNTER(&htim5, 0);
            HAL_TIM_Base_Start(&htim5);
        }
        else
        {
            // SÓNG ĐÃ DỘI VỀ (Cạnh Xuống) -> Dừng đồng hồ, chốt thời gian
            HAL_TIM_Base_Stop(&htim5);
            echo_time = __HAL_TIM_GET_COUNTER(&htim5);
            echo_done = true; // Bật cờ báo cáo cho SensorTask biết đã có kết quả
        }
    }
}
float HCSR04_GetDistance()
{
    // HAL_UART_Transmit(&huart1, (uint8_t*)"  [SR04] Khởi động Trigger...\n", 30, 100);
    echo_done = false;

    // Phát xung kích hoạt 10us
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
    for(volatile int i = 0; i < 200; i++) { __NOP(); }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

    // HAL_UART_Transmit(&huart1, (uint8_t*)"  [SR04] Đang đợi sóng Echo dội về (EXTI)...\n", 46, 100);
    uint32_t start_tick = osKernelSysTick();

    while(echo_done == false)
    {
        // Bẫy thời gian nếu mất sóng quá 30ms
        if((osKernelSysTick() - start_tick) > 30) {
            // HAL_UART_Transmit(&huart1, (uint8_t*)"  [SR04 ❌] Quá thời gian chờ (Vật cản quá xa)\n", 49, 100);
            return 999.0f;
        }
        osDelay(1); // Nhường CPU cho luồng khác chạy
    }

    // HAL_UART_Transmit(&huart1, (uint8_t*)"  [SR04 OK] Đã bắt được sóng dội về!\n", 38, 100);
    float distance = (echo_time * 0.0343f) / 2.0f;
    return distance;
}

// Hàm Event-Driven: Bắn gói tin CAN (ID 0x202) ngay lập tức khi có sự kiện rẽ
void Send_Event_CAN(uint8_t state) {
    uCAN_MSG tx_event;
    tx_event.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
    tx_event.frame.id = 0x202; // Gói tin số 2: Dành riêng cho trạng thái hệ thống
    tx_event.frame.dlc = 1;    // Chỉ cần chở đúng 1 byte là đủ (Tiết kiệm băng thông)
    tx_event.frame.data0 = state;

    // BẮT BUỘC: Lấy chìa khóa Mutex để cướp quyền dùng cổng SPI2
    if (osMutexWait(spiMutexHandle, 10) == osOK) {
        CANSPI_Transmit(&tx_event);
        osMutexRelease(spiMutexHandle); // Gửi xong trả chìa khóa ngay
    }
}
/* USER CODE END Application */
