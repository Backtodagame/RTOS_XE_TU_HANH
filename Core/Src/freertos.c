/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
<<<<<<< HEAD
=======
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
>>>>>>> 3faaadd85c5af9eca4ef6b0895f32306aa979a87
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
<<<<<<< HEAD
#include "CANSPI.h"
#include "mpu6050.h"
#include "string.h"
#include <stdio.h>
#include "math.h"
#include "stdbool.h"
#include "debug.h"
/* USER CODE END Includes */

/* USER CODE BEGIN Variables */
extern UART_HandleTypeDef huart1;
extern SPI_HandleTypeDef hspi2;

volatile bool  obstacle_detected    = false;
volatile uint32_t pulse_left        = 0;
volatile uint32_t pulse_right       = 0;
volatile float desired_yaw          = 0.0f;

float speed_left    = 0.0f;
float speed_right   = 0.0f;
float total_distance = 0.0f;

volatile MPU6050_Angle_t mpu6050_angle = {0.0f, 0.0f, 0.0f};
volatile float mpu6050_roll  = 0.0f;
volatile float mpu6050_pitch = 0.0f;
volatile float mpu6050_yaw   = 0.0f;

float target_velocity = 0.0f;
float target_angular  = 0.0f;
const float DISTANCE_PER_PULSE = 0.01021f;

volatile uint32_t echo_time = 0;
volatile bool     echo_done = false;

/* Turn direction tracking via MPU6050 yaw */
volatile float yaw_before_turn = 0.0f;  /* Lưu yaw trước quay */
volatile int16_t last_turn_direction = 0;  /* 0=none, -90=left, +90=right, 180=around */

/* Debug variables for STLink watch */
volatile uint8_t can_tx_status = 0;      /* Status từ CANSPI_Transmit */
volatile uint8_t can_rx_status = 0;      /* Status từ CANSPI_Receive */
volatile uint32_t can_tx_count = 0;      /* Số frame đã gửi */
volatile uint32_t can_rx_count = 0;      /* Số frame đã nhận */
volatile uint32_t can_last_rx_id = 0;    /* ID của frame nhận gần nhất */
volatile float can_last_turn_yaw = 0.0f; /* Yaw khi gửi turn frame */

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim5;

/* ═════════════════════════════════════════════════════════════════════════════
   PID Controller for Yaw Heading Correction
   Solves the problem of robot not returning to original path
   ═════════════════════════════════════════════════════════════════════════════ */
typedef struct {
    float Kp;                    /* Proportional gain */
    float Ki;                    /* Integral gain */
    float Kd;                    /* Derivative gain */
    float error_integral;        /* Accumulated error (for I term) */
    float error_prev;            /* Previous error (for D term) */
    float integral_max;          /* Anti-windup limit */
    float output_max;            /* Max correction output */
    float desired_yaw;           /* Current desired heading */
} YawPID_t;

/* PID controller instance */
static YawPID_t yaw_pid = {
    .Kp = 2.0f,                  /* Proportional: quick response to deviation */
    .Ki = 0.3f,                  /* Integral: forces robot to desired heading */
    .Kd = 0.5f,                  /* Derivative: smooth correction (optional) */
    .error_integral = 0.0f,
    .error_prev = 0.0f,
    .integral_max = 150.0f,      /* Anti-windup: prevent excessive integral buildup */
    .output_max = 400.0f,        /* Max correction before clamping (will be applied to motors) */
    .desired_yaw = 0.0f
};

osSemaphoreId canRxSemaphoreHandle;
/* USER CODE END Variables */

=======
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
/* USER CODE END Variables */
>>>>>>> 3faaadd85c5af9eca4ef6b0895f32306aa979a87
osThreadId ControlTaskHandle;
osThreadId CanTXHandle;
osThreadId CanRXHandle;
osThreadId SensorTaskHandle;
<<<<<<< HEAD
osThreadId ImuTaskHandle;   /* FIX: Task riêng cho MPU6050 */
=======
>>>>>>> 3faaadd85c5af9eca4ef6b0895f32306aa979a87

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void Servo_SetAngle(uint8_t angle);
void Motor_SetSpeed(int16_t speed_left, int16_t speed_right);
void Robot_TurnLeft(void);
void Robot_TurnRight(void);
void Robot_TurnAround(void);
<<<<<<< HEAD
=======
void delay_us(uint16_t us);
>>>>>>> 3faaadd85c5af9eca4ef6b0895f32306aa979a87
float HCSR04_GetDistance(void);
/* USER CODE END FunctionPrototypes */

void StartControlTask(void const * argument);
void StartCanTX(void const * argument);
void StartCanRX(void const * argument);
void StartSensorTask(void const * argument);
<<<<<<< HEAD
void StartImuTask(void const * argument);   /* FIX: Task riêng cho IMU */

void MX_FREERTOS_Init(void);

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t  **ppxIdleTaskStackBuffer,
                                   uint32_t      *pulIdleTaskStackSize);

static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t  xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t  **ppxIdleTaskStackBuffer,
                                   uint32_t      *pulIdleTaskStackSize)
{
    *ppxIdleTaskTCBBuffer  = &xIdleTaskTCBBuffer;
    *ppxIdleTaskStackBuffer = &xIdleStack[0];
    *pulIdleTaskStackSize   = configMINIMAL_STACK_SIZE;
}

void MX_FREERTOS_Init(void)
{
    osSemaphoreDef(canRxSem);
    canRxSemaphoreHandle = osSemaphoreCreate(osSemaphore(canRxSem), 1);
    osSemaphoreWait(canRxSemaphoreHandle, 0);

    osThreadDef(ControlTask, StartControlTask, osPriorityNormal,      0, 256);
    ControlTaskHandle = osThreadCreate(osThread(ControlTask), NULL);

    osThreadDef(CanTX,       StartCanTX,       osPriorityLow,         0, 256);
    CanTXHandle = osThreadCreate(osThread(CanTX), NULL);

    osThreadDef(CanRX,       StartCanRX,       osPriorityHigh,        0, 256);
    CanRXHandle = osThreadCreate(osThread(CanRX), NULL);

    osThreadDef(SensorTask,  StartSensorTask,  osPriorityAboveNormal, 0, 512);
    SensorTaskHandle = osThreadCreate(osThread(SensorTask), NULL);

    osThreadDef(ImuTask,     StartImuTask,     osPriorityAboveNormal, 0, 256);
    ImuTaskHandle = osThreadCreate(osThread(ImuTask), NULL);
}

/* ══════════════════════════════════════════════════════════════════════════
   ImuTask — chạy MPU6050_ReadAngles đều đặn, không bị block bởi task khác
   ══════════════════════════════════════════════════════════════════════════ */
void StartImuTask(void const * argument)
{
    /* USER CODE BEGIN StartImuTask */
    static uint32_t imu_debug_counter = 0;
    
    for (;;)
    {
        MPU6050_Angle_t angle;
        if (MPU6050_ReadAngles(&angle)) {
            mpu6050_angle = angle;
            mpu6050_roll  = angle.roll;
            mpu6050_pitch = angle.pitch;
            mpu6050_yaw   = angle.yaw;
            
            /* Debug: In ra mỗi 2 lần (50ms x 2 = 100ms) để không spam */
            imu_debug_counter++;
            if (imu_debug_counter >= 2) {
                imu_debug_counter = 0;
                debug_printf("MPU6050 -> Roll:%.2f Pitch:%.2f Yaw:%.2f [RAW Ax:%d Ay:%d Az:%d Gx:%d Gy:%d Gz:%d]\r\n",
                    (double)mpu6050_roll, (double)mpu6050_pitch, (double)mpu6050_yaw,
                    mpu_raw_ax, mpu_raw_ay, mpu_raw_az, mpu_raw_gx, mpu_raw_gy, mpu_raw_gz);
            }
        } else {
            debug_printf("MPU6050 read FAILED!\r\n");
        }
        osDelay(50);   /* 20Hz — đều đặn, không bị gián đoạn */
    }
    /* USER CODE END StartImuTask */
}

/* ══════════════════════════════════════════════════════════════════════════
   YawPID_Update — Calculate PID correction for yaw heading
   ═════════════════════════════════════════════════════════════════════════════
   This function computes Proportional + Integral + Derivative correction
   to bring the robot back to the desired heading (target yaw).
   
   KEY INSIGHT: The Integral term accumulates error over time, which FORCES
   the robot to continue correcting until the error is zero, ensuring it
   returns to the original straight path instead of just dampening deviation.
   ══════════════════════════════════════════════════════════════════════════ */
static float YawPID_Update(float desired_yaw, float current_yaw, float dt)
{
    /* Normalize yaw error to [-180, 180] range */
    float yaw_error = desired_yaw - current_yaw;
    while (yaw_error > 180.0f)  yaw_error -= 360.0f;
    while (yaw_error < -180.0f) yaw_error += 360.0f;

    /* P term: proportional to current error (quick response) */
    float p_term = yaw_pid.Kp * yaw_error;

    /* I term: accumulate error over time (forces convergence to zero error) */
    yaw_pid.error_integral += yaw_error * dt;
    
    /* Anti-windup: clamp integral to prevent excessive accumulation */
    if (yaw_pid.error_integral > yaw_pid.integral_max) {
        yaw_pid.error_integral = yaw_pid.integral_max;
    } else if (yaw_pid.error_integral < -yaw_pid.integral_max) {
        yaw_pid.error_integral = -yaw_pid.integral_max;
    }
    
    float i_term = yaw_pid.Ki * yaw_pid.error_integral;

    /* D term: proportional to rate of change of error (smoothing) */
    float d_term = 0.0f;
    if (dt > 0.001f) {  /* Avoid division by very small dt */
        float error_derivative = (yaw_error - yaw_pid.error_prev) / dt;
        d_term = yaw_pid.Kd * error_derivative;
        yaw_pid.error_prev = yaw_error;
    }

    /* Total correction = P + I + D */
    float correction = p_term + i_term + d_term;

    /* Clamp output to prevent excessive motor commands */
    if (correction > yaw_pid.output_max) {
        correction = yaw_pid.output_max;
    } else if (correction < -yaw_pid.output_max) {
        correction = -yaw_pid.output_max;
    }

    return correction;
}

/* ══════════════════════════════════════════════════════════════════════════
   YawPID_Reset — Reset PID state when desired heading changes
   ══════════════════════════════════════════════════════════════════════════ */
static void YawPID_Reset(void)
{
    yaw_pid.error_integral = 0.0f;
    yaw_pid.error_prev = 0.0f;
}

/* ══════════════════════════════════════════════════════════════════════════
   ControlTask
   ══════════════════════════════════════════════════════════════════════════ */
void StartControlTask(void const * argument)
{
    /* USER CODE BEGIN StartControlTask */
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    __HAL_TIM_MOE_ENABLE(&htim1);
    HAL_TIM_Base_Start(&htim3);
    HAL_TIM_Base_Start(&htim4);

    bool heading_initialized = false;
    uint32_t last_time = HAL_GetTick();
    static uint32_t debug_counter = 0;  /* For periodic debug output */

    for (;;)
    {
        int16_t cmd_left  = 600;
        int16_t cmd_right = 600;

        pulse_left  = __HAL_TIM_GET_COUNTER(&htim3);
        pulse_right = __HAL_TIM_GET_COUNTER(&htim4);
        __HAL_TIM_SET_COUNTER(&htim3, 0);
        __HAL_TIM_SET_COUNTER(&htim4, 0);

        float v_L_raw = ((float)pulse_left  * DISTANCE_PER_PULSE) / 0.02f;
        float v_R_raw = ((float)pulse_right * DISTANCE_PER_PULSE) / 0.02f;

        speed_left  = (cmd_left  < 0) ? -v_L_raw : v_L_raw;
        speed_right = (cmd_right < 0) ? -v_R_raw : v_R_raw;

        if (obstacle_detected == false) {
            if (!heading_initialized) {
                /* Initialize desired heading from current yaw */
                desired_yaw = mpu6050_yaw;
                yaw_pid.desired_yaw = desired_yaw;
                YawPID_Reset();
                heading_initialized = true;
            }

            /* Calculate time delta for D term and I term integration */
            uint32_t current_time = HAL_GetTick();
            float dt = (float)(current_time - last_time) / 1000.0f;
            if (dt > 0.1f) dt = 0.02f;  /* Limit dt to control loop period */
            if (dt < 0.001f) dt = 0.001f;  /* Minimum dt to avoid division issues */
            last_time = current_time;

            /* ════════════════════════════════════════════════════════════════════
               PID Yaw Correction — CRITICAL FIX
               This is where the robot is corrected to return to the original path.
               ════════════════════════════════════════════════════════════════════ */
            float correction = YawPID_Update(desired_yaw, mpu6050_yaw, dt);

            /* Debug output every 500ms (10 cycles at 20ms period) */
            debug_counter++;
            if (debug_counter >= 25) {
                debug_counter = 0;
                float yaw_err = desired_yaw - mpu6050_yaw;
                while (yaw_err > 180.0f) yaw_err -= 360.0f;
                while (yaw_err < -180.0f) yaw_err += 360.0f;
                
                debug_printf("[PID] Desired:%.2f Current:%.2f Error:%.2f | "
                    "P:%.1f I:%.1f D:%.1f Correction:%.1f | Cmd_L:%d Cmd_R:%d\r\n",
                    (double)desired_yaw, (double)mpu6050_yaw, (double)yaw_err,
                    (double)(yaw_pid.Kp * yaw_err),
                    (double)(yaw_pid.Ki * yaw_pid.error_integral),
                    (double)(yaw_pid.Kd * yaw_pid.error_prev),
                    (double)correction, cmd_left, cmd_right);
            }

            /* Apply correction symmetrically:
               - Positive correction: increase left motor, decrease right motor
               - Negative correction: decrease left motor, increase right motor
               
               This creates differential wheel speed to rotate the robot back to
               the desired heading while maintaining forward motion.
            */
            cmd_left  = (int16_t)(600.0f + correction);
            cmd_right = (int16_t)(600.0f - correction);

            /* Clamp motor commands to valid range [0, 999] */
            if (cmd_left > 999)  cmd_left = 999;
            if (cmd_left < 0)    cmd_left = 0;
            if (cmd_right > 999) cmd_right = 999;
            if (cmd_right < 0)   cmd_right = 0;

            Motor_SetSpeed(cmd_left, cmd_right);

        } else {
            /* Obstacle detected: stop and reset */
            speed_left  = 0.0f;
            speed_right = 0.0f;
            heading_initialized = false;
            YawPID_Reset();
            last_time = HAL_GetTick();  /* Reset time for next control cycle */
        }

        osDelay(20);
    }
    /* USER CODE END StartControlTask */
}

/* ══════════════════════════════════════════════════════════════════════════
   CanTX
   ══════════════════════════════════════════════════════════════════════════ */
void StartCanTX(void const * argument)
{
    /* USER CODE BEGIN StartCanTX */
    uCAN_MSG tx_frame;
    tx_frame.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
    tx_frame.frame.id     = 0x201;
    tx_frame.frame.dlc    = 8;
    
    debug_printf("\r\n=== CAN TX Task Started ===\r\n");

    for (;;)
    {
        memcpy(&tx_frame.frame.data0, &speed_left,  4);
        memcpy(&tx_frame.frame.data4, &speed_right, 4);

        uint8_t tx_status = CANSPI_Transmit(&tx_frame);
        can_tx_status = tx_status;  /* Debug: watch in STLink */
        if (tx_status) {
            can_tx_count++;  /* Debug counter */
            debug_printf("[CAN TX] Frame ID:0x%03X Status:%d Count:%lu Left:%.3f Right:%.3f\r\n",
                tx_frame.frame.id, tx_status, can_tx_count,
                (double)speed_left, (double)speed_right);
        } else {
            debug_printf("[CAN TX] FAILED! Status:%d\r\n", tx_status);
        }

        /* Gửi thông tin quay nếu có */
        if (last_turn_direction != 0) {
            uCAN_MSG turn_frame;
            turn_frame.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
            turn_frame.frame.id     = 0x202;  /* Frame riêng cho thông tin quay */
            turn_frame.frame.dlc    = 6;

            /* data0-1: turn_direction (int16_t) */
            int16_t turn_dir = last_turn_direction;
            memcpy(&turn_frame.frame.data0, &turn_dir, 2);

            /* data2-5: mpu6050_yaw (float) */
            float yaw_val = mpu6050_yaw;
            memcpy(&turn_frame.frame.data2, &yaw_val, 4);

            uint8_t turn_tx = CANSPI_Transmit(&turn_frame);
            can_tx_status = turn_tx;
            if (turn_tx) can_tx_count++;
            can_last_turn_yaw = yaw_val;  /* Debug: save yaw for watch */
            debug_printf("[CAN TX TURN] Dir:%d Yaw:%.2f Status:%d\r\n",
                last_turn_direction, (double)yaw_val, turn_tx);
            last_turn_direction = 0;  /* Reset sau khi gửi */
        }

        osDelay(500);
    }
    /* USER CODE END StartCanTX */
}

/* ══════════════════════════════════════════════════════════════════════════
   CanRX
   ══════════════════════════════════════════════════════════════════════════ */
void StartCanRX(void const * argument)
{
    /* USER CODE BEGIN StartCanRX */
    uCAN_MSG rx_frame;
    
    debug_printf("=== CAN RX Task Started ===\r\n");

    for (;;)
    {
        if (osSemaphoreWait(canRxSemaphoreHandle, osWaitForever) == osOK)
        {
            uint8_t rx_result = CANSPI_Receive(&rx_frame);
            can_rx_status = rx_result;  /* Debug: watch in STLink */
            if (rx_result) {
                can_rx_count++;  /* Debug counter */
                can_last_rx_id = rx_frame.frame.id;  /* Debug: track last ID */
                debug_printf("[CAN RX] ID:0x%03X DLC:%d Status:%d Count:%lu Data:", 
                    rx_frame.frame.id, rx_frame.frame.dlc, rx_result, can_rx_count);
                /* In ra 8 bytes dữ liệu */
                uint8_t *data_ptr = (uint8_t *)&rx_frame.frame.data0;
                for (int i = 0; i < 8; i++) {
                    debug_printf("%02X ", data_ptr[i]);
                }
                debug_printf("\r\n");
            } else {
                debug_printf("[CAN RX] FAILED! Status:%d\r\n", rx_result);
            }
            if (rx_frame.frame.id == 0x101)
            {
                memcpy(&target_velocity, &rx_frame.frame.data0, 4);
                memcpy(&target_angular,  &rx_frame.frame.data1, 4);
                debug_printf("[CMD] Velocity:%.3f Angular:%.3f\r\n",
                    (double)target_velocity, (double)target_angular);
            }
        }
    }
    /* USER CODE END StartCanRX */
}

/* ══════════════════════════════════════════════════════════════════════════
   SensorTask — chỉ lo HCSR04 + tránh vật cản, KHÔNG đọc IMU nữa
   ══════════════════════════════════════════════════════════════════════════ */
void StartSensorTask(void const * argument)
{
    /* USER CODE BEGIN StartSensorTask */
    Servo_SetAngle(90);
    osDelay(500);

    for (;;)
    {
        /*
         * FIX: Bỏ MPU6050_ReadAngles() ra khỏi đây.
         * IMU giờ chạy trong ImuTask riêng, không bao giờ bị block bởi
         * các osDelay(1000) phía dưới khi xử lý vật cản.
         */
        float dist_front = HCSR04_GetDistance();

        if (dist_front > 0.0f && dist_front < 25.0f) {
            obstacle_detected = true;
            Motor_SetSpeed(0, 0);
            osDelay(1000);

            Servo_SetAngle(180);
            osDelay(1000);
            float dist_left = HCSR04_GetDistance();

            Servo_SetAngle(0);
            osDelay(1000);
            float dist_right = HCSR04_GetDistance();

            Servo_SetAngle(90);
            osDelay(1000);

            if (dist_left > dist_right && dist_left > 30.0f) {
                Robot_TurnLeft();
            } else if (dist_right > dist_left && dist_right > 30.0f) {
                Robot_TurnRight();
            } else {
                Robot_TurnAround();
            }

            obstacle_detected = false;
        }

        osDelay(50);
    }
    /* USER CODE END StartSensorTask */
}

/* ══════════════════════════════════════════════════════════════════════════
   Application functions
   ══════════════════════════════════════════════════════════════════════════ */

void Servo_SetAngle(uint8_t angle)
{
    if (angle > 180) angle = 180;
    uint32_t pulse = 800 + ((uint32_t)angle * 70) / 9;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, pulse);
}

void Motor_SetSpeed(int16_t speed_left, int16_t speed_right)
{
    /* Only apply a small straight-line trim when both wheels move in the same direction.
       Do not offset one wheel when turning in place or when one side is zero. */
    const int16_t STRAIGHT_RIGHT_TRIM = 38;
    if (speed_left > 0 && speed_right > 0) {
        speed_right += STRAIGHT_RIGHT_TRIM;
    } else if (speed_left < 0 && speed_right < 0) {
        speed_right -= STRAIGHT_RIGHT_TRIM;
    }

    if (speed_left >= 0) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, speed_left);
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, -speed_left);
    }

    if (speed_right >= 0) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, speed_right);
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, -speed_right);
    }
}

static float NormalizeYaw(float angle)
{
    while (angle > 180.0f)  angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

static float GetStableYaw(void)
{
    float yaw1 = mpu6050_yaw;
    osDelay(100);
    float yaw2 = mpu6050_yaw;
    return NormalizeYaw((yaw1 + yaw2) * 0.5f);
}

static void CorrectYawToTarget(float target_yaw)
{
    const float ALIGN_THRESHOLD = 3.0f;
    const int16_t MAX_CORRECTION = 300;
    const uint32_t TIMEOUT_MS = 400;
    uint32_t start = HAL_GetTick();

    while (1) {
        float yaw_error = NormalizeYaw(target_yaw - mpu6050_yaw);
        if (fabsf(yaw_error) <= ALIGN_THRESHOLD) break;
        if ((HAL_GetTick() - start) >= TIMEOUT_MS) break;

        int16_t corr = (int16_t)(yaw_error * 4.0f);
        if (corr > 0) {
            if (corr < 60) corr = 60;
            if (corr > MAX_CORRECTION) corr = MAX_CORRECTION;
        } else {
            if (corr > -60) corr = -60;
            if (corr < -MAX_CORRECTION) corr = -MAX_CORRECTION;
        }

        /* Pivot-turn in place using opposite wheel directions for a more stable heading correction. */
        Motor_SetSpeed(corr, -corr);
        osDelay(20);
    }
    Motor_SetSpeed(0, 0);
}

/* Gửi frame thông tin quay ngay lập tức và cập nhật debug vars */
static void SendTurnFrame(int16_t turn_dir, float yaw_val)
{
    uCAN_MSG turn_frame;
    turn_frame.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
    turn_frame.frame.id     = 0x202;
    turn_frame.frame.dlc    = 6;

    memcpy(&turn_frame.frame.data0, &turn_dir, 2);
    memcpy(&turn_frame.frame.data2, &yaw_val, 4);

    uint8_t tx = CANSPI_Transmit(&turn_frame);
    can_tx_status = tx;
    if (tx) can_tx_count++;
    can_last_turn_yaw = yaw_val;
}

/* Xác định hướng quay từ yaw_delta (độ thay đổi yaw) */
int16_t GetTurnDirection(float yaw_delta)
{
    yaw_delta = NormalizeYaw(yaw_delta);

    /* Chấp nhận sai số rộng hơn cho MPU thấp chính xác */
    if (yaw_delta >  60.0f && yaw_delta < 120.0f) {
        return 90;   /* Quay phải */
    } else if (yaw_delta < -60.0f && yaw_delta > -120.0f) {
        return -90;  /* Quay trái */
    } else if (fabsf(yaw_delta) > 150.0f) {
        return 180;  /* Quay đầu */
    }
    return 0;  /* Không xác định */
}

void Robot_TurnLeft(void)
{
    yaw_before_turn = mpu6050_yaw;  /* Lưu yaw ban đầu */
    Motor_SetSpeed(-300, 300);   /* Quay tại chỗ: trái lùi, phải tiến */
    osDelay(300);
    Motor_SetSpeed(0, 0);
    osDelay(100);  /* Cho yaw ổn định hơn sau khi quay */
    float target_yaw = NormalizeYaw(yaw_before_turn - 90.0f);
    CorrectYawToTarget(target_yaw);
    float yaw_after = GetStableYaw();
    float yaw_delta = NormalizeYaw(yaw_after - yaw_before_turn);
    last_turn_direction = GetTurnDirection(yaw_delta);
    desired_yaw = target_yaw;
    /* Gửi CAN + log qua USART ngay khi xác định turn */
    if (last_turn_direction != 0) {
        SendTurnFrame(last_turn_direction, yaw_after);
        char uart_msg[80];
        int len = sprintf(uart_msg, "[TURN] dir=%d yaw=%.2f\r\n", last_turn_direction, yaw_after);
        HAL_UART_Transmit(&huart1, (uint8_t*)uart_msg, len, 100);
        last_turn_direction = 0; /* tránh CanTX gửi lại */
    }
}

void Robot_TurnRight(void)
{
    yaw_before_turn = mpu6050_yaw;  /* Lưu yaw ban đầu */
    Motor_SetSpeed(300, -300);   /* Quay tại chỗ: trái tiến, phải lùi */
    osDelay(300);
    Motor_SetSpeed(0, 0);
    osDelay(100);  /* Cho yaw ổn định hơn sau khi quay */
    float target_yaw = NormalizeYaw(yaw_before_turn + 90.0f);
    CorrectYawToTarget(target_yaw);
    float yaw_after = GetStableYaw();
    float yaw_delta = NormalizeYaw(yaw_after - yaw_before_turn);
    last_turn_direction = GetTurnDirection(yaw_delta);
    desired_yaw = target_yaw;
    if (last_turn_direction != 0) {
        SendTurnFrame(last_turn_direction, yaw_after);
        char uart_msg[80];
        int len = sprintf(uart_msg, "[TURN] dir=%d yaw=%.2f\r\n", last_turn_direction, yaw_after);
        HAL_UART_Transmit(&huart1, (uint8_t*)uart_msg, len, 100);
        last_turn_direction = 0; /* tránh CanTX gửi lại */
    }
}

void Robot_TurnAround(void)
{
    yaw_before_turn = mpu6050_yaw;  /* Lưu yaw ban đầu */
    Motor_SetSpeed(300, -300);   /* Quay tại chỗ 180° */
    osDelay(600);
    Motor_SetSpeed(0, 0);
    osDelay(100);  /* Cho yaw ổn định hơn sau khi quay */
    float target_yaw = NormalizeYaw(yaw_before_turn + 180.0f);
    CorrectYawToTarget(target_yaw);
    float yaw_after = GetStableYaw();
    float yaw_delta = NormalizeYaw(yaw_after - yaw_before_turn);
    last_turn_direction = GetTurnDirection(yaw_delta);
    desired_yaw = target_yaw;
    if (last_turn_direction != 0) {
        SendTurnFrame(last_turn_direction, yaw_after);
        char uart_msg[80];
        int len = sprintf(uart_msg, "[TURN] dir=%d yaw=%.2f\r\n", last_turn_direction, yaw_after);
        HAL_UART_Transmit(&huart1, (uint8_t*)uart_msg, len, 100);
        last_turn_direction = 0; /* tránh CanTX gửi lại */
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_0)
    {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_SET) {
            __HAL_TIM_SET_COUNTER(&htim5, 0);
            HAL_TIM_Base_Start(&htim5);
        } else {
            HAL_TIM_Base_Stop(&htim5);
            echo_time = __HAL_TIM_GET_COUNTER(&htim5);
            echo_done = true;
        }
    }
}

float HCSR04_GetDistance(void)
{
    echo_done = false;

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
    for (volatile int i = 0; i < 200; i++) { __NOP(); }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

    uint32_t start_tick = osKernelSysTick();
    while (echo_done == false)
    {
        if ((osKernelSysTick() - start_tick) > 30) {
            return 999.0f;
        }
        osDelay(1);
    }

    float distance = (echo_time * 0.0343f) / 2.0f;
    return distance;
}
=======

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

	        // --- TRẠM GÁC 1: Báo cáo trước khi chui vào hàm gửi ---
	        char log_start[] = ">> Dang chuan bi gui CAN...\n";
	       HAL_UART_Transmit(&huart1, (uint8_t*)log_start, strlen(log_start), 100);

	       // Lấy chìa khóa trước khi gửi
	        uint8_t tx_status = CANSPI_Transmit(&tx_frame);
	              // IN CON SỐ TRẠNG THÁI THỰC TẾ RA MÀN HÌNH
	       char tx_log[60];
	      sprintf(tx_log, "[CAN TX] Ma trang thai tra ve: %d\n", tx_status);
	       HAL_UART_Transmit(&huart1, (uint8_t*)tx_log, strlen(tx_log), 100);
	        //--- TRẠM GÁC 2: Nếu thoát ra được hàm gửi thì in dòng này ---
	       char log_end[] = "<< Da thoat khoi ham gui!\n";
	       HAL_UART_Transmit(&huart1, (uint8_t*)log_end, strlen(log_end), 100);

	        // In kết quả
		  }
	        //osDelay(5000); // Tạm giãn thời gian ra 50ms cho dễ nhìn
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
    Motor_SetSpeed(0,999); // Trái lùi, Phải tiến
    osDelay(300);              // Tùy chỉnh osDelay để ra góc rẽ 90 độ
    Motor_SetSpeed(0, 0);
}

void Robot_TurnRight() {
    Motor_SetSpeed(999,0); // Trái tiến, Phải lùi
    osDelay(300);
    Motor_SetSpeed(0, 0);
}

void Robot_TurnAround() {
    Motor_SetSpeed(999, 0);
    osDelay(600);              // Xoay 180 độ
    Motor_SetSpeed(0, 0);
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
/* USER CODE END Application */
>>>>>>> 3faaadd85c5af9eca4ef6b0895f32306aa979a87
