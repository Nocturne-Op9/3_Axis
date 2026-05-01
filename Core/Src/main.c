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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "stdlib.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    uint32_t arr_slow;
    uint32_t arr_fast;
//    uint32_t ramp_steps;

    uint32_t total_steps;
    uint32_t arr_cur;

    uint32_t diff;         // slow-fast
} Ramp_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define STEPS_PER_REV   (1600U)

#define BELT_PITCH_MM        (3.0f)    // GT2면 2.0mm
#define PULLEY_TEETH         (20.0f)   // 예: 20T, 30T 등
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

TIM_HandleTypeDef htim9;

UART_HandleTypeDef huart3;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for myTask02 */
osThreadId_t myTask02Handle;
const osThreadAttr_t myTask02_attributes = {
  .name = "myTask02",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
// 현재 좌표 저장 및 이동 플래그
volatile int32_t cur_x_mm = 0;
volatile int32_t cur_y_mm = 0;
volatile int32_t cur_z_mm = 0;

volatile int32_t pending_dx_mm = 0;
volatile int32_t pending_dy_mm = 0;
volatile int32_t pending_dz_mm = 0;

volatile uint8_t move_in_progress = 0;

/*가속을 위한 변수*/
volatile Ramp_t ramp_x = { .arr_slow=199, .arr_fast=199};	// , .ramp_steps=400

// UART 좌표 통신 =======================================
static uint8_t  rx_ch;

static char     rx_line[64];
static uint32_t rx_idx = 0;

/* 파싱된 좌표 전달용 */
volatile int32_t uart_x, uart_y, uart_z;
volatile uint8_t uart_cmd_ready = 0;

/*===========직선 보간용 변수=============*/
volatile uint32_t linear_total_steps = 0;
volatile uint32_t linear_step_index = 0;

volatile uint32_t linear_sx = 0;
volatile uint32_t linear_sy = 0;
volatile uint32_t linear_sz = 0;

volatile int32_t err_x = 0;
volatile int32_t err_y = 0;
volatile int32_t err_z = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM9_Init(void);
void StartDefaultTask(void *argument);
void StartTask02(void *argument);

/* USER CODE BEGIN PFP */
static inline uint32_t mm_to_steps(float mm);

// 가속 함수
static inline void tim_set_arr_ccr50(TIM_HandleTypeDef *htim, uint32_t arr);

// 최적화
static inline void ramp_prepare(volatile Ramp_t *r, uint32_t total_steps);
static inline void ramp_update_fast(volatile Ramp_t *r, uint32_t step_now, TIM_HandleTypeDef *htim);

// 동작 정리
static void WaitMoveDone(void);
void PickAndPlace_mm(int32_t pick_x, int32_t pick_y, int32_t place_x, int32_t place_y);

// 직선 보간
void MoveLinearXYZ_mm(int32_t x_mm, int32_t y_mm, int32_t z_mm);
static inline void STEP_PULSE(GPIO_TypeDef *port, uint16_t pin);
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_USART3_UART_Init();
  MX_TIM9_Init();
  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart3, &rx_ch, 1);
  // Y1
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_RESET);  // ena
  // Y2
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_2, GPIO_PIN_RESET);  // ena
  // X
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_RESET);  // ena
  // Z
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_6, GPIO_PIN_RESET);  // ena

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of myTask02 */
  myTask02Handle = osThreadNew(StartTask02, NULL, &myTask02_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM9 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM9_Init(void)
{

  /* USER CODE BEGIN TIM9_Init 0 */

  /* USER CODE END TIM9_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM9_Init 1 */

  /* USER CODE END TIM9_Init 1 */
  htim9.Instance = TIM9;
  htim9.Init.Prescaler = 15;
  htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim9.Init.Period = 1999;
  htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim9.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim9) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim9, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim9) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 999;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim9, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM9_Init 2 */

  /* USER CODE END TIM9_Init 2 */
  HAL_TIM_MspPostInit(&htim9);

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0|GPIO_PIN_5|GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12|GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA0 PA5 PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PD12 PD0 PD1 PD3
                           PD4 PD5 PD6 PD7 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : PG2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pin : PB8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* x,y 좌표 자유롭게 이동*/
static inline uint32_t mm_to_steps(float mm)
{
    const float mm_per_rev   = (BELT_PITCH_MM * PULLEY_TEETH);
    const float steps_per_mm = ((float)STEPS_PER_REV) / mm_per_rev;
    float steps_f = mm * steps_per_mm;

    uint32_t steps = (uint32_t)(steps_f + 0.5f);
    if (steps == 0) steps = 1;
    return steps;
}

// 가속 함수
static inline void tim_set_arr_ccr50(TIM_HandleTypeDef *htim, uint32_t arr)
{
    __HAL_TIM_SET_AUTORELOAD(htim, arr);
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, arr/2); // 50% 듀티
//    __HAL_TIM_SET_COUNTER(htim, 0);  // 위상 튐 현상 발생할 수 있기 떄문에 주석 처리
}

// ====== 램프 준비: 이동 시작 시 1회만 계산 ======
static inline void ramp_prepare(volatile Ramp_t *r, uint32_t total_steps)
{
	r->total_steps = total_steps;
	r->arr_cur = r->arr_slow;
	r->diff = (r->arr_slow > r->arr_fast) ? (r->arr_slow - r->arr_fast) : 0U;
}

// ====== 램프 업데이트(고속): ISR에서 호출, 나눗셈 없음 ======
static inline void ramp_update_fast(volatile Ramp_t *r, uint32_t step_now, TIM_HandleTypeDef *htim)
{
    const uint32_t N = r->total_steps;
    if (N == 0U) return;
    uint32_t arr;
	uint32_t half = N / 2U;
	if (half == 0U) {
		arr = r->arr_slow;
	}
	else if (step_now <= half) {
		// 전반부: 가속 slow -> fast
		uint32_t t_q16 = (step_now << 16) / half;

		uint32_t t2 = (t_q16 * t_q16) >> 16;
		uint32_t term = (3U << 16) - (2U * t_q16);
		uint32_t s_q16 = (t2 * term) >> 16;

		arr = r->arr_slow - ((r->diff * s_q16) >> 16);
	}
	else {
		// 후반부: 감속 fast -> slow
		uint32_t remain = N - step_now;
		uint32_t t_q16 = (remain << 16) / half;

		uint32_t t2 = (t_q16 * t_q16) >> 16;
		uint32_t term = (3U << 16) - (2U * t_q16);
		uint32_t s_q16 = (t2 * term) >> 16;

		arr = r->arr_slow - ((r->diff * s_q16) >> 16);
	}

    if (arr != r->arr_cur) {
        r->arr_cur = arr;
        tim_set_arr_ccr50(htim, arr);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == huart3.Instance)
    {
        char c = (char)rx_ch;

        if (c == '\r') {
            // ignore
        }
        else if (c == '\n')
        {
            rx_line[rx_idx] = '\0';
            rx_idx = 0;

            // 여기서 파싱은 "가볍게"만 하고, 실제 MoveTo는 Task에서 처리 권장
            int32_t x,y,z;
            // 포맷: G x y z
            if (sscanf(rx_line, "G %ld %ld %ld", &x, &y, &z) == 3)
            {
                uart_x = x; uart_y = y; uart_z = z;
                uart_cmd_ready = 1;
            }
        }
        else
        {
            if (rx_idx < (sizeof(rx_line) - 1)) {
                rx_line[rx_idx++] = c;
            } else {
                // overflow 방지: 리셋
                rx_idx = 0;
            }
        }

        // 다음 바이트 재수신
        HAL_UART_Receive_IT(&huart3, &rx_ch, 1);
    }
}
/********************************************/
static void WaitMoveDone(void)
{
    while (move_in_progress) {
//        update_motion_done();
        osDelay(1);
    }
}

void PickAndPlace_mm(int32_t pick_x, int32_t pick_y, int32_t place_x, int32_t place_y)
{
    int32_t safe_z  = 30;   // 이동 중 안전 높이
    int32_t pick_z  = 0;    // 흡착 높이
    int32_t place_z = 10;   // 적재 높이

    // 1. 픽업 위치 상단 이동
    MoveLinearXYZ_mm(pick_x, pick_y, safe_z);
    WaitMoveDone();
    osDelay(100);

    // 2. 픽업 위치로 하강
    MoveLinearXYZ_mm(pick_x, pick_y, pick_z);
    WaitMoveDone();

    // 3. 흡착 ON
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    osDelay(300);

    // 4. 상승
    MoveLinearXYZ_mm(pick_x, pick_y, safe_z);
    WaitMoveDone();
    osDelay(100);

    // 5. 적재 위치 상단 이동
    MoveLinearXYZ_mm(place_x, place_y, safe_z);
    WaitMoveDone();
    osDelay(100);

    // 6. 적재 높이로 하강
    MoveLinearXYZ_mm(place_x, place_y, place_z);
    WaitMoveDone();

    // 7. 흡착 OFF
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    osDelay(300);

    // 8. 다시 안전 높이로 상승
    MoveLinearXYZ_mm(place_x, place_y, safe_z);
    WaitMoveDone();
}
/********************************************/
/*직선보간*/
void MoveLinearXYZ_mm(int32_t x_mm, int32_t y_mm, int32_t z_mm)
{
    if (move_in_progress) return;

    int32_t dx = x_mm - cur_x_mm;
    int32_t dy = y_mm - cur_y_mm;
    int32_t dz = z_mm - cur_z_mm;

    uint32_t abs_dx = (dx >= 0) ? (uint32_t)dx : (uint32_t)(-dx);
    uint32_t abs_dy = (dy >= 0) ? (uint32_t)dy : (uint32_t)(-dy);
    uint32_t abs_dz = (dz >= 0) ? (uint32_t)dz : (uint32_t)(-dz);

    linear_sx = mm_to_steps((float)abs_dx);
    linear_sy = mm_to_steps((float)abs_dy);
    linear_sz = mm_to_steps((float)abs_dz);

    if (dx == 0) linear_sx = 0;
    if (dy == 0) linear_sy = 0;
    if (dz == 0) linear_sz = 0;

    linear_total_steps = linear_sx;
    if (linear_sy > linear_total_steps) linear_total_steps = linear_sy;
    if (linear_sz > linear_total_steps) linear_total_steps = linear_sz;

    if (linear_total_steps == 0) return;

    // 방향 설정
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_5, (dx > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    if (dy > 0) {
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_3, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_3, GPIO_PIN_RESET);
    }

    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_7, (dz > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    linear_step_index = 0;

    err_x = 0;
    err_y = 0;
    err_z = 0;

    pending_dx_mm = dx;
    pending_dy_mm = dy;
    pending_dz_mm = dz;

    move_in_progress = 1;

    ramp_prepare(&ramp_x, linear_total_steps);

    // S-curve 시작 속도 적용
    tim_set_arr_ccr50(&htim9, ramp_x.arr_cur);

    // TIM4를 직선 보간용 기준 타이머로 사용
    HAL_TIM_Base_Start_IT(&htim9);
}

static inline void STEP_PULSE(GPIO_TypeDef *port, uint16_t pin)
{
    port->BSRR = pin;              // HIGH
    for (volatile int i = 0; i < 30; i++);	// 30->80 변경시 안정될 수 있음
    port->BSRR = ((uint32_t)pin << 16); // LOW
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
	  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET); // pump off
	  osDelay(3000);
	  PickAndPlace_mm(0, 100, 240, 273);
	  osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the myTask02 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
  /* Infinite loop */
  for(;;)
  {
	  osDelay(1);
  }
  /* USER CODE END StartTask02 */
}

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  if (htim->Instance == TIM9 && move_in_progress)
  {
      linear_step_index++;

      /* X축 Bresenham */
      err_x += linear_sx;
      if (err_x >= linear_total_steps) {
          STEP_PULSE(GPIOD, GPIO_PIN_12);
          err_x -= linear_total_steps;
      }

      /* Y축 Bresenham */
      err_y += linear_sy;
      if (err_y >= linear_total_steps) {
          STEP_PULSE(GPIOA, GPIO_PIN_6);
          STEP_PULSE(GPIOA, GPIO_PIN_0);
          err_y -= linear_total_steps;
      }

      /* Z축 Bresenham */
      err_z += linear_sz;
      if (err_z >= linear_total_steps) {
          STEP_PULSE(GPIOA, GPIO_PIN_5);
          err_z -= linear_total_steps;
      }

      ramp_update_fast(&ramp_x, linear_step_index, &htim9);

      if (linear_step_index >= linear_total_steps && err_x == 0 && err_y == 0 && err_z == 0)
      {
          HAL_TIM_Base_Stop_IT(&htim9);

          move_in_progress = 0;

          cur_x_mm += pending_dx_mm;
          cur_y_mm += pending_dy_mm;
          cur_z_mm += pending_dz_mm;

          pending_dx_mm = 0;
          pending_dy_mm = 0;
          pending_dz_mm = 0;
      }

      return;
  }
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
