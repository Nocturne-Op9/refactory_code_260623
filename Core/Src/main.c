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
#include "string.h"
#include "math.h"
#include "xyz_motion.h"
#include "tray_loader.h"
#include "rejector.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define UART_RX_LINE_SIZE 64	// data size

#define UART_TX_QUEUE_SIZE   8
#define UART_TX_MSG_SIZE     16
/* =========================================================
 * Load rail / tray tracking distance setting
 * =========================================================
 * load rail motor 1 rev = 84 mm
 * step driver setting   = 1600 step/rev
 *
 * 1 step 이동거리 = 84 / 1600 = 0.0525 mm
 *
 * PC9 포토센서 최초 감지 지점에서
 * 트레이가 475 mm 이동하면 직교로봇 Y축 기준 0 위치에 도달
 */
#define LOAD_RAIL_STEPS_PER_REV        1600.0f
#define LOAD_RAIL_MM_PER_REV           84.0f
#define LOAD_RAIL_MM_PER_STEP          (LOAD_RAIL_MM_PER_REV / LOAD_RAIL_STEPS_PER_REV)

#define SENSOR_TO_ROBOT_Y0_MM          475.0f
#define SENSOR_TO_ROBOT_Y0_STEPS       9048U

/*
 * TIM4: PSC=15, ARR=999 기준
 * 1 MHz / (999 + 1) = 1000 step/s
 *
 * load rail speed = 1000 / 1600 * 84 = 52.5 mm/s
 * 직교로봇 Y축도 같은 속도로 움직이기 위한 TIM2 ARR
 */
#define TRAY_TRACK_TIM2_ARR            713U

/* 적재 동작 좌표 */
// 1번 적재
#define PLACE_X_MM                     238
#define PLACE_READY_Y_MM               0
#define PLACE_TRACK_END_Y_MM           50
#define SAFE_Z_MM                      57
#define PLACE_Z_MM                     12

// 2번 적재
#define TRAY_SLOT_PITCH_MM             60.0f
#define TRAY_SLOT_PITCH_STEPS          ((uint32_t)(TRAY_SLOT_PITCH_MM / LOAD_RAIL_MM_PER_STEP + 0.5f))

#define PLACE_APPROACH_Y_MM            20
#define PLACE_DROP_START_Y_MM          50
#define PLACE_DROP_END_Y_MM            60
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim9;
TIM_HandleTypeDef htim11;

UART_HandleTypeDef huart3;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for myTask02 */
osThreadId_t myTask02Handle;
const osThreadAttr_t myTask02_attributes = {
  .name = "myTask02",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for myTask03 */
osThreadId_t myTask03Handle;
const osThreadAttr_t myTask03_attributes = {
  .name = "myTask03",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for myTask04 */
osThreadId_t myTask04Handle;
const osThreadAttr_t myTask04_attributes = {
  .name = "myTask04",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
volatile uint8_t target_valid   = 0;   // 적재용 좌표 저장 완료

/*UART 변수*/
volatile uint8_t rx_ch = 0;
volatile char rx_line[UART_RX_LINE_SIZE];
volatile uint16_t rx_idx;

volatile int32_t uart_x;
volatile int32_t uart_y;
volatile int32_t uart_z;

volatile uint8_t uart_xyz_ready = 0;
volatile uint8_t uart_rx_overflow = 0;
volatile uint8_t uart_parse_error = 0;

// 임시
volatile uint8_t place_count = 0;

volatile uint8_t robot_sequence_busy = 0;
volatile uint8_t uart_cmd_rejected = 0;

volatile uint8_t sensor1_tx_pending = 0;
volatile uint32_t sensor1_tx_due_tick = 0;

/**********************************/
/* UART 수신 */
volatile int32_t uart_cmd = 0;
volatile uint8_t uart_loader_ready = 0;

volatile uint8_t uart_tx_busy = 0;
volatile uint8_t uart_tx_wr = 0;
volatile uint8_t uart_tx_rd = 0;
volatile uint8_t uart_tx_count = 0;

char uart_tx_queue[UART_TX_QUEUE_SIZE][UART_TX_MSG_SIZE];
uint16_t uart_tx_len[UART_TX_QUEUE_SIZE];


volatile uint8_t internal_loader_cycle_req = 0;

/* 리젝터 요청 플래그 */
volatile uint8_t request_stepper = 0;
volatile uint8_t first_product_detected = 0;


/* =========================================================
 * Tray distance tracking variables
 * =========================================================
 * PC9 포토센서 감지 순간 tray_step_count = 0
 * 이후 TIM4 펄스마다 tray_step_count 증가
 */
volatile uint8_t tray_tracking_valid = 0;
volatile uint32_t tray_step_count = 0;
volatile uint8_t tray_y0_reached = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM9_Init(void);
static void MX_TIM11_Init(void);
static void MX_USART3_UART_Init(void);
void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartTask03(void *argument);
void StartTask04(void *argument);

/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef UART_Send_IT(const char *msg);
static void UART_TxKick(void);

static void TrayTrack_ResetDistance(void);
static uint32_t TrayTrack_GetStepCount(void);
static float TrayTrack_GetMoveMm(void);
static uint8_t TrayTrack_HasReachedStep(uint32_t target_step);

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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM9_Init();
  MX_TIM11_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart3, (uint8_t *)&rx_ch, 1);
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_RESET);  // Y1 ena
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_2, GPIO_PIN_RESET);  // Y2 ena
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_RESET);  // X ena
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_6, GPIO_PIN_RESET);  // Z ena

  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_0, GPIO_PIN_SET);	 // pump off

	// confirm rail
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET); // ena
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);	 // dir
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

	// load rail
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);	 // ena
	HAL_GPIO_WritePin(GPIOF, GPIO_PIN_4, GPIO_PIN_RESET);	 // dir
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
	HAL_TIM_Base_Start_IT(&htim4);

	XYZ_Init();			// xyz_motion
	TrayLoader_Init(); 	// tray_loader
	Rejector_Init();	// rejector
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

  /* creation of myTask03 */
  myTask03Handle = osThreadNew(StartTask03, NULL, &myTask03_attributes);

  /* creation of myTask04 */
  myTask04Handle = osThreadNew(StartTask04, NULL, &myTask04_attributes);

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
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 15;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 1999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 999;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 15;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 1999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 15;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 499;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 15;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 499;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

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
  * @brief TIM11 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM11_Init(void)
{

  /* USER CODE BEGIN TIM11_Init 0 */

  /* USER CODE END TIM11_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM11_Init 1 */

  /* USER CODE END TIM11_Init 1 */
  htim11.Instance = TIM11;
  htim11.Init.Prescaler = 15;
  htim11.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim11.Init.Period = 1999;
  htim11.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim11.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim11) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim11) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 999;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim11, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM11_Init 2 */

  /* USER CODE END TIM11_Init 2 */
  HAL_TIM_MspPostInit(&htim11);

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4|GPIO_PIN_6|GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_4|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0|GPIO_PIN_5|GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2|GPIO_PIN_13|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_0|GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12|GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pins : PE4 PE6 PE11 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_6|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PF4 PF8 PF9 PF13 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : PA0 PA5 PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB2 PB13 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_13|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PG0 PG2 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pins : PD12 PD0 PD1 PD3
                           PD4 PD5 PD6 PD7 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : PC8 PC9 PC10 PC11 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
    	char c = (char)rx_ch;

    	if(c == 'f')
		{
			first_product_detected = 1;
		}
    	else if (c == 'd')
		{
			request_stepper = 1;
		}
		else if (c == 'n')
		{
			request_stepper = 0;
		}

		else if (c == '\r')
        {
            // 무시
        }
        else if (c == '\n')
        {
            if (rx_idx > 0)
            {
                rx_line[rx_idx] = '\0';
                rx_idx = 0;

                long x, y, z;
                int32_t cmd;

                if (sscanf((const char *)rx_line, "G %ld %ld %ld", &x, &y, &z) == 3)
                {
                    if ((robot_sequence_busy == 0) && (uart_xyz_ready == 0))
                    {
                        uart_x = (int32_t)x;
                        uart_y = (int32_t)y;
                        uart_z = (int32_t)z;
                        uart_xyz_ready = 1;
                        UART_Send_IT("ACK\r\n");
                    }
                    else
                    {
                        uart_cmd_rejected = 1;
                        UART_Send_IT("BUSY\r\n");
                    }
                }
                else if (sscanf((const char *)rx_line, "%ld", &cmd) == 1)
                {
                    if ((uart_loader_ready == 0) && (TrayLoader_IsBusy() == 0))
                    {
                        uart_cmd = cmd;
                        uart_loader_ready = 1;
                    }
                    else
                    {
                        uart_cmd_rejected = 1;
                        UART_Send_IT("LBUSY\r\n");
                    }
                }
                else
                {
                    uart_parse_error = 1;
                }
            }
        }
        else
        {
            if (rx_idx < (UART_RX_LINE_SIZE - 1))
            {
                rx_line[rx_idx++] = c;
            }
            else
            {
                rx_idx = 0;
                uart_rx_overflow = 1;
            }
        }

        HAL_UART_Receive_IT(&huart3, (uint8_t *)&rx_ch, 1);
    }
}

static void UART_TxKick(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if ((uart_tx_busy == 0) && (uart_tx_count > 0))
    {
        uart_tx_busy = 1;
        char *msg = uart_tx_queue[uart_tx_rd];
        uint16_t len = uart_tx_len[uart_tx_rd];
        HAL_StatusTypeDef ret = HAL_UART_Transmit_IT(&huart3, (uint8_t *)msg, len);

        if (ret != HAL_OK)
        {
            uart_tx_busy = 0;
        }
    }
    __set_PRIMASK(primask);
}

static HAL_StatusTypeDef UART_Send_IT(const char *msg)
{
    if (msg == NULL)
    {
        return HAL_ERROR;
    }

    uint16_t len = (uint16_t)strlen(msg);

    if (len == 0)
    {
        return HAL_ERROR;
    }

    if (len >= UART_TX_MSG_SIZE)
    {
        len = UART_TX_MSG_SIZE - 1;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (uart_tx_count >= UART_TX_QUEUE_SIZE)
    {
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }

    memcpy(uart_tx_queue[uart_tx_wr], msg, len);
    uart_tx_queue[uart_tx_wr][len] = '\0';
    uart_tx_len[uart_tx_wr] = len;

    uart_tx_wr++;
    if (uart_tx_wr >= UART_TX_QUEUE_SIZE)
    {
        uart_tx_wr = 0;
    }

    uart_tx_count++;

    __set_PRIMASK(primask);

    UART_TxKick();

    return HAL_OK;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        if (uart_tx_count > 0)
        {
            uart_tx_rd++;
            if (uart_tx_rd >= UART_TX_QUEUE_SIZE)
            {
                uart_tx_rd = 0;
            }

            uart_tx_count--;
        }

        uart_tx_busy = 0;

        __set_PRIMASK(primask);

        UART_TxKick();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        uart_tx_busy = 0;

        __set_PRIMASK(primask);

        UART_TxKick();

        HAL_UART_Receive_IT(&huart3, (uint8_t *)&rx_ch, 1);
    }
}

static void TrayTrack_ResetDistance(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    tray_step_count = 0;
    tray_tracking_valid = 1;
    tray_y0_reached = 0;

    __set_PRIMASK(primask);
}

/*
 * 현재 TIM4 step count 읽기
 */
static uint32_t TrayTrack_GetStepCount(void)
{
    uint32_t count;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    count = tray_step_count;

    __set_PRIMASK(primask);

    return count;
}

/*
 * 현재 트레이 이동거리[mm] 계산
 */
static float TrayTrack_GetMoveMm(void)		// 디버깅용 사용 x
{
    uint32_t count = TrayTrack_GetStepCount();

    return ((float)count * LOAD_RAIL_MM_PER_STEP);
}

/*
 * 특정 step 이상 이동했는지 확인
 */
static uint8_t TrayTrack_HasReachedStep(uint32_t target_step)
{
    uint8_t reached = 0;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (tray_tracking_valid && tray_step_count >= target_step)
    {
        reached = 1;
    }

    __set_PRIMASK(primask);

    return reached;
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
	osDelay(3000);
	MoveToXYZ_mm(100, 0, 50);	// initial position
	while(XYZ_IsBusy())
	{
	  osDelay(1);
	}
	UART_Send_IT("1\r\n");		// 초기 위치 알림
  /* Infinite loop */
  for(;;)
  {

	  if(uart_xyz_ready && robot_sequence_busy == 0)
	  {
		  int32_t x, y, z;

		  uint32_t primask = __get_PRIMASK();
		  __disable_irq();

		  x = uart_x;
		  y = uart_y;
		  z = uart_z;
		  uart_xyz_ready = 0;
		  robot_sequence_busy = 1;

		  __set_PRIMASK(primask);

		  MoveToXYZ_mm(x, y, 10);
		  while(XYZ_IsBusy())
		  {
			  osDelay(1);
		  }
		  UART_Send_IT("2\r\n");	// 수신 좌표로 이동

		  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_0, GPIO_PIN_RESET);	// pump on
		  MoveToXYZ_mm(x, y, 0);
		  while(XYZ_IsBusy())
		  {
			  osDelay(1);
		  }
		  UART_Send_IT("3\r\n");	// 흡착중

		  osDelay(10);

		  MoveToXYZ_mm(x, y, 57);
		  while(XYZ_IsBusy())
		  {
			  osDelay(1);
		  }
		  UART_Send_IT("4\r\n");	// 흡착 완료 -> openrb 각도 초기화 '0'
		  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);	// confirm rail restart

		  MoveToXYZ_mm(240, 0, 57);	// 트레이와 동일 선상에 도착
		  while(XYZ_IsBusy())
		  {
			  osDelay(1);
		  }
		  UART_Send_IT("5\r\n");	// 트레이와 x 좌표 동기화

		  /************ 실시간 추적 ************/
		  while(tray_tracking_valid == 0)
		  {
			  osDelay(1);
		  }
		  while(TrayTrack_HasReachedStep(SENSOR_TO_ROBOT_Y0_STEPS) == 0)
		  {
			  osDelay(1);
		  }

		  tray_y0_reached = 1;
		  MoveToXYZ_ConstSpeed_mm(240, 50, 12, TRAY_TRACK_TIM2_ARR);
		  while(XYZ_IsBusy())
		  {
			  osDelay(1);
		  }

		  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_0, GPIO_PIN_SET);
//		  osDelay(300);

		  MoveToXYZ_ConstSpeed_mm(240, 60, 12, TRAY_TRACK_TIM2_ARR);
		  uint8_t pump_off_done = 0;
		  uint32_t track_move_start_tick = HAL_GetTick();

		  while(XYZ_IsBusy())
		  {
			  if (pump_off_done == 0)
			  {
				  if ((HAL_GetTick() - track_move_start_tick) >= 80U)
				  {
					  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_0, GPIO_PIN_SET);  // pump off
					  pump_off_done = 1;
					  UART_Send_IT("6\r\n");  // 적재중
				  }
			  }

			  osDelay(1);
		  }

//		  if (pump_off_done == 0)
//		  {
//		      HAL_GPIO_WritePin(GPIOG, GPIO_PIN_0, GPIO_PIN_SET);
//		  }

//		  MoveToXYZ_ConstSpeed_mm(240, 65, 20, TRAY_TRACK_TIM2_ARR);
		  MoveToXYZ_mm(240, 60, 20);
		  while(XYZ_IsBusy())
		  {
			  osDelay(1);
		  }

		  MoveToXYZ_mm(100, 0, 50);
		  while(XYZ_IsBusy())
		  {
			  osDelay(1);
		  }

//		  MoveToXYZ_ConstSpeed_mm(237, 200, 57, 713);
//		  UART_Send_IT("6\r\n");	// 적재중
//		  while (XYZ_IsBusy())
//		  {
//		      /*
//		       * 이 구간에서 로봇 Y축과 트레이가 같은 속도로 이동
//		       * 필요하면 일정 시간 후 Z축 하강 또는 특정 위치에서 하강
//		       */
//		      osDelay(1);
//		  }
		  MoveToXYZ_mm(100, 0, 50);	// initial position
		  UART_Send_IT("7\r\n");	// 초기 위치 복귀
		  while(XYZ_IsBusy())
		  {
			  osDelay(1);
		  }

		  robot_sequence_busy = 0;
	  }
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
	GPIO_PinState pc8_prev_stable = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8);
	GPIO_PinState pc8_last_sample = pc8_prev_stable;
	uint32_t pc8_last_change_tick = HAL_GetTick();
	uint32_t pc8_last_tx_tick = 0;

	GPIO_PinState pc9_prev_stable = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_9);
	GPIO_PinState pc9_last_sample = pc9_prev_stable;
	uint32_t pc9_last_change_tick = HAL_GetTick();
	uint32_t pc9_last_tx_tick = 0;

//	GPIO_PinState pc10_prev_stable = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_10);
//	GPIO_PinState pc10_last_sample = pc10_prev_stable;
//	uint32_t pc10_last_change_tick = HAL_GetTick();
//	uint32_t pc10_last_tx_tick = 0;
  /* Infinite loop */
  for(;;)
  {
	  GPIO_PinState pc8_now = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8);
	  GPIO_PinState pc9_now = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_9);
//	  GPIO_PinState pc10_now = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_10);

	  uint32_t now_tick = HAL_GetTick();

	  if (pc8_now != pc8_last_sample)
	  {
		  pc8_last_sample = pc8_now;
		  pc8_last_change_tick = now_tick;
	  }
	  if ((now_tick - pc8_last_change_tick) >= 10U)
	  {
		  if (pc8_now != pc8_prev_stable)
		  {
			  pc8_prev_stable = pc8_now;

			  if (pc8_prev_stable == GPIO_PIN_RESET)
			  {
				  if ((now_tick - pc8_last_tx_tick) >= 200U)
				  {
					  HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);

					  sensor1_tx_pending = 1;
					  sensor1_tx_due_tick = now_tick + 2000U;	// 2초

					  pc8_last_tx_tick = now_tick;
				  }
			  }
		  }
	  }
	  if(sensor1_tx_pending)
	  {
		  if((int32_t)(now_tick - sensor1_tx_due_tick) >= 0)
		  {
			  UART_Send_IT("0\r\n");
			  sensor1_tx_pending = 0;
		  }
	  }

	  if (pc9_now != pc9_last_sample)
	  {
		  pc9_last_sample = pc9_now;
		  pc9_last_change_tick = now_tick;
	  }
	  if ((now_tick - pc9_last_change_tick) >= 10U)
	  {
		  if (pc9_now != pc9_prev_stable)
		  {
			  pc9_prev_stable = pc9_now;

			  if (pc9_prev_stable == GPIO_PIN_RESET)
			  {
				  if ((now_tick - pc9_last_tx_tick) >= 200U)
				  {
					  TrayTrack_ResetDistance();
					  pc9_last_tx_tick = now_tick;
				  }
			  }
		  }
	  }

//	  if (pc10_now != pc10_last_sample)
//	  {
//		  pc10_last_sample = pc10_now;
//		  pc10_last_change_tick = now_tick;
//	  }
//	  if ((now_tick - pc10_last_change_tick) >= 10U)
//	  {
//		  if (pc10_now != pc10_prev_stable)
//		  {
//			  pc10_prev_stable = pc10_now;
//
//			  if (pc10_prev_stable == GPIO_PIN_RESET)
//			  {
//				  if ((now_tick - pc10_last_tx_tick) >= 200U)
//				  {
//					  HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
//					  UART_Send_IT("3\r\n");
//					  pc10_last_tx_tick = HAL_GetTick();
//				  }
//			  }
//		  }
//	  }
    osDelay(1);
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the myTask03 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void *argument)
{
  /* USER CODE BEGIN StartTask03 */
	while(first_product_detected == 0)
	{
		osDelay(1);
	}
	MoveTo_Belt_Screw_mm(TrayLoader_GetBelt_mm() + 115, TrayLoader_GetScrew_mm());
	while (TrayLoader_IsBusy())
	{
		TrayLoader_UpdateDone();
		osDelay(1);
	}
	RunTrayBallScrewCycle();
  /* Infinite loop */
  for(;;)
  {
	  if (internal_loader_cycle_req && !TrayLoader_IsBusy())
	  {
		  internal_loader_cycle_req = 0;
		  RunTrayBallScrewCycle();
	  }
	  if (uart_loader_ready)
	  {
		  int32_t cmd;

		  uint32_t primask = __get_PRIMASK();
		  __disable_irq();
		  cmd = uart_cmd;
		  uart_loader_ready = 0;
		  __set_PRIMASK(primask);

		  if(!TrayLoader_IsBusy())
		  {
			  ProcessCommand(cmd);
			  if(cmd == 2)
			  {
				  UART_Send_IT("LDONE\r\n");
			  }
		  }
		  else
		  {
			  UART_Send_IT("LBUSY\r\n");
		  }
	  }
	  osDelay(1);
  }
  /* USER CODE END StartTask03 */
}

/* USER CODE BEGIN Header_StartTask04 */
/**
* @brief Function implementing the myTask04 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask04 */
void StartTask04(void *argument)
{
  /* USER CODE BEGIN StartTask04 */
	GPIO_PinState pc11_prev_stable = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_11);
	GPIO_PinState pc11_last_sample = pc11_prev_stable;
	uint32_t pc11_last_change_tick = HAL_GetTick();
	uint32_t pc11_last_tx_tick = 0;
  /* Infinite loop */
  for(;;)
  {
	  GPIO_PinState pc11_now = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_11);
	  uint32_t now_tick = HAL_GetTick();

	  if (pc11_now != pc11_last_sample)
	  {
		  pc11_last_sample = pc11_now;
		  pc11_last_change_tick = now_tick;
	  }
	  if ((now_tick - pc11_last_change_tick) >= 20U)
	  {
		  if (pc11_now != pc11_prev_stable)
		  {
			  pc11_prev_stable = pc11_now;

			  if (pc11_prev_stable == GPIO_PIN_RESET)
			  {
				  if ((now_tick - pc11_last_tx_tick) >= 200U)
				  {
					  UART_Send_IT("s\r\n");
					  pc11_last_tx_tick = now_tick;
				  }
			  }
		  }
	  }
	  if(request_stepper && Rejector_IsBusy() == 0)
	  {
		  request_stepper = 0;
		  osDelay(1500);
		  Rejector_Start(GPIO_PIN_RESET);
		  while(Rejector_IsBusy())
		  {
			  osDelay(1);
		  }

		  Rejector_Start(GPIO_PIN_SET);
		  while(Rejector_IsBusy())
		  {
			  osDelay(1);
		  }
	  }
    osDelay(1);
  }
  /* USER CODE END StartTask04 */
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
  if (htim->Instance == TIM2)
  {
      XYZ_TIM2Callback();
      return;
  }

  if (htim->Instance == TIM9)
  {
	  TrayLoader_TIM9Callback();
	  return;
  }

  if (htim->Instance == TIM11)
  {
	  TrayLoader_TIM11Callback();
	  return;
  }

  if (htim->Instance == TIM1)
  {
      Rejector_TIM1Callback();
      return;
  }

  if (htim->Instance == TIM4)
  {
	  if (tray_tracking_valid)
	  {
		  tray_step_count++;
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
