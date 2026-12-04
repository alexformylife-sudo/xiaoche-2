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

#include "stm32f1xx_hal.h"                  // Device header

#include "Delay.h"

#include "Oled.h"

#include "motor.h"

#include "Key.h"

#include "Servo.h"

#include "Irtracking.h"

#include "Sonic.h"

#include "Vision.h"

#include "road.h"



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
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */



/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */



/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* 一号舵机单独测试开关：1=上电用软件PWM单独测一号，0=恢复正式程序 */

#define SERVO_SWEEP_TEST 0
/* 超声波路段单独测试开关：1=上电只跑 sonic_road() 并显示两路距离，0=恢复正式程序 */
#define SONIC_ROAD_TEST 0
/* 锐角转弯整段单独测试开关：1=放行后只跑 road_6()（含两个锐角+直角），绕开 1~8 段状态机，0=恢复正式程序 */
#define SHARP_TURN_TEST 0



//PWM1 PA8 PA9

//PWM2 PA0 PA1

//TB6612 PB0 PB1 PB7 PB6

//超声波 PB9 PB8 PB3 PA15

//OLED  PB12 PB13 PB14 PB15

//循迹模块：Get函数返回0=压线，触发线色由 Irtracking.h 中 TRACK_ACTIVE_WHITE 决定  PC13 PC14 PC15 PA4 PA5 PA6 PA7



uint8_t KeyNum;		//定义用于接收按键键码的变量

int8_t Speed;		//定义速度变量

float Angle;		//定义舵机角度

uint8_t block = 0; 	//判断物块是否被抓取，未抓取置0，抓取置1

uint8_t stop = 1;   // 诊断：非 MOTOR_STOP_NONE 时停止；终态只有复位开新轮

int test=0;

int Vplace = 0;     //视觉确定位置(1~6)，收到有效视觉帧后更新



/* ===== 临时诊断变量（定位正式程序不动的原因，查完删除）===== */

volatile uint8_t g_flow = 0;  /* 执行位置：1=进while 2=读到按键 3=按键翻转 4=stop=0放行 5=Vision后 6=Sonic后 7=进road 8=road_1已调用 */

volatile uint8_t g_key = 0;   /* Key_GetNum 返回值 */

volatile uint8_t g_stop = 1;  /* stop 当前值 */

volatile int     g_test = 0;  /* Sonic_GetValue1 返回值 */

volatile uint8_t g_road = 0;  /* road 当前值 */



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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  /*模块初始化：必须放在 MX_GPIO_Init/MX_TIMx_Init 之后，

    否则 PWM_Start 和 GPIO 方向配置会被 CubeMX 的生成代码覆盖，导致电机不转 */

  	OLED_Init();		//OLED初始化
	OLED_ShowString(1, 1, "OLED Boot"); /* 在其他模块初始化前显示，便于定位黑屏 */

  	Motor_Init();		//直流电机初始化(TIM1 PWM 最后启动)

  	Key_Init();			//按键初始化

  	Servo_Init();		//舵机初始化

  	Irtracking_Init();	//循迹模块初始化

  	Sonic_Init();		//超声波初始化

  	Vision_Init();		//视觉接收模块初始化(USART3)

#if SERVO_SWEEP_TEST
  	/* 一号舵机单独测试：软件 PWM 直接翻转 PA0，完全绕开 TIM2_CH1，排除二号舵机干扰。
  	   500us=0°(下降) / 2500us=180°(上升)，各持续约 2 秒，来回摆 3 次。
  	   能动=PA0 接线/舵机/供电好，问题在 TIM2_CH1 配置；不动=一号舵机本身或接线问题。
  	   验证完把顶部 SERVO_SWEEP_TEST 改为 0 即恢复正式程序 */
  	{
  		GPIO_InitTypeDef gpio = {0};
  		gpio.Pin = GPIO_PIN_0;
  		gpio.Mode = GPIO_MODE_OUTPUT_PP;
  		gpio.Pull = GPIO_NOPULL;
  		gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  		HAL_GPIO_Init(GPIOA, &gpio);   /* PA0 切回普通推挽输出，脱离 TIM2_CH1 */

  		for (uint8_t phase = 0; phase < 6; phase++)
  		{
  			uint16_t pulse = (phase % 2 == 0) ? 500U : 2500U;   /* 0° / 180° */
  			for (uint16_t n = 0; n < 100; n++)                  /* 100 周期 ≈ 2 秒 */
  			{
  				HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET);
  				Delay_us(pulse);
  				HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
  				Delay_us(20000U - pulse);                       /* 20ms 周期 = 50Hz */
  			}
  		}
  	}
#endif

  	Servo_SetAngle1(80);

  	Servo_SetAngle2(0);
#if SONIC_ROAD_TEST
	/* 超声波路段单独测试（无屏幕版）：用电机动作代替 OLED 显示读数。
	   上电后绕开 1~8 段状态机。把手/纸板放在【第1路探头】正前方，从远到近移动，看电机：
	     - 超时(测不到回波)：双轮反转 500ms（明显能看出来）
	     - 距离 >=20cm      ：双轮正转 15（不动/直行）
	     - 10~20cm          ：只左轮转 15（原地右转）
	     - 5~10cm           ：只右轮转 15（原地左转）
	     - <5cm             ：双轮反转 500ms（近距离，HC-SR04 盲区常见测不到）
	   每档持续 500ms 便于观察。第1路按 Sonic.h 宏：Trig=PB3 / Echo=PB9。
	   验证完把顶部 SONIC_ROAD_TEST 改回 0 即恢复正式程序。 */
	while (1)
	{
		 sonic_road();
	}
#endif

  /*显示静态字符串*/

  	OLED_ShowString(1, 1, "KEY1 to Start   "); /* 8x16 字体每行最多 16 字符 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
	  g_flow = 1;                       /* 诊断：进了 while */
      g_flow = 2;
      if (Motor_GetStopReason() == MOTOR_STOP_DISARMED)
      {
          /* Observe an initial stable release first; held-at-boot input never starts. */
          static uint8_t start_phase;
          static uint8_t release_timing;
          static uint32_t released_at;
          const uint8_t pressed = Key_ControlPressed();
          const uint32_t now = HAL_GetTick();
          KeyNum = 0U;
          if (pressed != 0U) {
              release_timing = 0U;
              if (start_phase == 1U) start_phase = 2U;
          } else {
              if (release_timing == 0U) {
                  released_at = now;
                  release_timing = 1U;
              }
              if ((uint32_t)(now - released_at) >= 20U) {
                  if (start_phase == 0U) start_phase = 1U;
                  else if (start_phase == 2U && Motor_Arm() != 0U) {
                      KeyNum = 1U;
                      g_flow = 3;
                  }
              }
          }
      }
      else if (Motor_PollOperatorStop() != 0U)
      {
          KeyNum = 1U;
      }
      else
      {
          KeyNum = 0U;
      }
      g_key = KeyNum;
      stop = (Motor_GetStopReason() != MOTOR_STOP_NONE);
      g_stop = stop;
      if (stop != 0U)
      {
          Motor_Stop();
          Road_CancelR2Reverse();
          Road_CancelR2Pickup();
          Road_CancelR3Cross();
          Road_CancelR7Finish();
          continue;
      }

#if SHARP_TURN_TEST
	  /* 锐角转弯整段单独测试：临时改成强制差速，绕开 running() 和姿态判据。
	     上电按 KEY1 放行后，车应原地右转。用来定位"不动"是电机问题还是姿态判据问题。
	     转=电机正常、是摆的姿态没匹配；不转=电机/PWM/烧录问题。测完把顶部宏改回 0。 */
	  Motor_SetSpeed1(15);     /* 左轮正转 */
	  Motor_SetSpeed2(-15);    /* 右轮反转 → 原地右转 */
	  continue;
#endif

      /* 等待到期当轮优先执行传感器复检，下轮才恢复通信和显示。 */
      if (road == 2U && (Road_R2ReversePending() != 0U || Road_R2PickupPending() != 0U))
      {
          road_2();
          continue;
      }
      if (road == 3U && Road_R3CrossPending() != 0U)
      {
          road_3();
          continue;
      }
      if (road == 7U && Road_R7FinishPending() != 0U)
      {
          road_7();
          continue;
      }

	  g_flow = 4;                       /* 诊断：stop=0 已放行 */



	  Vision_Poll();              /* 解析视觉串口，更新 Vplace */

	  g_flow = 5;                       /* 诊断：Vision 后 */

	  /* 2026-12-04：删除主循环里的调试测距残留。
	     test/g_test 无任何逻辑引用，但 Sonic_GetValue1() 无回波时每轮阻塞 30~60ms，
	     把主循环采样率压到 ~16Hz，导致错过 road_1 停车点那一瞬的姿态、停车判据采不到。
	     超声波只在 road_6 段用，这里不需要测。 */
	  g_flow = 6;                       /* 诊断：Sonic 后 */

	  g_road = road;                    /* 诊断：当前路段 */

	  /* OLED 显示两轮速度和路段号，每 20 轮刷一次避免拖慢循迹 */
	  {
		  static uint16_t disp_cnt = 0;
		  if (++disp_cnt >= 20)
		  {
			  disp_cnt = 0;
			  OLED_ShowString(1, 1, "L:");
			  OLED_ShowSignedNum(1, 3, g_speed1, 3);
			  OLED_ShowString(2, 1, "R:");
			  OLED_ShowSignedNum(2, 3, g_speed2, 3);
			  OLED_ShowString(3, 1, "road:");
			  OLED_ShowNum(3, 6, road, 2);
		  }
	  }

switch(road)

{

case 1:

//路段1，识别AprilTag

	  if (road==1)

	  {

        g_flow = 7;                   /* 诊断：即将调用 road_1 */

        road_1();

        g_flow = 8;                   /* 诊断：road_1 已返回 */

	  }

	  break;

case 2:

	  //路段2 夹取物块

	  if (road==2)

	  {

		  road_2();

	  }

	  break;

case 3:

//路段三 放置物块

	  if(road==3)

	  {

		road_3();

	  }

	  break;

case 4:

//路段四 遇到直角

	 if(road==4)

	 {

      road_4();

	 }

	 break;

case 5:

//路段5 超声波

      if(road==5)

      {

    	 road_5();

      }

      break;

case 6:

//路段6 锐角转弯

      if(road==6)

      {

    	 road_6();

      }

      break;

case 7:

//路段7 停止

      if(road==7)

      {

    	 road_7();

      }

      break;


}

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */



  /* USER CODE END 3 */
}
}
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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
  htim1.Init.Prescaler = 72-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 100-1;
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
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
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
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */



  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 720-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 2000-1;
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
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */



  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */



  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 72-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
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
  if (HAL_TIM_IC_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 10;
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */



  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */



  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */



  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */



  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, OLED_CS_Pin|OLED_DC_Pin|OLED_MOSI_Pin|OLED_SCK_Pin
                          |TRIG_1_Pin|BIN2_Pin|BIN1_Pin|TRIG1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, KEY3_Pin|TRIG_2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : OUT1_Pin OUT2_Pin OUT3_Pin */
  GPIO_InitStruct.Pin = OUT1_Pin|OUT2_Pin|OUT3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : OUT4_Pin OUT5_Pin OUT6_Pin OUT7_Pin */
  GPIO_InitStruct.Pin = OUT4_Pin|OUT5_Pin|OUT6_Pin|OUT7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : OLED_CS_Pin OLED_DC_Pin OLED_MOSI_Pin OLED_SCK_Pin
                           TRIG_1_Pin BIN2_Pin BIN1_Pin TRIG1_Pin */
  GPIO_InitStruct.Pin = OLED_CS_Pin|OLED_DC_Pin|OLED_MOSI_Pin|OLED_SCK_Pin
                          |TRIG_1_Pin|BIN2_Pin|BIN1_Pin|TRIG1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : KEY3_Pin */
  GPIO_InitStruct.Pin = KEY3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(KEY3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : KEY1_Pin */
  GPIO_InitStruct.Pin = KEY1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(KEY1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : TRIG_2_Pin */
  GPIO_InitStruct.Pin = TRIG_2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TRIG_2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : KEY2_Pin */
  GPIO_InitStruct.Pin = KEY2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(KEY2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */



  /* USER CODE END MX_GPIO_Init_2 */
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

  Motor_LatchStop(MOTOR_STOP_FAULT);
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
