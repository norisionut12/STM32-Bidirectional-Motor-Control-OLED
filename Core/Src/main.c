/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.c
  * @brief   Bidirectional DC motor control with an OLED display
  *          Nucleo-L476RG, L293D motor driver, SSD1306 OLED and a potentiometer
  ******************************************************************************
  *
  * What the program does:
  *   The potentiometer sets the speed and the direction of a DC motor.
  *   The main loop does these 4 steps again and again:
  *     1. read the potentiometer with the ADC (a value from 0 to 4095)
  *     2. choose the state of the motor (FORWARD, BACKWARD or STOP) and the
  *        PWM value (0 to 1000), then set IN1, IN2 and the PWM of the L293D
  *     3. show the speed, a bar, the direction and the values on the OLED
  *     4. wait 100 ms
  *
  * About this file:
  *   STM32CubeMX makes this file from motor_var2.ioc. My code is between the
  *   "USER CODE BEGIN" and "USER CODE END" comments. When I press GENERATE CODE
  *   in CubeMX, it keeps the code between these comments and writes the rest
  *   again.
  *
  * The texts on the OLED are in Romanian, like in the video:
  *   Viteza = speed, INAINTE = forward, INAPOI = backward.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>           /* sprintf: makes the texts with numbers for the OLED */
#include "ssd1306.h"         /* OLED library (SSD1306 with I2C) */
#include "ssd1306_fonts.h"   /* fonts for the OLED */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* The 3 states of the motor */
typedef enum
{
    MOTOR_STOP,       /* potentiometer in the middle (dead zone): IN1 = 0, IN2 = 0 */
    MOTOR_FORWARD,    /* potentiometer turned to the right:       IN1 = 1, IN2 = 0 */
    MOTOR_BACKWARD    /* potentiometer turned to the left:        IN1 = 0, IN2 = 1 */
} MotorState;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Direction pins of the L293D (both on port A) */
#define MOTOR_PORT        GPIOA
#define MOTOR_IN1_PIN     GPIO_PIN_9      /* PA9 goes to IN1 */
#define MOTOR_IN2_PIN     GPIO_PIN_10     /* PA10 goes to IN2 */

/* The ADC has 12 bits, so the value is from 0 to 4095 */
#define ADC_MAX           4095

/* PWM: TIM1 counts from 0 to 999 (ARR = 999), so the PWM has 1000 steps.
 * CCR1 = 0: motor stopped, CCR1 = 500: half speed (50 %), CCR1 = 1000: full speed */
#define PWM_MAX           1000

/* Dead zone: when the ADC value is from 2000 to 2100, the motor stops.
 * Without it, near the middle the motor would change direction many times
 * every second (forward, backward, forward and so on). */
#define DEADZONE_LOW      2000
#define DEADZONE_HIGH     2100

/* Pause at the end of every loop */
#define LOOP_DELAY_MS     100

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* The values of the system. They are global variables, so I can also see them
 * live in the STM32CubeIDE debugger (in the Live Expressions window). */
uint32_t   adc_value     = 0;            /* value read from the potentiometer: 0 to 4095 */
uint32_t   pwm_value     = 0;            /* value written in TIM1 CCR1: 0 to 1000 */
uint32_t   speed_percent = 0;            /* speed shown on the OLED: 0 to 100 % */
MotorState motor_state   = MOTOR_STOP;   /* STOP, FORWARD or BACKWARD */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ============================================================================
 *  Motor: direction (IN1, IN2) and speed (PWM)
 * ============================================================================
 *
 *  The L293D (H-bridge) turns the motor like this:
 *    IN1 = 1, IN2 = 0: forward
 *    IN1 = 0, IN2 = 1: backward
 *    IN1 = 0, IN2 = 0: stop
 *
 *  The speed comes from the PWM signal on the EN pin of the L293D
 *  (PA8, TIM1 channel 1).
 */

/* Forward: IN1 = 1, IN2 = 0 */
void motor_forward(void)
{
    HAL_GPIO_WritePin(MOTOR_PORT, MOTOR_IN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_PORT, MOTOR_IN2_PIN, GPIO_PIN_RESET);
}

/* Backward: IN1 = 0, IN2 = 1 */
void motor_backward(void)
{
    HAL_GPIO_WritePin(MOTOR_PORT, MOTOR_IN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_PORT, MOTOR_IN2_PIN, GPIO_PIN_SET);
}

/* Stop: IN1 = 0, IN2 = 0 */
void motor_stop(void)
{
    HAL_GPIO_WritePin(MOTOR_PORT, MOTOR_IN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_PORT, MOTOR_IN2_PIN, GPIO_PIN_RESET);
}

/* Sets the speed: writes the PWM value (0 to 1000) in the CCR1 register of TIM1.
 * CCR1 says for how many of the 1000 timer steps the PA8 pin stays HIGH. */
void motor_set_speed(uint32_t pwm)
{
    if (pwm > PWM_MAX)
    {
        pwm = PWM_MAX;    /* limit: never more than 100 % */
    }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm);
}

/* ============================================================================
 *  Step 1: read the potentiometer
 * ============================================================================
 *
 *  Starts one ADC conversion and waits for the result (maximum 10 ms).
 *  The result is saved in adc_value (0 to 4095). If the result does not
 *  come in time, adc_value keeps the old value.
 */
void read_potentiometer(void)
{
    HAL_ADC_Start(&hadc1);

    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
    {
        adc_value = HAL_ADC_GetValue(&hadc1);
    }
}

/* ============================================================================
 *  Step 2: choose the state of the motor and the speed
 * ============================================================================
 *
 *  ADC value from 0 to 1999:    BACKWARD, the PWM goes from 1000 (at 0) down to 0
 *  ADC value from 2000 to 2100: STOP (dead zone), the PWM is 0
 *  ADC value from 2101 to 4095: FORWARD, the PWM goes from 0 up to 1000 (at 4095)
 *
 *  When the potentiometer is further from the middle, the motor turns faster.
 */
void update_motor(void)
{
    if (adc_value > DEADZONE_HIGH)
    {
        /* Right side: FORWARD. The PWM grows from 0 (near the dead zone) to 1000 (at 4095) */
        motor_state = MOTOR_FORWARD;
        pwm_value   = (adc_value - DEADZONE_HIGH) * PWM_MAX / (ADC_MAX - DEADZONE_HIGH);
        motor_forward();
    }
    else if (adc_value < DEADZONE_LOW)
    {
        /* Left side: BACKWARD. The PWM grows from 0 (near the dead zone) to 1000 (at 0) */
        motor_state = MOTOR_BACKWARD;
        pwm_value   = (DEADZONE_LOW - 1 - adc_value) * PWM_MAX / (DEADZONE_LOW - 1);
        motor_backward();
    }
    else
    {
        /* Middle (dead zone): STOP */
        motor_state = MOTOR_STOP;
        pwm_value   = 0;
        motor_stop();
    }

    /* Speed in percent for the OLED: PWM from 0 to 1000 gives 0 to 100 % */
    speed_percent = pwm_value * 100 / PWM_MAX;

    /* The direction pins are set above, now the speed */
    motor_set_speed(pwm_value);
}

/* ============================================================================
 *  Step 3: the OLED display (SSD1306, 128 x 64 pixels, I2C)
 * ============================================================================
 *
 *  The library draws everything in a buffer in RAM. After that,
 *  ssd1306_UpdateScreen() sends the whole buffer to the display with I2C.
 *  Position on the screen: x from 0 to 127 (left to right),
 *  y from 0 to 63 (top to bottom).
 */

/* Start screen, shown one time after reset */
void show_start_screen(void)
{
    ssd1306_Fill(Black);

    ssd1306_SetCursor(40, 2);
    ssd1306_WriteString("Control", Font_7x10, White);
    ssd1306_SetCursor(18, 14);
    ssd1306_WriteString("Bidirectional", Font_7x10, White);
    ssd1306_SetCursor(15, 28);
    ssd1306_WriteString("Motor DC + PWM", Font_7x10, White);
    ssd1306_SetCursor(46, 44);
    ssd1306_WriteString("STM32", Font_7x10, White);

    ssd1306_UpdateScreen();
}

/* Main screen, drawn again in every loop. It has 4 lines:
 *
 *      Viteza:  50%              line 1: speed in percent
 *      [##########        ]      line 2: speed bar
 *      >> INAINTE                line 3: direction
 *      ADC:3098 PWM: 500         line 4: ADC and PWM values
 */
void show_status_screen(void)
{
    char text[32];    /* sprintf writes the texts with numbers here */

    ssd1306_Fill(Black);    /* clear the whole buffer */

    /* Line 1: speed in percent.
     * "%3lu" = the number on 3 characters, "%%" = the % sign */
    ssd1306_SetCursor(0, 0);
    ssd1306_WriteString("Viteza:", Font_7x10, White);
    sprintf(text, "%3lu%%", speed_percent);
    ssd1306_SetCursor(54, 0);
    ssd1306_WriteString(text, Font_11x18, White);

    /* Line 2: speed bar. The frame goes from (0, 22) to (127, 30).
     * Inside the frame the bar starts at x = 2 and is 124 pixels long at 100 %. */
    uint32_t bar_width = speed_percent * 124 / 100;
    ssd1306_DrawRectangle(0, 22, 127, 30, White);
    if (bar_width > 0)
    {
        ssd1306_FillRectangle(2, 23, bar_width + 1, 29, White);
    }

    /* Line 3: direction */
    ssd1306_SetCursor(0, 36);
    if (motor_state == MOTOR_FORWARD)
    {
        ssd1306_WriteString(">> INAINTE", Font_7x10, White);
    }
    else if (motor_state == MOTOR_BACKWARD)
    {
        ssd1306_WriteString("<< INAPOI", Font_7x10, White);
    }
    else
    {
        ssd1306_WriteString("-- STOP --", Font_7x10, White);
    }

    /* Line 4: ADC and PWM values, useful when I test the project */
    ssd1306_SetCursor(0, 52);
    sprintf(text, "ADC:%4lu PWM:%4lu", adc_value, pwm_value);
    ssd1306_WriteString(text, Font_6x8, White);

    ssd1306_UpdateScreen();    /* send the buffer to the OLED */
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* The CubeMX code below starts the HAL, sets the system clock to 80 MHz and
   * starts the peripherals: GPIO (IN1, IN2), ADC1 (potentiometer), I2C1 (OLED),
   * TIM1 (PWM) and USART2 (not used). */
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
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  /* ---- Start ---- */
  ssd1306_Init();                              /* start the OLED */
  show_start_screen();                         /* start screen... */
  HAL_Delay(4000);                             /* ...for 4 seconds */

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);    /* start the PWM signal on PA8 */
  motor_stop();                                /* the motor is stopped at the start */
  motor_set_speed(0);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* ---- Main loop ---- */
    read_potentiometer();        /* 1. read the potentiometer (adc_value) */
    update_motor();              /* 2. state and speed: set IN1, IN2 and the PWM */
    show_status_screen();        /* 3. show everything on the OLED */
    HAL_Delay(LOOP_DELAY_MS);    /* 4. wait 100 ms */
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  *        The HSI oscillator (16 MHz) goes to the PLL:
  *        16 MHz / 1 * 10 / 2 = 80 MHz system clock.
  *        TIM1 and I2C1 use this 80 MHz clock.
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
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

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */
  /* ADC1 reads the potentiometer on PA0 (channel 5) with 12 bits (0 to 4095).
   * It makes one conversion every time HAL_ADC_Start() is called
   * (ContinuousConvMode = DISABLE). See read_potentiometer(). */
  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */
  /* I2C1 is used for the OLED: PB8 = SCL, PB9 = SDA, standard mode (100 kHz).
   * The address of the OLED (0x3C) is in ssd1306_conf.h. */
  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10D19CE4;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */
  /* TIM1 channel 1 makes the PWM signal on PA8 (it goes to the EN pin of the L293D):
   *   frequency  = 80 MHz / (Prescaler + 1) / (Period + 1)
   *              = 80 MHz / 80 / 1000 = 1 kHz
   *   duty cycle = CCR1 / 1000, set by motor_set_speed() */
  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 79;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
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
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */
  /* USART2 is the virtual COM port of the Nucleo (it uses the ST-LINK USB cable).
   * CubeMX adds it by default. This project does not use it. */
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
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  /* PA9 and PA10 are outputs for IN1 and IN2 of the L293D. Both start at 0,
   * so the motor is stopped after reset.
   * PA5 (green LED LD2) and PC13 (blue button B1) are added by CubeMX for the
   * Nucleo board. They are not used in this project. */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LD2_Pin|GPIO_PIN_9|GPIO_PIN_10, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD2_Pin PA9 PA10 */
  GPIO_InitStruct.Pin = LD2_Pin|GPIO_PIN_9|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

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
  /* Runs when a CubeMX init function fails: the interrupts are stopped
   * and the program stays here */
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

  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
