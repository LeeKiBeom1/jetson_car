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
#include <limits.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  SERIAL_MOTION_NONE,
  SERIAL_MOTION_PWM,
  SERIAL_MOTION_RPM,
  SERIAL_MOTION_HOLD,
  SERIAL_MOTION_STOP
} SerialMotionCommand;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// 12 pulses per motor revolution, x4 decoding, 90:1 gearbox.
#define COUNTS_PER_WHEEL_REV (12U * 4U * 90U)
#define MAX_PWM_TENTHS 1000
#define MAX_TARGET_RPM_TENTHS 350
#define PI_PWM_LIMIT_TENTHS 400U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static uint8_t uartRxByte;
static uint8_t commandLine[sizeof("PWM -1000 -1000 -1000 -1000") - 1U];
static size_t commandLength;
static bool discardCommand;
enum { FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT, WHEEL_COUNT };

typedef struct
{
  int valuesTenths[WHEEL_COUNT];
} DriveTargets;

static volatile DriveTargets pendingTargets;
static volatile uint8_t pendingPings;
static volatile SerialMotionCommand pendingMotionCommand;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM5_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static SerialMotionCommand TakeSerialMotionCommand(DriveTargets *targets)
{
  if (pendingMotionCommand == SERIAL_MOTION_NONE)
  {
    return SERIAL_MOTION_NONE;
  }

  const uint32_t interruptMask = __get_PRIMASK();
  __disable_irq();
  const SerialMotionCommand command = pendingMotionCommand;
  *targets = pendingTargets;
  pendingMotionCommand = SERIAL_MOTION_NONE;
  __set_PRIMASK(interruptMask);
  return command;
}

static void SendCommandReply(const char *message)
{
  HAL_UART_Transmit(&huart2, (const uint8_t *)message, (uint16_t)strlen(message), 10U);
}

static void ReplyToPing(void)
{
  if (pendingPings == 0U)
  {
    return;
  }

  const uint32_t interruptMask = __get_PRIMASK();
  __disable_irq();
  const bool hasPing = pendingPings != 0U;
  if (hasPing)
  {
    --pendingPings;
  }
  __set_PRIMASK(interruptMask);

  if (hasPing)
  {
    SendCommandReply("PONG\r\n");
  }
}

static uint32_t EncoderCounterZero(const TIM_HandleTypeDef *timer)
{
  // Start in the middle so either direction can be observed from zero.
  return (timer->Init.Period / 2U) + 1U;
}

static void StartEncoder(TIM_HandleTypeDef *timer)
{
  __HAL_TIM_SET_COUNTER(timer, EncoderCounterZero(timer));
  if (HAL_TIM_Encoder_Start(timer, TIM_CHANNEL_ALL) != HAL_OK)
  {
    Error_Handler();
  }
}

static long ReadEncoderCount(const TIM_HandleTypeDef *timer)
{
  return (long)((int64_t)__HAL_TIM_GET_COUNTER(timer) - EncoderCounterZero(timer));
}

static void SendEncoderSample(const char *name, long previousCount, long count)
{
  char telemetry[96];
  int length;
  if (count != previousCount)
  {
    length = snprintf(telemetry, sizeof(telemetry), ">%s:%ld\r\nENC %s %ld -> %ld\r\n",
                      name, count, name, previousCount, count);
  }
  else
  {
    length = snprintf(telemetry, sizeof(telemetry), ">%s:%ld\r\n", name, count);
  }

  if (length > 0 && (size_t)length < sizeof(telemetry))
  {
    HAL_UART_Transmit(&huart2, (const uint8_t *)telemetry, (uint16_t)length, 10U);
  }
}

static int64_t EncoderDelta(const TIM_HandleTypeDef *timer, long previous, long current)
{
  const int64_t range = (int64_t)timer->Init.Period + 1;
  int64_t delta = (int64_t)current - previous;

  // Choose the shortest difference across the counter's wrap point.
  if (delta > range / 2)
  {
    delta -= range;
  }
  else if (delta < -range / 2)
  {
    delta += range;
  }
  return delta;
}

static void SendWheelSpeed(const char *wheel, int64_t delta, uint32_t elapsedMs,
                           uint32_t countsPerWheelRev)
{
  const bool calibrated = countsPerWheelRev != 0U;
  const uint64_t magnitude = (uint64_t)(delta < 0 ? -delta : delta);
  const uint64_t rateTenths = calibrated
      ? magnitude * 600000U / ((uint64_t)elapsedMs * countsPerWheelRev)
      : magnitude * 10000U / elapsedMs;

  if (rateTenths / 10U > ULONG_MAX)
  {
    return;
  }

  char telemetry[64];
  const int length = snprintf(telemetry, sizeof(telemetry), ">%s_%s:%s%lu.%lu\r\n",
                              wheel, calibrated ? "rpm" : "counts_per_s",
                              delta < 0 && rateTenths != 0U ? "-" : "",
                              (unsigned long)(rateTenths / 10U),
                              (unsigned long)(rateTenths % 10U));
  if (length > 0 && (size_t)length < sizeof(telemetry))
  {
    HAL_UART_Transmit(&huart2, (const uint8_t *)telemetry, (uint16_t)length, 10U);
  }
}

typedef struct
{
  const char *name;
  const char *encoderName;
  TIM_HandleTypeDef *encoder;
  int forwardSign;
  uint32_t pwmChannel;
  uint16_t dirPin;
  GPIO_PinState forwardDir;
} Wheel;

static const Wheel wheels[WHEEL_COUNT] = {
  [FRONT_RIGHT] = {"front_right", "TIM4", &htim4, -1, TIM_CHANNEL_1, GPIO_PIN_1,  GPIO_PIN_RESET},
  [REAR_RIGHT] = {"rear_right",  "TIM5", &htim5, -1, TIM_CHANNEL_2, GPIO_PIN_15, GPIO_PIN_SET},
  [FRONT_LEFT] = {"front_left",  "TIM2", &htim2,  1, TIM_CHANNEL_3, GPIO_PIN_14, GPIO_PIN_SET},
  [REAR_LEFT] = {"rear_left",   "TIM3", &htim3,  1, TIM_CHANNEL_4, GPIO_PIN_13, GPIO_PIN_RESET}
};

static void SetWheelDuty(const Wheel *wheel, uint32_t dutyTenths)
{
  const uint32_t pulse = (htim1.Init.Period + 1U) * dutyTenths / 1000U;
  __HAL_TIM_SET_COMPARE(&htim1, wheel->pwmChannel, pulse);
}

typedef struct
{
  long previousCount;
  int direction;
  int64_t measuredTenths;
  uint32_t dutyTenths;
  float integralDutyTenths;
} WheelControl;

static void SendWheelSamples(const WheelControl controls[])
{
  char telemetry[320];
  size_t used = 0U;
  for (size_t i = 0; i < WHEEL_COUNT; ++i)
  {
    const int64_t measured = controls[i].measuredTenths;
    const uint64_t speed = (uint64_t)(measured < 0 ? -measured : measured);
    const uint32_t duty = controls[i].dutyTenths;
    const int length = snprintf(telemetry + used, sizeof(telemetry) - used,
                                ">%s_control_rpm:%s%lu.%lu\r\n"
                                ">%s_pwm_pct:%lu.%lu\r\n",
                                wheels[i].name, measured < 0 ? "-" : "",
                                (unsigned long)(speed / 10U), (unsigned long)(speed % 10U),
                                wheels[i].name, (unsigned long)(duty / 10U),
                                (unsigned long)(duty % 10U));
    if (length < 0 || (size_t)length >= sizeof(telemetry) - used)
    {
      return;
    }
    used += (size_t)length;
  }
  HAL_UART_Transmit(&huart2, (const uint8_t *)telemetry, (uint16_t)used, 30U);
}

// Both speed error and duty use tenths, so the gains are in %/RPM and %/(RPM*s).
static float ClampPiDuty(float duty)
{
  if (duty < 0.0f)
  {
    return 0.0f;
  }
  if (duty > (float)PI_PWM_LIMIT_TENTHS)
  {
    return (float)PI_PWM_LIMIT_TENTHS;
  }
  return duty;
}

static uint32_t CalculatePiDuty(WheelControl *control, int target, int direction, uint32_t elapsedMs)
{
  const float kp = 0.7f;
  const float ki = 2.0f;
  const float error = (float)(direction * target) - (float)(direction * control->measuredTenths);
  const float proportional = kp * error;
  const float candidateIntegral = ClampPiDuty(control->integralDutyTenths +
                                              ki * error * (float)elapsedMs / 1000.0f);
  const float candidateOutput = proportional + candidateIntegral;

  // Stop accumulating error when it would push the output farther into saturation.
  if (!((candidateOutput > (float)PI_PWM_LIMIT_TENTHS && error > 0.0f) ||
        (candidateOutput < 0.0f && error < 0.0f)))
  {
    control->integralDutyTenths = candidateIntegral;
  }
  return (uint32_t)(ClampPiDuty(proportional + control->integralDutyTenths) + 0.5f);
}

static void UpdateMotorControl(uint32_t now)
{
  const uint32_t samplePeriodMs = 50U;
  const uint32_t debounceMs = 20U;
  const uint32_t linkTimeoutMs = 350U;
  static bool lastRawPress;
  static uint32_t lastButtonChange;
  static SerialMotionCommand activeMode = SERIAL_MOTION_NONE;
  static uint32_t lastCommandAt;
  static uint32_t sampledAt;
  static DriveTargets targets;
  static WheelControl controls[WHEEL_COUNT];

  const bool pressed = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET;
  if (pressed != lastRawPress)
  {
    lastRawPress = pressed;
    lastButtonChange = now;
  }

  DriveTargets received;
  const SerialMotionCommand command = TakeSerialMotionCommand(&received);
  const bool active = activeMode != SERIAL_MOTION_NONE;
  const bool driveCommand = command == SERIAL_MOTION_PWM || command == SERIAL_MOTION_RPM;
  const bool modeSwitch = active && driveCommand && command != activeMode;
  const bool linkTimedOut = active && now - lastCommandAt >= linkTimeoutMs;
  if (command == SERIAL_MOTION_STOP || linkTimedOut || (active && pressed) || modeSwitch)
  {
    for (size_t i = 0; i < WHEEL_COUNT; ++i)
    {
      SetWheelDuty(&wheels[i], 0U);
      controls[i].dutyTenths = 0U;
      controls[i].integralDutyTenths = 0.0f;
    }
    activeMode = SERIAL_MOTION_NONE;
    if (command == SERIAL_MOTION_STOP)
    {
      SendCommandReply("OK STOP\r\n");
    }
    else if (modeSwitch)
    {
      SendCommandReply("ERR MODE SWITCH REQUIRES STOP\r\n");
    }
    else
    {
      SendCommandReply(pressed ? "ERR BUTTON STOP\r\n" : "ERR LINK TIMEOUT\r\n");
    }
    return;
  }

  if (driveCommand)
  {
    if (pressed || now - lastButtonChange < debounceMs)
    {
      SendCommandReply("ERR BUSY\r\n");
      return;
    }
    targets = received;
    lastCommandAt = now;
    activeMode = command;
    SendCommandReply(command == SERIAL_MOTION_RPM ? "OK RPM\r\n" : "OK PWM\r\n");
  }
  else if (command == SERIAL_MOTION_HOLD && activeMode != SERIAL_MOTION_NONE)
  {
    lastCommandAt = now;
  }

  const uint32_t elapsedMs = now - sampledAt;
  if (elapsedMs < samplePeriodMs)
  {
    return;
  }
  sampledAt = now;

  for (size_t i = 0; i < WHEEL_COUNT; ++i)
  {
    const Wheel *wheel = &wheels[i];
    WheelControl *control = &controls[i];
    const long count = ReadEncoderCount(wheel->encoder);
    const int64_t delta = EncoderDelta(wheel->encoder, control->previousCount, count) * wheel->forwardSign;
    control->previousCount = count;
    control->measuredTenths = delta * 600000 / ((int64_t)COUNTS_PER_WHEEL_REV * elapsedMs);

    if (activeMode == SERIAL_MOTION_NONE)
    {
      continue;
    }
    const int target = targets.valuesTenths[i];
    const int direction = target < 0 ? -1 : 1;
    if (target == 0 || (control->direction != 0 && control->direction != direction &&
        (control->dutyTenths != 0U || control->measuredTenths > 10 || control->measuredTenths < -10)))
    {
      // Let the wheel slow below 1 RPM before reversing its drive direction.
      SetWheelDuty(wheel, 0U);
      control->dutyTenths = 0U;
      control->integralDutyTenths = 0.0f;
      continue;
    }
    if (control->direction != direction)
    {
      const GPIO_PinState reverse = wheel->forwardDir == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET;
      HAL_GPIO_WritePin(GPIOB, wheel->dirPin, direction > 0 ? wheel->forwardDir : reverse);
      control->direction = direction;
      control->integralDutyTenths = 0.0f;
    }
    if (activeMode == SERIAL_MOTION_RPM)
    {
      control->dutyTenths = CalculatePiDuty(control, target, direction, elapsedMs);
    }
    else
    {
      control->dutyTenths = (uint32_t)(direction * target);
    }
    SetWheelDuty(wheel, control->dutyTenths);
  }
  SendWheelSamples(controls);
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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  struct
  {
    long previousCount;
    long previousSpeedCount;
  } encoderSamples[WHEEL_COUNT] = {0};

  for (size_t i = 0; i < WHEEL_COUNT; ++i)
  {
    const Wheel *wheel = &wheels[i];
    StartEncoder(wheel->encoder);
    SetWheelDuty(wheel, 0U);
    if (HAL_TIM_PWM_Start(&htim1, wheel->pwmChannel) != HAL_OK)
    {
      Error_Handler();
    }
  }

  // Enable RX before sending the startup message or any plots.
  if (HAL_UART_Receive_IT(&huart2, &uartRxByte, 1U) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_NVIC_EnableIRQ(USART2_IRQn);

  const uint8_t message[] = "STM32 ready encoder\r\n";
  HAL_UART_Transmit(&huart2, message, sizeof(message) - 1U, 100U);
  uint32_t lastEncoderSample = HAL_GetTick();
  uint32_t lastSpeedSample = lastEncoderSample;
  for (size_t i = 0; i < WHEEL_COUNT; ++i)
  {
    encoderSamples[i].previousSpeedCount = ReadEncoderCount(wheels[i].encoder);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    const uint32_t now = HAL_GetTick();
    UpdateMotorControl(now);
    ReplyToPing();
    if (now - lastEncoderSample < 50U)
    {
      continue;
    }
    lastEncoderSample = now;

    const uint32_t speedElapsedMs = now - lastSpeedSample;
    const bool sendSpeed = speedElapsedMs >= 250U;
    if (sendSpeed)
    {
      lastSpeedSample = now;
    }

    for (size_t i = 0; i < WHEEL_COUNT; ++i)
    {
      const Wheel *wheel = &wheels[i];
      const long count = ReadEncoderCount(wheel->encoder);
      SendEncoderSample(wheel->encoderName, encoderSamples[i].previousCount, count);
      encoderSamples[i].previousCount = count;
      if (sendSpeed)
      {
        const int64_t delta = EncoderDelta(wheel->encoder, encoderSamples[i].previousSpeedCount, count);
        SendWheelSpeed(wheel->name, delta * wheel->forwardSign, speedElapsedMs, COUNTS_PER_WHEEL_REV);
        encoderSamples[i].previousSpeedCount = count;
      }
      UpdateMotorControl(HAL_GetTick());
    }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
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

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 4;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PB1 PB13 PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
// Parse a signed target in tenths of a percent or tenths of an RPM.
static bool ParseDriveValue(size_t *offset, int *target, int limit)
{
  size_t i = *offset;
  const bool negative = i < commandLength && commandLine[i] == '-';
  if (negative)
  {
    ++i;
  }
  size_t start = i;
  int value = 0;
  while (i < commandLength && commandLine[i] >= '0' && commandLine[i] <= '9')
  {
    value = value * 10 + commandLine[i++] - '0';
    if (value > limit || i - start > 4U)
    {
      return false;
    }
  }
  if (i == start)
  {
    return false;
  }
  *target = negative ? -value : value;
  *offset = i;
  return true;
}

static bool ParseDriveTargets(DriveTargets *targets, int limit)
{
  size_t offset = sizeof("PWM ") - 1U;
  for (size_t i = 0; i < WHEEL_COUNT; ++i)
  {
    if (i != 0U && (offset == commandLength || commandLine[offset++] != ' '))
    {
      return false;
    }
    if (!ParseDriveValue(&offset, &targets->valuesTenths[i], limit))
    {
      return false;
    }
  }
  return offset == commandLength;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart != &huart2 || huart->ErrorCode != HAL_UART_ERROR_NONE)
  {
    return;
  }

  if (uartRxByte == '\r' || uartRxByte == '\n')
  {
    if (!discardCommand)
    {
      if (commandLength == sizeof("STOP") - 1U && memcmp(commandLine, "STOP", commandLength) == 0)
      {
        // A stop overrides any motion request waiting for the main loop.
        pendingMotionCommand = SERIAL_MOTION_STOP;
      }
      else if (commandLength > sizeof("PWM ") - 1U &&
               pendingMotionCommand != SERIAL_MOTION_STOP &&
               (memcmp(commandLine, "PWM ", sizeof("PWM ") - 1U) == 0 ||
                memcmp(commandLine, "RPM ", sizeof("RPM ") - 1U) == 0))
      {
        const bool rpm = commandLine[0] == 'R';
        DriveTargets targets;
        if (ParseDriveTargets(&targets, rpm ? MAX_TARGET_RPM_TENTHS : MAX_PWM_TENTHS))
        {
          pendingTargets = targets;
          pendingMotionCommand = rpm ? SERIAL_MOTION_RPM : SERIAL_MOTION_PWM;
        }
      }
      else if (commandLength == 4U && memcmp(commandLine, "HOLD", 4U) == 0 &&
               pendingMotionCommand == SERIAL_MOTION_NONE)
      {
        pendingMotionCommand = SERIAL_MOTION_HOLD;
      }
      else if (commandLength == sizeof("PING") - 1U &&
               memcmp(commandLine, "PING", commandLength) == 0 && pendingPings < UINT8_MAX)
      {
        ++pendingPings;
      }
    }
    commandLength = 0U;
    discardCommand = false;
  }
  else if (commandLength < sizeof(commandLine))
  {
    commandLine[commandLength++] = uartRxByte;
  }
  else
  {
    discardCommand = true;
  }
  HAL_UART_Receive_IT(huart, &uartRxByte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart2)
  {
    // Discard any incomplete line after a receive error.
    commandLength = 0U;
    discardCommand = true;
    __HAL_UART_CLEAR_OREFLAG(huart);
    HAL_UART_Receive_IT(huart, &uartRxByte, 1U);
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
