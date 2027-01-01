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
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app.h"
#include "app_port.h"
#include "dxl_port_stm32.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define STATUS_LED_PINS (GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14)
#define HALTED_LED_HALF_PERIOD_MS 250u

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Board-owned state, visible by name in the debugger. */
DXL_Bus dxl;
volatile bool servoBound;
volatile bool exc_btn_isPressed;
static uint32_t haltedLedLastMs;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static uint32_t Board_NowUs(void);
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

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_USART6_UART_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_TIM13_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  App_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    App_Poll();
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* Board services used by App_Init and App_Poll. */
static uint32_t Board_NowUs(void)
{
  return __HAL_TIM_GET_COUNTER(&htim2);
}

DXL_Bus *Board_Init(DXL_BusConfig *config)
{
  servoBound = true;
  if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
    Error_Handler();
  /* Hand fault handling owns the quiet interval and recovery deadline. */
  *config = (DXL_BusConfig){&huart6, GPIOD, GPIO_PIN_15, Board_NowUs, DXL_RECOVERY_MANUAL};
  return &dxl;
}

bool Board_StartTimers(uint32_t controlPeriodUs)
{
  if (HAL_TIM_Base_Start_IT(&htim7) != HAL_OK ||
      HAL_TIM_Base_Start(&htim13) != HAL_OK ||
      __HAL_TIM_GET_AUTORELOAD(&htim6) + 1u != controlPeriodUs)
    return false;
  __HAL_TIM_SET_COUNTER(&htim6, 0);
  __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
  App_OnControlStart(Board_NowUs());
  return HAL_TIM_Base_Start_IT(&htim6) == HAL_OK;
}

bool Board_ButtonPressed(void)
{
  /* A button held across reset may have no rising edge after GPIO init. */
  if (HAL_GPIO_ReadPin(K1_GPIO_Port, K1_Pin) == GPIO_PIN_SET)
    exc_btn_isPressed = true;
  return exc_btn_isPressed;
}

void Board_WaitStartupMs(uint32_t ms)
{
  if (!APP_BUTTON_ESTOP_ENABLE) {
    HAL_Delay(ms);
    return;
  }
  /* Preserve HAL_Delay's minimum wait, but yield early on a latched stop. */
  uint32_t start = HAL_GetTick();
  uint32_t wait = ms + (uint32_t)HAL_GetTickFreq();
  while (HAL_GetTick() - start < wait && !Board_ButtonPressed()) {
  }
}

/* CAN1 filter, FIFO0 notifications and transmit mailboxes. */
bool Board_ConfigureCAN(void)
{
  CAN_FilterTypeDef filter = {
      .FilterBank = 0, .FilterMode = CAN_FILTERMODE_IDMASK,
      .FilterScale = CAN_FILTERSCALE_16BIT, .FilterFIFOAssignment = CAN_FILTER_FIFO0,
      /* STM32F407 shares 28 filter banks. Bank 0 must belong to CAN1. */
      .SlaveStartFilterBank = 14,
      .FilterActivation = ENABLE
  };
  return HAL_CAN_ConfigFilter(&hcan1, &filter) == HAL_OK;
}

bool Board_StartCAN(void)
{
  return HAL_CAN_Start(&hcan1) == HAL_OK &&
         HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) == HAL_OK;
}

/* Fault mode has one foreground FIFO consumer, independent of both queues. */
bool Board_StartDiagnosticCAN(void)
{
  return Board_ConfigureCAN() && HAL_CAN_Start(&hcan1) == HAL_OK;
}

bool Board_CanBusOff(void)
{
  return (hcan1.Instance->ESR & CAN_ESR_BOFF) != 0;
}

bool Board_CanRxOverrun(void)
{
  return (hcan1.Instance->RF0R & CAN_RF0R_FOVR0) != 0;
}

bool Board_ReadDiagnostic(CAN_Frame *frame)
{
  CAN_RxHeaderTypeDef header;
  if (!HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) ||
      HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &header, frame->data) != HAL_OK ||
      header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC > 8u)
    return false;
  frame->id = header.StdId;
  frame->dlc = header.DLC;
  return true;
}

bool Board_CanSend(void)
{
  return HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0;
}

bool Board_Send(CAN_Frame *frame)
{
  CAN_TxHeaderTypeDef header = {
      .StdId = frame->id, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA,
      .DLC = frame->dlc, .TransmitGlobalTime = DISABLE
  };
  uint32_t mailbox;
  return HAL_CAN_AddTxMessage(&hcan1, &header, frame->data, &mailbox) == HAL_OK;
}

/* Stop the scheduling sources. Keep the DXL clock and UART/DMA IRQs active. */
void Board_StopIO(void)
{
  __HAL_TIM_DISABLE_IT(&htim6, TIM_IT_UPDATE);
  __HAL_TIM_DISABLE_IT(&htim7, TIM_IT_UPDATE);
  (void)HAL_CAN_DeactivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
  (void)HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
}

/* A sample never waits. Touch DR only after DMA has relinquished the port. */
bool Board_SampleBusQuiet(void)
{
  if (DXL_GetBusState(&dxl).stopping || huart6.RxState != HAL_UART_STATE_READY ||
      huart6.gState != HAL_UART_STATE_READY ||
      (huart6.hdmarx->Instance->CR & DMA_SxCR_EN) ||
      (huart6.hdmatx->Instance->CR & DMA_SxCR_EN))
    return false;
  uint32_t sr = huart6.Instance->SR;
  if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
  {
    (void)huart6.Instance->DR;
    return false;
  }
  return (sr & USART_SR_TC) != 0;
}

/* Outside the real-time cycle only. Let pending DMA aborts complete, then
 * observe the RX line for a full quiet interval before clearing quarantine. */
bool Board_BusQuiet(void)
{
  const uint32_t start = Board_NowUs();
  uint32_t lastActivity = start;
  while (Board_NowUs() - start < 15000u)
  {
    if (!Board_SampleBusQuiet())
      lastActivity = Board_NowUs();
    else if (Board_NowUs() - lastActivity >= 6000u)
      return true;
  }
  return false;
}

void Board_SetRecoveryLed(bool on)
{
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_11, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Board_StartHaltedLeds(void)
{
  /* PD15 on the same port controls the DXL bus direction. */
  HAL_GPIO_WritePin(GPIOD, STATUS_LED_PINS, GPIO_PIN_SET);
  haltedLedLastMs = HAL_GetTick();
}

void Board_PollHaltedLeds(void)
{
  /* SysTick continues after Board_StopIO(). Never delay diagnostic CAN. */
  uint32_t now = HAL_GetTick();
  if (now - haltedLedLastMs >= HALTED_LED_HALF_PERIOD_MS) {
    haltedLedLastMs = now;
    HAL_GPIO_TogglePin(GPIOD, STATUS_LED_PINS);
  }
}

void Board_Fatal(void)
{
  Error_Handler();
}

/* HAL callbacks. The foreground owns all control and protocol processing. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *tim)
{
  if (tim == &htim6)
    App_OnControlTick(Board_NowUs());
  else if (tim == &htim7)
    App_OnReportTick();
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
  if (pin == K1_Pin)
    exc_btn_isPressed = true;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
  if (can != &hcan1)
    return;

  /* At most one full hardware FIFO per interrupt. */
  for (unsigned n = 0; n < 3u && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0); ++n)
  {
    /* Releasing FIFO0 in HAL can clear the write-one-to-clear overrun flag. */
    if (Board_CanRxOverrun()) {
      App_OnCanRxFault(CAN_DETAIL_RX_FIFO_OVERRUN);
      (void)HAL_CAN_DeactivateNotification(can, CAN_IT_RX_FIFO0_MSG_PENDING);
      break;
    }
    CAN_RxHeaderTypeDef header;
    CAN_Frame frame;
    if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, frame.data) == HAL_OK)
    {
      if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA)
        continue;
      frame.id = header.StdId;
      frame.dlc = header.DLC;
      if (App_OnCanRx(&frame))
        continue;
      App_OnCanRxFault(CAN_DETAIL_RX_QUEUE_FULL);
    } else {
      App_OnCanRxFault(CAN_DETAIL_RX_READ_FAILED);
    }
    (void)HAL_CAN_DeactivateNotification(can, CAN_IT_RX_FIFO0_MSG_PENDING);
    break;
  }
}

/* Forward UART events immediately so direction switching stays in the IRQ. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (servoBound && huart == &huart6)
    DXL_OnTxComplete(&dxl);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (servoBound && huart == &huart6)
    DXL_OnUartError(&dxl, huart->ErrorCode);
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *huart)
{
  if (servoBound && huart == &huart6)
    DXL_OnRxStopped(&dxl);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  /* Clock setup can fail before MX_GPIO_Init(). Configure only the LEDs. */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  GPIO_InitTypeDef leds = {
      .Pin = STATUS_LED_PINS, .Mode = GPIO_MODE_OUTPUT_PP,
      .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_LOW
  };
  HAL_GPIO_WritePin(GPIOD, STATUS_LED_PINS, GPIO_PIN_SET);
  HAL_GPIO_Init(GPIOD, &leds);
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
