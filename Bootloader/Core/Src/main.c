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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define APP_ADDRESS 0x08010000U
#define APP_MAX_SIZE (960U * 1024U)
#define APP_END_ADDRESS (APP_ADDRESS + APP_MAX_SIZE)
#define APP_PAGE_SIZE 2048U
#define APP_START_PAGE 32U
#define APP_PAGE_COUNT 480U

/* One-byte status replies sent back to the PC over the CDC port */
#define BL_STATUS_READY 'R'   /* app region erased, send the image  */
#define BL_STATUS_DONE  'K'   /* whole image programmed             */
#define BL_STATUS_ERROR 'E'   /* bad size, erase or program failure */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef hlpuart1;

/* USER CODE BEGIN PV */
extern uint8_t usbBuffer[];
extern volatile uint32_t usbLength;
extern volatile uint8_t usbDataReady;
extern USBD_HandleTypeDef hUsbDeviceFS;

uint32_t firmwareSize = 0;
uint32_t bytesReceived = 0;
uint8_t headerBytes = 0;
uint8_t updateMode = 0;
uint8_t appImageIncomplete = 0;   /* set once the app region is erased, cleared
                                     when a full image has been written */

uint32_t flashAddress = APP_ADDRESS;
uint8_t flashBuffer[8];
uint8_t flashBufferIndex = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_LPUART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef EraseApplicationFlash(void);
static HAL_StatusTypeDef ProgramFlashDoubleWord(void);
static void JumpToApplication(void);
static void ResetTransferState(void);
static void ReportStatus(uint8_t status);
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
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USB_DEVICE_Init();   /* Starts USB enumeration - your laptop will show a new
                              virtual COM port once this call returns. */

  /* Update protocol (see Python_Sender/send_firmware.py):
       1. PC sends the image size as a 4-byte little-endian integer.
       2. Bootloader erases the 480 application pages, replies 'R'.
       3. PC streams the raw .bin; bytes are buffered into double words and
          programmed from 0x08010000 upward.
       4. After the last byte (padded with 0xFF) the bootloader replies 'K'
          and turns LD2 on. Any failure replies 'E' and turns LD3 on.
     The bootloader idles here until either a transfer starts or the User
     button (B1) is pressed, which launches the installed application. */

  while (1)
  {
    /* CDC_Receive_FS() (usbd_cdc_if.c) copies each USB packet into
       usbBuffer and sets usbDataReady; the OUT endpoint stays NAKed until
       the packet is processed here, which paces the host automatically. */
    if (usbDataReady)
    {
      for (uint32_t i = 0; i < usbLength; i++)
      {
        if (headerBytes < 4)
        {
          /* Start of transfer: 4-byte little-endian image size */
          firmwareSize |= ((uint32_t)usbBuffer[i] << (8 * headerBytes));
          headerBytes++;

          if (headerBytes == 4)
          {
            if (firmwareSize == 0 || firmwareSize > APP_MAX_SIZE)
            {
              ReportStatus(BL_STATUS_ERROR);
              ResetTransferState();
              break;
            }

            HAL_GPIO_WritePin(GPIOB, LD2_Pin | LD3_Pin, GPIO_PIN_RESET);
            appImageIncomplete = 1;

            /* Erase all 480 application pages (takes several seconds; the
               host is NAKed meanwhile because we haven't re-armed the OUT
               endpoint yet) */
            if (EraseApplicationFlash() != HAL_OK)
            {
              HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
              ReportStatus(BL_STATUS_ERROR);
              ResetTransferState();
              break;
            }

            updateMode = 1;
            ReportStatus(BL_STATUS_READY);
          }
        }
        else if (updateMode)
        {
          /* Accumulate bytes into an aligned double word */
          flashBuffer[flashBufferIndex++] = usbBuffer[i];
          bytesReceived++;

          /* End of transfer: pad the final partial double word with 0xFF */
          if (bytesReceived == firmwareSize)
          {
            while (flashBufferIndex < 8)
            {
              flashBuffer[flashBufferIndex++] = 0xFF;
            }
          }

          if (flashBufferIndex == 8 && ProgramFlashDoubleWord() != HAL_OK)
          {
            HAL_FLASH_Lock();
            HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
            ReportStatus(BL_STATUS_ERROR);
            ResetTransferState();
            break;
          }

          if (bytesReceived == firmwareSize)
          {
            HAL_FLASH_Lock();
            appImageIncomplete = 0;
            HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
            ReportStatus(BL_STATUS_DONE);
            ResetTransferState();
            break;   /* ignore anything sent after the image */
          }
        }
      }

      usbLength = 0;
      usbDataReady = 0;
      USBD_CDC_ReceivePacket(&hUsbDeviceFS);   /* re-arm for the next packet */
    }

    /* User button: launch the application, unless a transfer is in progress
       or the last one left the application region partially written */
    if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET &&
        !updateMode && !appImageIncomplete)
    {
      JumpToApplication();
    }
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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_9;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 71;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV6;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV4;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 209700;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_7B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  HAL_PWREx_EnableVddIO2();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, USB_PowerSwitchOn_Pin|SMPS_V1_Pin|SMPS_EN_Pin|SMPS_SW_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OverCurrent_Pin SMPS_PG_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin|SMPS_PG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_PowerSwitchOn_Pin SMPS_V1_Pin SMPS_EN_Pin SMPS_SW_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin|SMPS_V1_Pin|SMPS_EN_Pin|SMPS_SW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static HAL_StatusTypeDef EraseApplicationFlash(void)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t pageError = 0;

    // Make sure dual-bank mode is enabled
    if ((FLASH->OPTR & FLASH_OPTR_DUALBANK) == 0)
    {
        return HAL_ERROR;
    }

    // Unlock flash memory
    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return HAL_ERROR;
    }

    // Clear error flags left over from reset/debugger (e.g. OPTVERR, PGSERR);
    // any set flag makes the HAL erase/program calls fail
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    // Erase application pages in Bank 1
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = APP_START_PAGE;
    erase.NbPages = 224;

    if (HAL_FLASHEx_Erase(&erase, &pageError) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return HAL_ERROR;
    }

    // Erase application pages in Bank 2
    erase.Banks = FLASH_BANK_2;
    erase.Page = 0;
    erase.NbPages = 256;

    if (HAL_FLASHEx_Erase(&erase, &pageError) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return HAL_ERROR;
    }

    return HAL_OK;
}

static HAL_StatusTypeDef ProgramFlashDoubleWord(void)
{
    uint64_t data = 0;

    // Make sure we stay inside application memory
    if (flashAddress < APP_ADDRESS ||
        flashAddress > APP_END_ADDRESS - 8U ||
        (flashAddress % 8U) != 0)
    {
        return HAL_ERROR;
    }

    // Combine 8 bytes into one 64-bit value
    for (uint32_t i = 0; i < 8; i++)
    {
        data |= ((uint64_t)flashBuffer[i] << (8 * i));
    }

    // Write the double word to flash
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                          flashAddress, data) != HAL_OK)
    {
        return HAL_ERROR;
    }

    // Move to the next address
    flashAddress += 8;
    flashBufferIndex = 0;

    return HAL_OK;
}

static void ResetTransferState(void)
{
    firmwareSize = 0;
    headerBytes = 0;
    bytesReceived = 0;
    updateMode = 0;
    flashAddress = APP_ADDRESS;
    flashBufferIndex = 0;
}

static void ReportStatus(uint8_t status)
{
    static uint8_t txByte;   // must stay valid until the IN transfer finishes
    uint32_t start = HAL_GetTick();

    txByte = status;
    while (CDC_Transmit_FS(&txByte, 1) == USBD_BUSY &&
           (HAL_GetTick() - start) < 50U)
    {
    }
}

static void JumpToApplication(void)
{
    uint32_t appStack = *(volatile uint32_t *)APP_ADDRESS;
    uint32_t appReset = *(volatile uint32_t *)(APP_ADDRESS + 4U);

    // Check that the application has a valid stack pointer
    if (appStack <= 0x20000000U || appStack > 0x20040000U)
    {
        return;
    }

    // Check that the reset handler is inside application flash
    if (appReset < APP_ADDRESS || appReset >= APP_END_ADDRESS ||
        (appReset & 1U) == 0U)
    {
        return;
    }

    // Shut down USB and reset peripherals
    USBD_DeInit(&hUsbDeviceFS);
    HAL_RCC_DeInit();
    HAL_DeInit();

    // Disable interrupts
    __disable_irq();

    // Stop SysTick
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;

    // Clear enabled and pending interrupts
    for (uint32_t i = 0; i < 8; i++)
    {
        NVIC->ICER[i] = 0xFFFFFFFFU;
        NVIC->ICPR[i] = 0xFFFFFFFFU;
    }

    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk |
                SCB_ICSR_PENDSVCLR_Msk;

    // Relocate the interrupt vector table
    SCB->VTOR = APP_ADDRESS;

    __DSB();
    __ISB();

    // Set the application stack pointer and jump
    __asm volatile (
        "msr msp, %0\n"
        "cpsie i\n"
        "bx %1\n"
        :
        : "r" (appStack), "r" (appReset)
        : "memory"
    );

    __builtin_unreachable();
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
