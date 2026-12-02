#include "main.h"
#include "ili9341.h"
#include "gfx01m2_conf.h"

SPI_HandleTypeDef hspi1;

/* Firmware version selector:
 *   FAST_BLINK 0 -> v1.0, LD1 toggles every 500 ms (slow, "before" image)
 *   FAST_BLINK 1 -> v2.0, LD1 toggles every 100 ms (fast, "after" image)
 * Edit the default below, or override at configure time with
 *   cmake --preset Debug -DFAST_BLINK=1                                    */
#ifndef FAST_BLINK
#define FAST_BLINK 0
#endif

#if FAST_BLINK
#define BLINK_DELAY_MS   100
#define VERSION_STRING   "VERSION 2.0"
#define STATUS_STRING    "FIRMWARE UPDATED"
#else
#define BLINK_DELAY_MS   500
#define VERSION_STRING   "VERSION 1.0"
#define STATUS_STRING    "ORIGINAL FIRMWARE"
#endif

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_SPI1_Init();

    // Initialize LCD
    ILI9341_Init(&hspi1);
    ILI9341_FillScreen(ILI9341_COLOR_BLACK);

    // Display title
    ILI9341_DrawString(30, 20, "USB BOOTLOADER",
        ILI9341_COLOR_WHITE, ILI9341_COLOR_BLACK, 2);

    ILI9341_DrawHLine(10, 50, 220, ILI9341_COLOR_WHITE);

    // Display firmware version
    ILI9341_DrawString(21, 100, VERSION_STRING,
        ILI9341_COLOR_CYAN, ILI9341_COLOR_BLACK, 3);

    // Display application status
    ILI9341_DrawString(24, 160, STATUS_STRING,
        ILI9341_COLOR_CYAN, ILI9341_COLOR_BLACK, 2);

    // Display project information
    ILI9341_DrawString(30, 270, "ECGR 4101 - LAB 3",
        ILI9341_COLOR_WHITE, ILI9341_COLOR_BLACK, 2);

    while (1)
    {
        HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
        HAL_Delay(BLINK_DELAY_MS);
    }
}

void SystemClock_Config(void)
{
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();   // LCD DC pin (PB10)
  __HAL_RCC_GPIOC_CLK_ENABLE();   // LD1 (PC7)

  HAL_GPIO_WritePin(LD1_GPIO_Port, LD1_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin   = LD1_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

  HAL_GPIO_Init(LD1_GPIO_Port, &GPIO_InitStruct);

  // Enable GPIO and SPI1 clocks
__HAL_RCC_GPIOA_CLK_ENABLE();
__HAL_RCC_SPI1_CLK_ENABLE();

  // Set LCD control pins to their initial states
  HAL_GPIO_WritePin(GPIOA, LCD_CS_Pin | LCD_RESET_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, LCD_DC_Pin, GPIO_PIN_RESET);

  // Configure LCD CS and RESET pins
  GPIO_InitStruct.Pin = LCD_CS_Pin | LCD_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // Configure LCD DC pin
  GPIO_InitStruct.Pin = LCD_DC_Pin;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  // Configure SPI1 pins
  GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

static void MX_SPI1_Init(void)
{
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 7;

    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}