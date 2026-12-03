/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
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
#include "gpio.h"

/* USER CODE BEGIN 0 */
#include <stdbool.h>

#define DATA_LED_PORT GPIOC
#define DATA_LED_PIN GPIO_PIN_8
#define DATA_LED_TIMEOUT_MS 2000u

static bool data_led_active;
static uint32_t data_led_last_tick;

static bool DataLedExpired(uint32_t now)
{
  return (uint32_t)(now - data_led_last_tick) >= DATA_LED_TIMEOUT_MS;
}

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

}

/* USER CODE BEGIN 2 */
void App_DataLedInit(void)
{
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = DATA_LED_PIN;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  /* LED1 is active high. Set the output latch before enabling the pin. */
  HAL_GPIO_WritePin(DATA_LED_PORT, DATA_LED_PIN, GPIO_PIN_RESET);
  HAL_GPIO_Init(DATA_LED_PORT, &gpio);
  data_led_active = false;
}

void App_DataLedNotify(void)
{
  const uint32_t now = HAL_GetTick();
  if (!data_led_active || DataLedExpired(now)) {
    HAL_GPIO_WritePin(DATA_LED_PORT, DATA_LED_PIN, GPIO_PIN_SET);
  } else {
    HAL_GPIO_TogglePin(DATA_LED_PORT, DATA_LED_PIN);
  }
  data_led_last_tick = now;
  data_led_active = true;
}

void App_DataLedProcess(void)
{
  if (data_led_active && DataLedExpired(HAL_GetTick())) {
    HAL_GPIO_WritePin(DATA_LED_PORT, DATA_LED_PIN, GPIO_PIN_RESET);
    data_led_active = false;
  }
}

/* USER CODE END 2 */
