/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2022 STMicroelectronics.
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
#include "system_setup.h"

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

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, pRY7_Pin|pRy8_Pin|pSD_Pin|pRY2_Pin
                          |pRY3_Pin|pRY4_Pin|pRY5_Pin|pRY6_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, FND_SDAT_Pin|FND_SCLK_Pin|FND_LATCH_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(pRY1_GPIO_Port, pRY1_Pin, GPIO_PIN_RESET);

  /* Select the internal pull-up before PC0 is configured as pEMR input. */
  HAL_GPIO_WritePin(pEMR_GPIO_Port, pEMR_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : pIO_BP_Pin pEMR_Pin pIO_BN_Pin */
  GPIO_InitStruct.Pin = pIO_BP_Pin|pEMR_Pin|pIO_BN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : pRY7_Pin pRy8_Pin pRY2_Pin pRY3_Pin
                           pRY4_Pin pRY5_Pin pRY6_Pin */
  GPIO_InitStruct.Pin = pRY7_Pin|pRy8_Pin|pRY2_Pin|pRY3_Pin
                          |pRY4_Pin|pRY5_Pin|pRY6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : pSD_Pin */
  GPIO_InitStruct.Pin = pSD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(pSD_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : CAN_ID_Pin pIO_AP_Pin pIO_AN_Pin */
  GPIO_InitStruct.Pin = CAN_ID_Pin|pIO_AP_Pin|pIO_AN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : FND_SDAT_Pin FND_SCLK_Pin FND_LATCH_Pin */
  GPIO_InitStruct.Pin = FND_SDAT_Pin|FND_SCLK_Pin|FND_LATCH_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : pRY1_Pin */
  GPIO_InitStruct.Pin = pRY1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(pRY1_GPIO_Port, &GPIO_InitStruct);

}

/* USER CODE BEGIN 2 */
//__HAL_AFIO_REMAP_PD01_ENABLE();
//__HAL_RCC_AFIO_CLK_ENABLE();
/* USER CODE END 2 */
