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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();   /* LR1121 IRQ = PE15 */
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(FlashCs_GPIO_Port, FlashCs_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LR1121_NSS_GPIO_Port, LR1121_NSS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, LR1121_RESET_Pin|SX_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(SX_REST_GPIO_Port, SX_REST_Pin, GPIO_PIN_SET);            /* PE14 */
  HAL_GPIO_WritePin(GPIOE, SX_TX_Pin|SX_RX_Pin, GPIO_PIN_RESET);              /* PE11/PE10 */
  HAL_GPIO_WritePin(GPIOA, SX1_CS_Pin, GPIO_PIN_SET);                         /* PA15 */
  HAL_GPIO_WritePin(GPIOD, SX1_REST_Pin, GPIO_PIN_SET);                       /* PD3 */
  HAL_GPIO_WritePin(GPIOA, SX1_SW1_Pin|SX1_SW2_Pin, GPIO_PIN_RESET);          /* PA11/PA10 */
  HAL_GPIO_WritePin(GPIOE, SX2_CS_Pin|SX2_REST_Pin, GPIO_PIN_SET);            /* PE4/PE1 */
  HAL_GPIO_WritePin(GPIOC, SX2_SW1_Pin|SX2_SW2_Pin, GPIO_PIN_RESET);          /* PC9/PC8 */

  /*Configure GPIO pin : FlashCs_Pin */
  GPIO_InitStruct.Pin = FlashCs_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(FlashCs_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LR1121_NSS_Pin */
  GPIO_InitStruct.Pin = LR1121_NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LR1121_NSS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LR1121_RESET_Pin SX_CS_Pin */
  GPIO_InitStruct.Pin = LR1121_RESET_Pin|SX_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : SX_BUSY_Pin LR1121_BUSY_Pin SX2_BUSY_Pin (PB14/PB8/PB6) */
  GPIO_InitStruct.Pin = SX_BUSY_Pin|LR1121_BUSY_Pin|SX2_BUSY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;   /* 下拉,避免 BUSY 线浮空被射频噪声读成"忙" */
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : SX1_BUSY_Pin (PD4) */
  GPIO_InitStruct.Pin = SX1_BUSY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(SX1_BUSY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SX1262_0 输出 SX_REST_Pin SX_TX_Pin SX_RX_Pin (PE14/PE11/PE10) */
  GPIO_InitStruct.Pin = SX_REST_Pin|SX_TX_Pin|SX_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : SX1262_1 输出 SX1_CS_Pin SX1_SW1_Pin SX1_SW2_Pin (PA15/PA11/PA10) */
  GPIO_InitStruct.Pin = SX1_CS_Pin|SX1_SW1_Pin|SX1_SW2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : SX1_REST_Pin (PD3) */
  GPIO_InitStruct.Pin = SX1_REST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SX1_REST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SX1262_2 输出 SX2_CS_Pin SX2_REST_Pin (PE4/PE1) */
  GPIO_InitStruct.Pin = SX2_CS_Pin|SX2_REST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : SX1262_2 输出 SX2_SW1_Pin SX2_SW2_Pin (PC9/PC8) */
  GPIO_InitStruct.Pin = SX2_SW1_Pin|SX2_SW2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : DIO2 输入观察点 SX_DIO2_Pin (PE12) */
  GPIO_InitStruct.Pin = SX_DIO2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;   /* 芯片输出,MCU 不驱动 */
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SX_DIO2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SX1_DIO2_Pin (PA9) */
  GPIO_InitStruct.Pin = SX1_DIO2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SX1_DIO2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SX2_DIO2_Pin (PC7) */
  GPIO_InitStruct.Pin = SX2_DIO2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SX2_DIO2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SX_IQ_Pin (PE0,EXTI0) */
  GPIO_InitStruct.Pin = SX_IQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;   /* DIO1 事件拉高,清 IRQ 后回低:上升沿=1 次事件 */
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SX_IQ_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SX1_IRQ_Pin (PD5,EXTI9_5) */
  GPIO_InitStruct.Pin = SX1_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SX1_IRQ_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SX2_IRQ_Pin (PC13,EXTI15_10) */
  GPIO_InitStruct.Pin = SX2_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SX2_IRQ_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LR1121_IRQ_Pin (PE15,EXTI15_10) */
  GPIO_InitStruct.Pin = LR1121_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(LR1121_IRQ_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */