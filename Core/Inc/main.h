/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define FlashCs_Pin GPIO_PIN_6
#define FlashCs_GPIO_Port GPIOF
#define LC68_TX_Pin GPIO_PIN_3
#define LC68_TX_GPIO_Port GPIOH
#define LC68_CS_Pin GPIO_PIN_4
#define LC68_CS_GPIO_Port GPIOA
#define LC68_REST_Pin GPIO_PIN_0
#define LC68_REST_GPIO_Port GPIOB
#define LC68_RX_Pin GPIO_PIN_1
#define LC68_RX_GPIO_Port GPIOB
#define SX_BUSY_Pin GPIO_PIN_14
#define SX_BUSY_GPIO_Port GPIOB
#define USART_TX_Pin GPIO_PIN_12
#define USART_TX_GPIO_Port GPIOC
#define USART_RX_Pin GPIO_PIN_2
#define USART_RX_GPIO_Port GPIOD
/* SX1262_0(SPI2):RESET/IRQ/SW 与 MCU0 对齐(PB9/PB14 不变) */
#define SX_IQ_Pin GPIO_PIN_0
#define SX_IQ_GPIO_Port GPIOE
#define SX_IQ_EXTI_IRQn EXTI0_IRQn
#define SX_REST_Pin GPIO_PIN_14
#define SX_REST_GPIO_Port GPIOE
#define SX_TX_Pin GPIO_PIN_11          /* ANT_SW2:TX 通路 */
#define SX_TX_GPIO_Port GPIOE
#define SX_RX_Pin GPIO_PIN_10          /* ANT_SW1:RX 通路 */
#define SX_RX_GPIO_Port GPIOE
#define SX_DIO2_Pin GPIO_PIN_12        /* 芯片输出,MCU 只做输入观察 */
#define SX_DIO2_GPIO_Port GPIOE
#define LC_IQ_Pin GPIO_PIN_12
#define LC_IQ_GPIO_Port GPIOC
#define LC_IQ_EXTI_IRQn EXTI15_10_IRQn
#define LC68_BUSY_Pin GPIO_PIN_8
#define LC68_BUSY_GPIO_Port GPIOB
#define SX_CS_Pin GPIO_PIN_9
#define SX_CS_GPIO_Port GPIOB

/* SX1262_1(SPI3) */
#define SX1_CS_Pin          GPIO_PIN_15   /* PA15(仅 SWD) */
#define SX1_CS_GPIO_Port    GPIOA
#define SX1_BUSY_Pin        GPIO_PIN_4
#define SX1_BUSY_GPIO_Port  GPIOD
#define SX1_REST_Pin        GPIO_PIN_3
#define SX1_REST_GPIO_Port  GPIOD
#define SX1_IRQ_Pin         GPIO_PIN_5
#define SX1_IRQ_GPIO_Port   GPIOD
#define SX1_IRQ_EXTI_IRQn   EXTI9_5_IRQn
#define SX1_SW1_Pin         GPIO_PIN_11   /* ANT_SW1:RX 通路 */
#define SX1_SW1_GPIO_Port   GPIOA
#define SX1_SW2_Pin         GPIO_PIN_10   /* ANT_SW2:TX 通路 */
#define SX1_SW2_GPIO_Port   GPIOA
#define SX1_DIO2_Pin        GPIO_PIN_9    /* 芯片输出,MCU 只做输入观察 */
#define SX1_DIO2_GPIO_Port  GPIOA

/* SX1262_2(SPI4) */
#define SX2_CS_Pin          GPIO_PIN_4    /* PE4 */
#define SX2_CS_GPIO_Port    GPIOE
#define SX2_BUSY_Pin        GPIO_PIN_6
#define SX2_BUSY_GPIO_Port  GPIOB
#define SX2_REST_Pin        GPIO_PIN_1
#define SX2_REST_GPIO_Port  GPIOE
#define SX2_IRQ_Pin         GPIO_PIN_13
#define SX2_IRQ_GPIO_Port   GPIOC
#define SX2_IRQ_EXTI_IRQn   EXTI15_10_IRQn
#define SX2_SW1_Pin         GPIO_PIN_9    /* ANT_SW1:RX 通路 */
#define SX2_SW1_GPIO_Port   GPIOC
#define SX2_SW2_Pin         GPIO_PIN_8    /* ANT_SW2:TX 通路 */
#define SX2_SW2_GPIO_Port   GPIOC
#define SX2_DIO2_Pin        GPIO_PIN_7    /* 芯片输出,MCU 只做输入观察 */
#define SX2_DIO2_GPIO_Port  GPIOC

/* LR1121(替换原 LLCC68 的硬件位置):SPI1 + PA4/PB0/PB8/PE15。
 * 注意:DIO11/DIO12(PE7/PE8)是芯片的 32k 晶振脚,MCU 侧不配置。
 * 旧的 LC68_* 宏暂留,等 LoraManager 完成实例切换后删除。 */
#define LR1121_NSS_Pin          GPIO_PIN_4
#define LR1121_NSS_GPIO_Port    GPIOA
#define LR1121_RESET_Pin        GPIO_PIN_0
#define LR1121_RESET_GPIO_Port  GPIOB
#define LR1121_BUSY_Pin         GPIO_PIN_8
#define LR1121_BUSY_GPIO_Port   GPIOB
#define LR1121_IRQ_Pin          GPIO_PIN_15
#define LR1121_IRQ_GPIO_Port    GPIOE
#define LR1121_IRQ_EXTI_IRQn    EXTI15_10_IRQn

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */