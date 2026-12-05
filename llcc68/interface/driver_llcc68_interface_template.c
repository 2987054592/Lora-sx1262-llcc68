/**
 * Copyright (c) 2015 - present LibDriver All rights reserved
 *
 * The MIT License (MIT)
 *
 * @file      driver_llcc68_interface_template.c
 * @brief     driver llcc68 interface source file (STM32 HAL, context 透传版)
 *
 * LLCC68 的 interface 回调签名带 lora_if_ctx_t *ctx(见 driver_llcc68.h)。
 * ctx 即 LoraInstance 的第一个成员,强转回 inst 拿硬件;
 * 单实例也走同一套机制,与 SX1262 形态完全一致,将来加第二颗
 * 只需扩锁表(把 SLOTS 改 N、sx_if_index 类似的映射改 N),无需新符号。
 */

#include "driver_llcc68_interface.h"
#include "spi.h"
#include "main.h"
#include "cmsis_os.h"
#include <stdarg.h>
#include <stdio.h>

/* LLCC68 当前有且只有一颗:id=0 -> slot 0 */
#define LLCC68_IF_SLOTS 1
static osMutexId_t s_llcc68_mutex[LLCC68_IF_SLOTS];

static LoraInstance *lc_if_inst(lora_if_ctx_t *ctx)
{
    LoraInstance *inst = (LoraInstance *)ctx;

    if (inst == NULL || inst->hw.spi == NULL || inst->hw.cs.Gpio == NULL ||
        inst->hw.busy.Gpio == NULL || inst->hw.reset.Gpio == NULL)
    {
        return NULL;
    }
    for (int i = 0; i < LLCC68_IF_SLOTS; i++)
    {
        if (s_llcc68_mutex[i] == NULL)
        {
            s_llcc68_mutex[i] = osMutexNew(NULL);
        }
    }
    return inst;
}

/* 等待 BUSY 拉低(有界超时,芯片异常时不会永久卡死调用者) */
static void lc_if_wait_busy(LoraInstance *inst)
{
    uint32_t t0 = HAL_GetTick();

    while (HAL_GPIO_ReadPin(inst->hw.busy.Gpio,
                            inst->hw.busy.pin) == GPIO_PIN_SET)
    {
        if (HAL_GetTick() - t0 > 200)
        {
            break;
        }
    }
}

/* ==================== 12 个 interface 回调(签名与 driver_llcc68.h 一致) ==================== */

uint8_t llcc68_interface_spi_init(lora_if_ctx_t *ctx)
{
    LoraInstance *inst = lc_if_inst(ctx);

    if (inst == NULL)
    {
        return 1;
    }
    return 0;
}

uint8_t llcc68_interface_spi_deinit(lora_if_ctx_t *ctx)
{
    (void)ctx;
    return 0;
}

uint8_t llcc68_interface_spi_write_read(lora_if_ctx_t *ctx, uint8_t *in_buf,
                                        uint32_t in_len, uint8_t *out_buf,
                                        uint32_t out_len)
{
    HAL_StatusTypeDef st = HAL_OK;
    LoraInstance *inst = lc_if_inst(ctx);

    if (inst == NULL)
    {
        return 1;
    }
    if (osMutexAcquire(s_llcc68_mutex[0], osWaitForever) != osOK)
    {
        return 1;
    }
    lc_if_wait_busy(inst);
    HAL_GPIO_WritePin(inst->hw.cs.Gpio, inst->hw.cs.pin, GPIO_PIN_RESET);

    if (out_buf == NULL || out_len == 0)
    {
        st = HAL_SPI_Transmit(inst->hw.spi, in_buf, in_len, HAL_MAX_DELAY);
        lc_if_wait_busy(inst);
    }
    else
    {
        st = HAL_SPI_Transmit(inst->hw.spi, in_buf, in_len, HAL_MAX_DELAY);
        if (st == HAL_OK)
        {
            lc_if_wait_busy(inst);
            st = HAL_SPI_Receive(inst->hw.spi, out_buf, out_len, HAL_MAX_DELAY);
        }
    }
    HAL_GPIO_WritePin(inst->hw.cs.Gpio, inst->hw.cs.pin, GPIO_PIN_SET);
    osMutexRelease(s_llcc68_mutex[0]);

    return (st == HAL_OK) ? 0 : 1;
}

uint8_t llcc68_interface_reset_gpio_init(lora_if_ctx_t *ctx)
{
    (void)ctx;
    return 0;
}

uint8_t llcc68_interface_reset_gpio_deinit(lora_if_ctx_t *ctx)
{
    (void)ctx;
    return 0;
}

uint8_t llcc68_interface_reset_gpio_write(lora_if_ctx_t *ctx, uint8_t data)
{
    LoraInstance *inst = lc_if_inst(ctx);

    if (inst == NULL)
    {
        return 1;
    }
    HAL_GPIO_WritePin(inst->hw.reset.Gpio, inst->hw.reset.pin,
                      data ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return 0;
}

uint8_t llcc68_interface_busy_gpio_init(lora_if_ctx_t *ctx)
{
    (void)ctx;
    return 0;
}

uint8_t llcc68_interface_busy_gpio_deinit(lora_if_ctx_t *ctx)
{
    (void)ctx;
    return 0;
}

uint8_t llcc68_interface_busy_gpio_read(lora_if_ctx_t *ctx, uint8_t *value)
{
    LoraInstance *inst = lc_if_inst(ctx);

    if (inst == NULL || value == NULL)
    {
        return 1;
    }
    *value = (HAL_GPIO_ReadPin(inst->hw.busy.Gpio,
                               inst->hw.busy.pin) == GPIO_PIN_SET) ? 1 : 0;
    return 0;
}

void llcc68_interface_delay_ms(lora_if_ctx_t *ctx, uint32_t ms)
{
    (void)ctx;
    HAL_Delay(ms);
}

void llcc68_interface_debug_print(lora_if_ctx_t *ctx, const char *const fmt, ...)
{
    va_list args;

    (void)ctx;
    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);
}

void llcc68_interface_receive_callback(lora_if_ctx_t *ctx, uint16_t type,
                                       uint8_t *buf, uint16_t len)
{
    LoraInstance *inst = (LoraInstance *)ctx;

    if (inst != NULL && inst->callBack != NULL)
    {
        inst->callBack(type, buf, len);
    }
}
