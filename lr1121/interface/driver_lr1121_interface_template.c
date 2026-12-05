/**
 * Copyright (c) 2015 - present LibDriver All rights reserved
 *
 * The MIT License (MIT)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 *
 * @file      driver_lr1121_interface_template.c
 * @brief     driver lr1121 interface source file (STM32 HAL)
 * @version   1.0.0
 * @author    Shifeng Li
 * @date      2026-12-02
 *
 * <h3>history</h3>
 * <table>
 * <tr><th>Date        <th>Version  <th>Author      <th>Description
 * <tr><td>2026/12/02  <td>1.0      <td>Shifeng Li  <td>first upload
 * </table>
 */

#include "driver_lr1121_interface.h"
#include "spi.h"
#include "main.h"
#include "cmsis_os.h"

/* =====================================================================
 * 【预览】多实例改造:由"全局静态单实例"改为"context 透传"
 *
 * Semtech 官方 lr11xx 驱动的每个 API 第一参数都是 const void *context,
 * 并一路透传到这里的 lr11xx_hal_*,所以直接把 LoraInstance* 当 context
 * 传入即可支持任意多颗 LR1121 —— 不需要静态槽位数组、不需要多套符号、
 * 也不需要每次操作前 set_instance。
 *
 * 原实现的 s_lr1121_inst 全局单槽 + lr1121_interface_set_instance()
 * 只支持一颗,第二颗会覆盖第一颗,已移除。
 * ===================================================================== */

/* SPI 互斥锁仍然全局一把:SPI 总线是共享资源,跨芯片也必须串行化。
 * (SX1262 是每槽位一把锁,那是因为它每个槽位可能在不同 SPI 上;
 *  LR1121 这里若多颗共用一个 SPI,全局锁反而是正确的。)
 * 若将来多颗 LR1121 挂不同 SPI,再改成按 context->hw.spi 索引的锁数组。 */
static osMutexId_t s_lr1121_spi_mutex = NULL;

/* 兼容保留:旧调用点若仍调用它,变成空操作(不再需要静态实例)。
 * LoraDevice.c 里的 lora_lr1121_bind 调用可删可留。 */
void lr1121_interface_set_instance(LoraInstance *inst)
{
    (void)inst;
    if (s_lr1121_spi_mutex == NULL)
    {
        s_lr1121_spi_mutex = osMutexNew(NULL);
    }
}

/**
 * @brief     interface delay ms
 * @param[in] ms time
 * @note      none
 */
void lr1121_interface_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

/* 从 context 取实例,统一判空 + 懒建锁。所有 HAL 函数入口先调它。
 * 锁在这里建,不再依赖 lr1121_interface_set_instance(那已成空操作)。 */
static LoraInstance *lr_inst_from_context(const void *context)
{
    LoraInstance *inst = (LoraInstance *)context;
    if (inst == NULL || inst->hw.spi == NULL || inst->hw.cs.Gpio == NULL ||
        inst->hw.busy.Gpio == NULL || inst->hw.reset.Gpio == NULL)
    {
        return NULL;
    }
    if (s_lr1121_spi_mutex == NULL)
    {
        s_lr1121_spi_mutex = osMutexNew(NULL);
    }
    return inst;
}

/* 等待 BUSY 拉低(芯片就绪):LR11XX 忙时不接受时钟。超时保护防卡死。 */
static void lr_wait_busy(LoraInstance *inst)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GPIO_ReadPin(inst->hw.busy.Gpio, inst->hw.busy.pin) == GPIO_PIN_SET)
    {
        if (HAL_GetTick() - t0 > 200)
        {
            break;
        }
    }
}

/* 释放 NSS(结束一次 SPI 访问) */
static void lr_nss_high(LoraInstance *inst)
{
    HAL_GPIO_WritePin(inst->hw.cs.Gpio, inst->hw.cs.pin, GPIO_PIN_SET);
}

/* 拉低 NSS(开始一次 SPI 访问) */
static void lr_nss_low(LoraInstance *inst)
{
    HAL_GPIO_WritePin(inst->hw.cs.Gpio, inst->hw.cs.pin, GPIO_PIN_RESET);
}

/* 纯 SPI 发送 */
static lr11xx_hal_status_t lr_spi_transmit(LoraInstance *inst, const uint8_t *data, uint16_t length)
{
    if (HAL_SPI_Transmit(inst->hw.spi, (uint8_t *)data, length, HAL_MAX_DELAY) != HAL_OK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }
    return LR11XX_HAL_STATUS_OK;
}

/* 读 length 字节,全文周期 MOSI 只发 LR11XX_NOP(0x00)。
 * 官方驱动要求:读数据期间 MOSI 必须是零,否则非零值会被当作命令解释。
 * 用逐字节 TransmitReceive 而不是 Receive,保证 MOSI 恒为 0。 */
static lr11xx_hal_status_t lr_spi_receive(LoraInstance *inst, uint8_t *data, uint16_t length)
{
    uint8_t nop = LR11XX_NOP;
    for (uint16_t i = 0; i < length; i++)
    {
        if (HAL_SPI_TransmitReceive(inst->hw.spi, &nop, &data[i], 1, HAL_MAX_DELAY) != HAL_OK)
        {
            return LR11XX_HAL_STATUS_ERROR;
        }
    }
    return LR11XX_HAL_STATUS_OK;
}

/**
 * @brief     LR11XX HAL data transfer - write
 * @param[in] *context LoraInstance*（本芯片实例）
 * @param[in] *command pointer to the buffer to be transmitted
 * @param[in] command_length size of the buffer to be transmitted
 * @param[in] *data pointer to the buffer to be transmitted
 * @param[in] data_length size of the buffer to be transmitted
 * @return    status code
 * @note      NSS 全程拉低,命令+数据一次发出,结束拉高
 */
lr11xx_hal_status_t lr11xx_hal_write(const void *context, const uint8_t *command,
                                     const uint16_t command_length,
                                     const uint8_t *data, const uint16_t data_length)
{
    lr11xx_hal_status_t st;
    LoraInstance *inst = lr_inst_from_context(context);

    if (inst == NULL || s_lr1121_spi_mutex == NULL ||
        osMutexAcquire(s_lr1121_spi_mutex, osWaitForever) != osOK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }

    lr_wait_busy(inst);
    lr_nss_low(inst);
    st = lr_spi_transmit(inst, command, command_length);
    if ((st == LR11XX_HAL_STATUS_OK) && (data != NULL) && (data_length > 0))
    {
        st = lr_spi_transmit(inst, data, data_length);
    }
    lr_nss_high(inst);

    osMutexRelease(s_lr1121_spi_mutex);
    return st;
}

/**
 * @brief     LR11XX HAL data transfer - read (两段式)
 * @param[in] *context LoraInstance*（本芯片实例）
 * @note      写命令 → 释放 NSS → 重新拉低 → 读 1 字节 dummy → 读数据。
 */
lr11xx_hal_status_t lr11xx_hal_read(const void *context, const uint8_t *command,
                                    const uint16_t command_length,
                                    uint8_t *data, const uint16_t data_length)
{
    uint8_t dummy;
    lr11xx_hal_status_t st;
    LoraInstance *inst = lr_inst_from_context(context);

    if (inst == NULL || s_lr1121_spi_mutex == NULL ||
        osMutexAcquire(s_lr1121_spi_mutex, osWaitForever) != osOK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }

    /* 第一段:发命令 */
    lr_wait_busy(inst);
    lr_nss_low(inst);
    st = lr_spi_transmit(inst, command, command_length);
    lr_nss_high(inst);
    if (st != LR11XX_HAL_STATUS_OK)
    {
        osMutexRelease(s_lr1121_spi_mutex);
        return st;
    }

    /* 等待芯片处理完命令(BUSY 拉低) */
    lr_wait_busy(inst);

    /* 第二段:重新拉低 NSS,先读 1 字节 dummy,再读应答数据 */
    lr_nss_low(inst);
    st = lr_spi_receive(inst, &dummy, 1);
    if (st == LR11XX_HAL_STATUS_OK)
    {
        st = lr_spi_receive(inst, data, data_length);
    }
    lr_nss_high(inst);

    osMutexRelease(s_lr1121_spi_mutex);
    return st;
}

/**
 * @brief     LR11XX HAL direct read from SPI bus
 * @param[in] *context LoraInstance*（本芯片实例）
 * @note      仅用于 system/bootloader get_status,无命令段,直接拉低 NSS 读。
 */
lr11xx_hal_status_t lr11xx_hal_direct_read(const void *context, uint8_t *data,
                                           const uint16_t data_length)
{
    lr11xx_hal_status_t st;
    LoraInstance *inst = lr_inst_from_context(context);

    if (inst == NULL || s_lr1121_spi_mutex == NULL ||
        osMutexAcquire(s_lr1121_spi_mutex, osWaitForever) != osOK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }

    lr_wait_busy(inst);
    lr_nss_low(inst);
    st = lr_spi_receive(inst, data, data_length);
    lr_nss_high(inst);

    osMutexRelease(s_lr1121_spi_mutex);
    return st;
}

/**
 * @brief     LR11XX HAL reset the radio
 * @param[in] *context LoraInstance*（本芯片实例）
 */
lr11xx_hal_status_t lr11xx_hal_reset(const void *context)
{
    LoraInstance *inst = lr_inst_from_context(context);

    if (inst == NULL)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }
    HAL_GPIO_WritePin(inst->hw.reset.Gpio, inst->hw.reset.pin, GPIO_PIN_RESET);
    lr1121_interface_delay_ms(10);
    HAL_GPIO_WritePin(inst->hw.reset.Gpio, inst->hw.reset.pin, GPIO_PIN_SET);
    HAL_Delay(5);
    lr_wait_busy(inst);

    return LR11XX_HAL_STATUS_OK;
}

/**
 * @brief     LR11XX HAL wake the radio up
 * @param[in] *context LoraInstance*（本芯片实例）
 */
lr11xx_hal_status_t lr11xx_hal_wakeup(const void *context)
{
    LoraInstance *inst = lr_inst_from_context(context);

    if (inst == NULL || s_lr1121_spi_mutex == NULL ||
        osMutexAcquire(s_lr1121_spi_mutex, osWaitForever) != osOK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }
    lr_nss_low(inst);
    lr1121_interface_delay_ms(1);
    lr_nss_high(inst);
    lr_wait_busy(inst);
    osMutexRelease(s_lr1121_spi_mutex);

    return LR11XX_HAL_STATUS_OK;
}

/**
 * @brief     LR11XX HAL abort a blocking command
 * @param[in] *context LoraInstance*（本芯片实例）
 */
lr11xx_hal_status_t lr11xx_hal_abort_blocking_cmd(const void *context)
{
    LoraInstance *inst = lr_inst_from_context(context);

    if (inst == NULL || s_lr1121_spi_mutex == NULL ||
        osMutexAcquire(s_lr1121_spi_mutex, osWaitForever) != osOK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }
    lr_nss_low(inst);
    lr1121_interface_delay_ms(3);
    lr_nss_high(inst);
    osMutexRelease(s_lr1121_spi_mutex);

    return LR11XX_HAL_STATUS_OK;
}
