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
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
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

/* 当前绑定的 LoRa 实例:引脚/SPI 全部从 inst->hw 读取(由 LoraDevice 在
 * bind 时注入),与 sx1262/llcc68 interface 一致。
 * context 参数由 lr11xx 官方驱动透传,本实现按约定忽略它,统一使用
 * 静态注入的实例,保证 6 个 lr11xx_hal_* 只对应一块固定底板。 */
static LoraInstance *s_lr1121_inst = NULL;

/* SPI 总线互斥锁:与 SX1262 一致的并发保护,CS/BUSY/SPI 事务必须原子,
 * 否则多任务交错会破坏芯片命令帧。 */
static osMutexId_t s_lr1121_spi_mutex = NULL;

/**
 * @brief  interface set instance
 * @param[in] *inst pointer to a LoraInstance
 * @note   none
 */
void lr1121_interface_set_instance(LoraInstance *inst)
{
    s_lr1121_inst = inst;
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

/* 等待 BUSY 拉低(芯片就绪):LR11XX 忙时不接受时钟。超时保护防卡死。 */
static void lr_wait_busy(void)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GPIO_ReadPin(s_lr1121_inst->hw.busy.Gpio, s_lr1121_inst->hw.busy.pin) == GPIO_PIN_SET)
    {
        if (HAL_GetTick() - t0 > 200)
        {
            break;
        }
    }
}

/* 释放 NSS(结束一次 SPI 访问) */
static void lr_nss_high(void)
{
    HAL_GPIO_WritePin(s_lr1121_inst->hw.cs.Gpio, s_lr1121_inst->hw.cs.pin, GPIO_PIN_SET);
}

/* 拉低 NSS(开始一次 SPI 访问) */
static void lr_nss_low(void)
{
    HAL_GPIO_WritePin(s_lr1121_inst->hw.cs.Gpio, s_lr1121_inst->hw.cs.pin, GPIO_PIN_RESET);
}

/* 纯 SPI 发送 */
static lr11xx_hal_status_t lr_spi_transmit(const uint8_t *data, uint16_t length)
{
    if (HAL_SPI_Transmit(s_lr1121_inst->hw.spi, (uint8_t *)data, length, HAL_MAX_DELAY) != HAL_OK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }
    return LR11XX_HAL_STATUS_OK;
}

/* 读 length 字节,全文周期 MOSI 只发 LR11XX_NOP(0x00)。
 * 官方驱动要求:读数据期间 MOSI 必须是零,否则非零值会被当作命令解释。
 * 用逐字节 TransmitReceive 而不是 Receive,保证 MOSI 恒为 0。 */
static lr11xx_hal_status_t lr_spi_receive(uint8_t *data, uint16_t length)
{
    uint8_t nop = LR11XX_NOP;
    for (uint16_t i = 0; i < length; i++)
    {
        if (HAL_SPI_TransmitReceive(s_lr1121_inst->hw.spi, &nop, &data[i], 1, HAL_MAX_DELAY) != HAL_OK)
        {
            return LR11XX_HAL_STATUS_ERROR;
        }
    }
    return LR11XX_HAL_STATUS_OK;
}

/**
 * @brief     LR11XX HAL data transfer - write
 * @param[in] *context radio implementation parameters
 * @param[in] *command pointer to the buffer to be transmitted
 * @param[in] command_length size of the buffer to be transmitted
 * @param[in] *data pointer to the buffer to be transmitted
 * @param[in] data_length size of the buffer to be transmitted
 * @return    status code
 *            - LR11XX_HAL_STATUS_OK success
 *            - LR11XX_HAL_STATUS_ERROR failed
 * @note      NSS 全程拉低,命令+数据一次发出,结束拉高
 */
lr11xx_hal_status_t lr11xx_hal_write(const void *context, const uint8_t *command,
                                     const uint16_t command_length,
                                     const uint8_t *data, const uint16_t data_length)
{
    lr11xx_hal_status_t st;
    (void)context;

    if (s_lr1121_inst == NULL || s_lr1121_spi_mutex == NULL ||
        osMutexAcquire(s_lr1121_spi_mutex, osWaitForever) != osOK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }

    lr_wait_busy();
    lr_nss_low();
    st = lr_spi_transmit(command, command_length);
    if ((st == LR11XX_HAL_STATUS_OK) && (data != NULL) && (data_length > 0))
    {
        st = lr_spi_transmit(data, data_length);
    }
    lr_nss_high();

    osMutexRelease(s_lr1121_spi_mutex);
    return st;
}

/**
 * @brief     LR11XX HAL data transfer - read (两段式)
 * @param[in] *context radio implementation parameters
 * @param[in] *command pointer to the buffer to be transmitted
 * @param[in] command_length size of the buffer to be transmitted
 * @param[out] *data pointer to the buffer to be received
 * @param[in] data_length size of the buffer to be received
 * @return    status code
 *            - LR11XX_HAL_STATUS_OK success
 *            - LR11XX_HAL_STATUS_ERROR failed
 * @note      写命令 → 释放 NSS → 重新拉低 → 读 1 字节 dummy → 读数据。
 *            与 SX1262 的单段式不同,这是 LR11XX 的固定应答时序。
 */
lr11xx_hal_status_t lr11xx_hal_read(const void *context, const uint8_t *command,
                                    const uint16_t command_length,
                                    uint8_t *data, const uint16_t data_length)
{
    uint8_t dummy;
    lr11xx_hal_status_t st;
    (void)context;

    if (s_lr1121_inst == NULL || s_lr1121_spi_mutex == NULL ||
        osMutexAcquire(s_lr1121_spi_mutex, osWaitForever) != osOK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }

    /* 第一段:发命令 */
    lr_wait_busy();
    lr_nss_low();
    st = lr_spi_transmit(command, command_length);
    lr_nss_high();
    if (st != LR11XX_HAL_STATUS_OK)
    {
        osMutexRelease(s_lr1121_spi_mutex);
        return st;
    }

    /* 等待芯片处理完命令(BUSY 拉低) */
    lr_wait_busy();

    /* 第二段:重新拉低 NSS,先读 1 字节 dummy,再读应答数据 */
    lr_nss_low();
    st = lr_spi_receive(&dummy, 1);
    if (st == LR11XX_HAL_STATUS_OK)
    {
        st = lr_spi_receive(data, data_length);
    }
    lr_nss_high();

    osMutexRelease(s_lr1121_spi_mutex);
    return st;
}

/**
 * @brief     LR11XX HAL direct read from SPI bus
 * @param[in] *context radio implementation parameters
 * @param[out] *data pointer to the buffer to be received
 * @param[in] data_length size of the buffer to be received
 * @return    status code
 *            - LR11XX_HAL_STATUS_OK success
 *            - LR11XX_HAL_STATUS_ERROR failed
 * @note      仅用于 system/bootloader get_status,无命令段,直接拉低 NSS 读。
 */
lr11xx_hal_status_t lr11xx_hal_direct_read(const void *context, uint8_t *data,
                                           const uint16_t data_length)
{
    lr11xx_hal_status_t st;
    (void)context;

    if (s_lr1121_inst == NULL || s_lr1121_spi_mutex == NULL ||
        osMutexAcquire(s_lr1121_spi_mutex, osWaitForever) != osOK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }

    lr_wait_busy();
    lr_nss_low();
    st = lr_spi_receive(data, data_length);
    lr_nss_high();

    osMutexRelease(s_lr1121_spi_mutex);
    return st;
}

/**
 * @brief     LR11XX HAL reset the radio
 * @param[in] *context radio implementation parameters
 * @return    status code
 *            - LR11XX_HAL_STATUS_OK success
 *            - LR11XX_HAL_STATUS_ERROR failed
 * @note      RESET 拉低 >= 3ms(官方建议),拉高后等 BUSY 拉低表示启动完成
 */
lr11xx_hal_status_t lr11xx_hal_reset(const void *context)
{
    (void)context;

    if (s_lr1121_inst == NULL)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }
    HAL_GPIO_WritePin(s_lr1121_inst->hw.reset.Gpio, s_lr1121_inst->hw.reset.pin, GPIO_PIN_RESET);
    lr1121_interface_delay_ms(10);
    HAL_GPIO_WritePin(s_lr1121_inst->hw.reset.Gpio, s_lr1121_inst->hw.reset.pin, GPIO_PIN_SET);
    HAL_Delay(5);
    lr_wait_busy();

    return LR11XX_HAL_STATUS_OK;
}

/**
 * @brief     LR11XX HAL wake the radio up
 * @param[in] *context radio implementation parameters
 * @return    status code
 *            - LR11XX_HAL_STATUS_OK success
 *            - LR11XX_HAL_STATUS_ERROR failed
 * @note      sleep 唤醒:NSS 拉低并保持 >= 100us(取 1ms),再拉高
 */
lr11xx_hal_status_t lr11xx_hal_wakeup(const void *context)
{
    (void)context;

    if (s_lr1121_inst == NULL || s_lr1121_spi_mutex == NULL ||
        osMutexAcquire(s_lr1121_spi_mutex, osWaitForever) != osOK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }
    lr_nss_low();
    lr1121_interface_delay_ms(1);
    lr_nss_high();
    lr_wait_busy();
    osMutexRelease(s_lr1121_spi_mutex);

    return LR11XX_HAL_STATUS_OK;
}

/**
 * @brief     LR11XX HAL abort a blocking command
 * @param[in] *context radio implementation parameters
 * @return    status code
 *            - LR11XX_HAL_STATUS_OK success
 *            - LR11XX_HAL_STATUS_ERROR failed
 * @note      中断阻塞命令:NSS 保持拉低 >= 3ms 再拉高
 */
lr11xx_hal_status_t lr11xx_hal_abort_blocking_cmd(const void *context)
{
    (void)context;

    if (s_lr1121_inst == NULL || s_lr1121_spi_mutex == NULL ||
        osMutexAcquire(s_lr1121_spi_mutex, osWaitForever) != osOK)
    {
        return LR11XX_HAL_STATUS_ERROR;
    }
    lr_nss_low();
    lr1121_interface_delay_ms(3);
    lr_nss_high();
    osMutexRelease(s_lr1121_spi_mutex);

    return LR11XX_HAL_STATUS_OK;
}