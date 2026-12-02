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
 * @file      driver_llcc68_interface_template.c
 * @brief     driver llcc68 interface source file (STM32 HAL)
 * @version   1.0.0
 * @author    Shifeng Li
 * @date      2024-10-30
 *
 * <h3>history</h3>
 * <table>
 * <tr><th>Date        <th>Version  <th>Author      <th>Description
 * <tr><td>2024/10/30  <td>1.0      <td>Shifeng Li  <td>first upload
 * </table>
 */

#include "driver_llcc68_interface.h"
#include "spi.h"
#include "main.h"
#include "cmsis_os.h"
#include <stdarg.h>

/* 当前绑定的 LoRa 实例:引脚/SPI 全部从 inst->hw 读取(由 LoraDevice 在
 * bind 时注入),不再使用模板里的硬编码宏。 */
static LoraInstance *s_llcc68_inst = NULL;

/**
 * @brief  interface set instance
 * @param[in] *inst pointer to a LoraInstance
 * @note   none
 */
void llcc68_interface_set_instance(LoraInstance *inst)
{
    s_llcc68_inst = inst;
}

/* SPI 总线互斥锁:LLCC68(hspi3) 的 SPI 会被多个任务并发调用
 * (IRQ 读任务 / 芯片业务任务 / TCP 命令上下文),不互斥时
 * HAL 状态被交错破坏,配合 HAL_MAX_DELAY 会把任务冻死在 SPI 等待里
 * (实测表现为 IRQ 读链计数永久冻结,任务再不被 DIO1 唤醒)。 */
static osMutexId_t s_lc68_spi_mutex = NULL;

/**
 * @brief  interface spi bus init
 * @return status code
 *         - 0 success
 *         - 1 spi init failed
 * @note   none
 */
uint8_t llcc68_interface_spi_init(void)
{
    if (s_lc68_spi_mutex == NULL)
    {
        s_lc68_spi_mutex = osMutexNew(NULL);
        if (s_lc68_spi_mutex == NULL)
        {
            return 1;
        }
    }
    return 0;
}

/**
 * @brief  interface spi bus deinit
 * @return status code
 *         - 0 success
 *         - 1 spi deinit failed
 * @note   none
 */
uint8_t llcc68_interface_spi_deinit(void)
{
    return 0;
}

/**
 * @brief      interface spi bus write read
 * @param[in]  *in_buf pointer to a input buffer
 * @param[in]  in_len input length
 * @param[out] *out_buf pointer to a output buffer
 * @param[in]  out_len output length
 * @return     status code
 *             - 0 success
 *             - 1 write read failed
 * @note       none
 */
/* 等待 BUSY 拉低(与厂商参考实现一致);芯片忙时不接受时钟 */
static void lc68_wait_busy(void)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GPIO_ReadPin(s_llcc68_inst->hw.busy.Gpio, s_llcc68_inst->hw.busy.pin) == GPIO_PIN_SET)
    {
        if (HAL_GetTick() - t0 > 200)
        {
            break;
        }
    }
}

uint8_t llcc68_interface_spi_write_read(uint8_t *in_buf, uint32_t in_len,
                                        uint8_t *out_buf, uint32_t out_len)
{
    HAL_StatusTypeDef st = HAL_OK;

    /* 全程持锁:CS/BUSY/SPI 三段是原子事务,任何交错都会破坏芯片命令帧 */
    if (s_lc68_spi_mutex == NULL ||
        osMutexAcquire(s_lc68_spi_mutex, osWaitForever) != osOK)
    {
        return 1;
    }
    lc68_wait_busy();
    HAL_GPIO_WritePin(s_llcc68_inst->hw.cs.Gpio, s_llcc68_inst->hw.cs.pin, GPIO_PIN_RESET);

    if (out_buf == NULL || out_len == 0)
    {
        /* 纯写:整条命令一次发完,必须等芯片处理完(BUSY 拉低)再抬高 CS。
         * 忙时抬高 CS 会让芯片把命令当成被中止,SetRx 等命令会进入异常态。 */
        st = HAL_SPI_Transmit(s_llcc68_inst->hw.spi, in_buf, in_len, HAL_MAX_DELAY);
        lc68_wait_busy();
    }
    else
    {
        /* 读:命令(opcode+地址)一次发完,等 BUSY 拉低后同一 CS 周期读数据。
         * 芯片在数据阶段先输出 1 字节状态,正好是驱动约定的 out_buf[0],
         * 因此这里必须原样读满 out_len,不要再额外抢一字节。 */
        st = HAL_SPI_Transmit(s_llcc68_inst->hw.spi, in_buf, in_len, HAL_MAX_DELAY);
        if (st == HAL_OK)
        {
            lc68_wait_busy();
            st = HAL_SPI_Receive(s_llcc68_inst->hw.spi, out_buf, out_len, HAL_MAX_DELAY);
        }
    }
    HAL_GPIO_WritePin(s_llcc68_inst->hw.cs.Gpio, s_llcc68_inst->hw.cs.pin, GPIO_PIN_SET);
    osMutexRelease(s_lc68_spi_mutex);

    return (st == HAL_OK) ? 0 : 1;
}

/**
 * @brief  interface reset gpio init
 * @return status code
 *         - 0 success
 *         - 1 init failed
 * @note   none
 */
uint8_t llcc68_interface_reset_gpio_init(void)
{
    return 0;
}

/**
 * @brief  interface reset gpio deinit
 * @return status code
 *         - 0 success
 *         - 1 deinit failed
 * @note   none
 */
uint8_t llcc68_interface_reset_gpio_deinit(void)
{
    return 0;
}

/**
 * @brief     interface reset gpio write
 * @param[in] data written data
 * @return    status code
 *            - 0 success
 *            - 1 write failed
 * @note      none
 */
uint8_t llcc68_interface_reset_gpio_write(uint8_t data)
{
    HAL_GPIO_WritePin(s_llcc68_inst->hw.reset.Gpio, s_llcc68_inst->hw.reset.pin,
                      data ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return 0;
}

/**
 * @brief  interface busy gpio init
 * @return status code
 *         - 0 success
 *         - 1 init failed
 * @note   none
 */
uint8_t llcc68_interface_busy_gpio_init(void)
{
    return 0;
}

/**
 * @brief  interface busy gpio deinit
 * @return status code
 *         - 0 success
 *         - 1 deinit failed
 * @note   none
 */
uint8_t llcc68_interface_busy_gpio_deinit(void)
{
    return 0;
}

/**
 * @brief      interface busy gpio read
 * @param[out] *value pointer to a value buffer
 * @return     status code
 *             - 0 success
 *             - 1 read failed
 * @note       none
 */
uint8_t llcc68_interface_busy_gpio_read(uint8_t *value)
{
    if (value == NULL)
    {
        return 1;
    }
    *value = (HAL_GPIO_ReadPin(s_llcc68_inst->hw.busy.Gpio, s_llcc68_inst->hw.busy.pin) == GPIO_PIN_SET) ? 1 : 0;
    return 0;
}

/**
 * @brief     interface delay ms
 * @param[in] ms time
 * @note      none
 */
void llcc68_interface_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

/**
 * @brief     interface print format data
 * @param[in] fmt format data
 * @note      none
 */
void llcc68_interface_debug_print(const char *const fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);
}

/**
 * @brief     interface receive callback
 * @param[in] type receive callback type
 * @param[in] *buf pointer to a buffer address
 * @param[in] len buffer length
 * @note      none
 */
void llcc68_interface_receive_callback(uint16_t type, uint8_t *buf, uint16_t len)
{
    (void)type;
    (void)buf;
    (void)len;
}