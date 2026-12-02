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
 * @file      driver_lr1121_interface.h
 * @brief     driver lr1121 interface header file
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

#ifndef DRIVER_LR1121_INTERFACE_H
#define DRIVER_LR1121_INTERFACE_H

#include "lr11xx_hal.h"
#include "../../common/LoraStruct.h"

#ifdef __cplusplus
extern "C"{
#endif

/**
 * @defgroup lr1121_interface_driver lr1121 interface driver function
 * @brief    lr1121 interface driver modules
 * @ingroup  lr1121_driver
 * @{
 */

/**
 * @brief     interface set instance
 * @param[in] *inst pointer to a LoraInstance
 * @note      none
 */
void lr1121_interface_set_instance(LoraInstance *inst);

/**
 * @brief     interface delay ms
 * @param[in] ms time
 * @note      none
 */
void lr1121_interface_delay_ms(uint32_t ms);

/* lr11xx_hal_write / lr11xx_hal_read / lr11xx_hal_direct_read /
 * lr11xx_hal_reset / lr11xx_hal_wakeup / lr11xx_hal_abort_blocking_cmd
 * 的声明在 lr11xx_hal.h,实现在 driver_lr1121_interface_template.c。 */

/**
 * @}
 */

#ifdef __cplusplus
}
#endif

#endif