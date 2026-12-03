//
// SX1262 interface(单文件多实例)
//
// LibDriver 的 interface 回调不带 handle,无法在调用时传实例参数,
// 所以这里用"实例槽位 + 每槽位一组薄包装函数"的方式支持多颗 SX1262:
//   slot 0 -> sx1262_interface_*     (逻辑芯片号 1,SX1262_0)
//   slot 1 -> sx1262_1_interface_*   (逻辑芯片号 2,SX1262_1)
//   slot 2 -> sx1262_2_interface_*   (逻辑芯片号 3,SX1262_2)
// 每个槽位有独立的 LoraInstance 指针和独立的 SPI 互斥锁,互不干扰。
//

#include "driver_sx1262_interface.h"
#include "spi.h"
#include "main.h"
#include "cmsis_os.h"

#include <stdarg.h>
#include <stdio.h>

#define SX1262_IF_SLOTS 3

/* 每个槽位的实例与 SPI 事务锁 */
static LoraInstance *s_sx1262_inst[SX1262_IF_SLOTS];
static osMutexId_t   s_sx1262_mutex[SX1262_IF_SLOTS];

/* 逻辑芯片号 -> 槽位:1=SX0, 2=SX1, 3=SX2(0 是 LR1121,不会走到这里) */
static int sx_if_index(const LoraInstance *inst)
{
    if (inst == NULL)
    {
        return 0;
    }
    switch (inst->id)
    {
        case 2:  return 1;
        case 3:  return 2;
        default: return 0;
    }
}

void sx1262_interface_set_instance(LoraInstance *inst)
{
    if (inst == NULL)
    {
        return;
    }
    s_sx1262_inst[sx_if_index(inst)] = inst;
}

/* 等待 BUSY 拉低(有界超时,芯片异常时不会永久卡死调用者) */
static void sx_if_wait_busy(int idx)
{
    uint32_t t0 = HAL_GetTick();

    if (s_sx1262_inst[idx] == NULL)
    {
        return;
    }
    while (HAL_GPIO_ReadPin(s_sx1262_inst[idx]->hw.busy.Gpio,
                            s_sx1262_inst[idx]->hw.busy.pin) == GPIO_PIN_SET)
    {
        if (HAL_GetTick() - t0 > 200)
        {
            break;
        }
    }
}

static uint8_t sx_if_spi_init(int idx)
{
    if (s_sx1262_mutex[idx] == NULL)
    {
        s_sx1262_mutex[idx] = osMutexNew(NULL);
        if (s_sx1262_mutex[idx] == NULL)
        {
            return 1;
        }
    }
    return 0;
}

static uint8_t sx_if_spi_deinit(int idx)
{
    (void)idx;
    return 0;
}

static uint8_t sx_if_write_read(int idx, uint8_t *in_buf, uint32_t in_len,
                                uint8_t *out_buf, uint32_t out_len)
{
    HAL_StatusTypeDef st = HAL_OK;
    LoraInstance *inst = s_sx1262_inst[idx];

    if (inst == NULL)
    {
        return 1;
    }
    /* 全程持锁:CS/BUSY/SPI 三段是原子事务,任何交错都会破坏芯片命令帧 */
    if (s_sx1262_mutex[idx] == NULL ||
        osMutexAcquire(s_sx1262_mutex[idx], osWaitForever) != osOK)
    {
        return 1;
    }
    sx_if_wait_busy(idx);
    HAL_GPIO_WritePin(inst->hw.cs.Gpio, inst->hw.cs.pin, GPIO_PIN_RESET);

    if (out_buf == NULL || out_len == 0)
    {
        /* 纯写:整条命令一次发完,等芯片处理完(BUSY 拉低)再抬高 CS */
        st = HAL_SPI_Transmit(inst->hw.spi, in_buf, in_len, HAL_MAX_DELAY);
        sx_if_wait_busy(idx);
    }
    else
    {
        /* 读:命令一次发完,等 BUSY 拉低后同一 CS 周期读数据。
         * 芯片在数据阶段先输出 1 字节状态,正好是驱动约定的 out_buf[0]。 */
        st = HAL_SPI_Transmit(inst->hw.spi, in_buf, in_len, HAL_MAX_DELAY);
        if (st == HAL_OK)
        {
            sx_if_wait_busy(idx);
            st = HAL_SPI_Receive(inst->hw.spi, out_buf, out_len, HAL_MAX_DELAY);
        }
    }
    HAL_GPIO_WritePin(inst->hw.cs.Gpio, inst->hw.cs.pin, GPIO_PIN_SET);
    osMutexRelease(s_sx1262_mutex[idx]);

    return (st == HAL_OK) ? 0 : 1;
}

static uint8_t sx_if_reset_write(int idx, uint8_t data)
{
    LoraInstance *inst = s_sx1262_inst[idx];

    if (inst == NULL)
    {
        return 1;
    }
    HAL_GPIO_WritePin(inst->hw.reset.Gpio, inst->hw.reset.pin,
                      data ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return 0;
}

static uint8_t sx_if_busy_read(int idx, uint8_t *value)
{
    LoraInstance *inst = s_sx1262_inst[idx];

    if (inst == NULL || value == NULL)
    {
        return 1;
    }
    *value = (HAL_GPIO_ReadPin(inst->hw.busy.Gpio,
                               inst->hw.busy.pin) == GPIO_PIN_SET) ? 1 : 0;
    return 0;
}

/* 每个槽位一组薄包装:LibDriver 的 LINK 宏直接绑这些符号 */
#define SX1262_IF_WRAPPERS(SFX, IDX)                                                  \
    uint8_t SFX##_interface_spi_init(void)                                            \
    {                                                                                 \
        return sx_if_spi_init(IDX);                                                   \
    }                                                                                 \
    uint8_t SFX##_interface_spi_deinit(void)                                          \
    {                                                                                 \
        return sx_if_spi_deinit(IDX);                                                 \
    }                                                                                 \
    uint8_t SFX##_interface_spi_write_read(uint8_t *in_buf, uint32_t in_len,          \
                                           uint8_t *out_buf, uint32_t out_len)        \
    {                                                                                 \
        return sx_if_write_read(IDX, in_buf, in_len, out_buf, out_len);               \
    }                                                                                 \
    uint8_t SFX##_interface_reset_gpio_init(void)                                     \
    {                                                                                 \
        return 0;                                                                     \
    }                                                                                 \
    uint8_t SFX##_interface_reset_gpio_deinit(void)                                   \
    {                                                                                 \
        return 0;                                                                     \
    }                                                                                 \
    uint8_t SFX##_interface_reset_gpio_write(uint8_t data)                            \
    {                                                                                 \
        return sx_if_reset_write(IDX, data);                                          \
    }                                                                                 \
    uint8_t SFX##_interface_busy_gpio_init(void)                                      \
    {                                                                                 \
        return 0;                                                                     \
    }                                                                                 \
    uint8_t SFX##_interface_busy_gpio_deinit(void)                                    \
    {                                                                                 \
        return 0;                                                                     \
    }                                                                                 \
    uint8_t SFX##_interface_busy_gpio_read(uint8_t *value)                            \
    {                                                                                 \
        return sx_if_busy_read(IDX, value);                                           \
    }                                                                                 \
    void SFX##_interface_delay_ms(uint32_t ms)                                        \
    {                                                                                 \
        HAL_Delay(ms);                                                                \
    }                                                                                 \
    void SFX##_interface_debug_print(const char *const fmt, ...)                      \
    {                                                                                 \
        va_list args;                                                                 \
        va_start(args, fmt);                                                          \
        vprintf(fmt, args);                                                           \
        va_end(args);                                                                 \
    }                                                                                 \
    void SFX##_interface_receive_callback(uint16_t type, uint8_t *buf, uint16_t len)  \
    {                                                                                 \
        (void)type;                                                                   \
        (void)buf;                                                                    \
        (void)len;                                                                    \
    }

SX1262_IF_WRAPPERS(sx1262, 0)
SX1262_IF_WRAPPERS(sx1262_1, 1)
SX1262_IF_WRAPPERS(sx1262_2, 2)
