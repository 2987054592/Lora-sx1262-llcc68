//
// SX1262 interface(context 透传版,单文件单套符号;dev 单颗 SX,锁表仍按 id 1/2/3 映射,与 huang 保持同一份文件)
//
// 驱动回调签名带 lora_if_ctx_t *ctx(见 driver_sx1262.h),ctx 即 LoraInstance
// 的第一个成员(见 LoraStruct.h),强转回 inst 即可拿到本实例的全部硬件:
//   inst->hw.spi / cs / busy / reset
// 因此不再需要"槽位 + 每槽位一套包装符号"——三颗 SX1262 共用同一套
// sx1262_interface_* 函数,互斥锁按 inst->id 索引,实例之间天然隔离。
//
// 红线:本文件是 interface 层,允许认识 LoraInstance;但驱动库
// (driver_sx1262.c)只许透传 ctx,严禁解引用。
//

#include "driver_sx1262_interface.h"
#include "spi.h"
#include "main.h"
#include "cmsis_os.h"

#include <stdarg.h>
#include <stdio.h>

/* 互斥锁表:inst->id 1/2/3 -> slot 0/1/2(与逻辑芯片号一致) */
#define SX1262_IF_SLOTS 3
static osMutexId_t s_sx1262_mutex[SX1262_IF_SLOTS];

/* 逻辑芯片号 -> 锁槽位:1=SX0, 2=SX1, 3=SX2(0 是 LR1121,不会走到这里) */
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

/* ctx -> inst:ctx 是 LoraInstance 首成员,指针值相等,强转即可。
 * 统一在此做硬件完整性检查 + 懒建锁。 */
static LoraInstance *sx_if_inst(lora_if_ctx_t *ctx)
{
    LoraInstance *inst = (LoraInstance *)ctx;
    int i;

    if (inst == NULL || inst->hw.spi == NULL || inst->hw.cs.Gpio == NULL ||
        inst->hw.busy.Gpio == NULL || inst->hw.reset.Gpio == NULL)
    {
        return NULL;
    }
    for (i = 0; i < SX1262_IF_SLOTS; i++)
    {
        if (s_sx1262_mutex[i] == NULL)
        {
            s_sx1262_mutex[i] = osMutexNew(NULL);
        }
    }
    return inst;
}

/* 等待 BUSY 拉低(有界超时,芯片异常时不会永久卡死调用者) */
static void sx_if_wait_busy(LoraInstance *inst)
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

/* ==================== 12 个 interface 回调(签名与 driver_sx1262.h 一致) ==================== */

uint8_t sx1262_interface_spi_init(lora_if_ctx_t *ctx)
{
    LoraInstance *inst = sx_if_inst(ctx);
    int idx;

    if (inst == NULL)
    {
        return 1;
    }
    idx = sx_if_index(inst);
    if (s_sx1262_mutex[idx] == NULL)
    {
        return 1;
    }
    return 0;
}

uint8_t sx1262_interface_spi_deinit(lora_if_ctx_t *ctx)
{
    (void)ctx;
    return 0;
}

uint8_t sx1262_interface_spi_write_read(lora_if_ctx_t *ctx, uint8_t *in_buf,
                                        uint32_t in_len, uint8_t *out_buf,
                                        uint32_t out_len)
{
    HAL_StatusTypeDef st = HAL_OK;
    LoraInstance *inst = sx_if_inst(ctx);
    int idx;

    if (inst == NULL)
    {
        return 1;
    }
    idx = sx_if_index(inst);
    /* 全程持锁:CS/BUSY/SPI 三段是原子事务,任何交错都会破坏芯片命令帧 */
    if (osMutexAcquire(s_sx1262_mutex[idx], osWaitForever) != osOK)
    {
        return 1;
    }
    sx_if_wait_busy(inst);
    HAL_GPIO_WritePin(inst->hw.cs.Gpio, inst->hw.cs.pin, GPIO_PIN_RESET);

    if (out_buf == NULL || out_len == 0)
    {
        /* 纯写:整条命令一次发完,等芯片处理完(BUSY 拉低)再抬高 CS */
        st = HAL_SPI_Transmit(inst->hw.spi, in_buf, in_len, HAL_MAX_DELAY);
        sx_if_wait_busy(inst);
    }
    else
    {
        /* 读:命令一次发完,等 BUSY 拉低后同一 CS 周期读数据。
         * 芯片在数据阶段先输出 1 字节状态,正好是驱动约定的 out_buf[0]。 */
        st = HAL_SPI_Transmit(inst->hw.spi, in_buf, in_len, HAL_MAX_DELAY);
        if (st == HAL_OK)
        {
            sx_if_wait_busy(inst);
            st = HAL_SPI_Receive(inst->hw.spi, out_buf, out_len, HAL_MAX_DELAY);
        }
    }
    HAL_GPIO_WritePin(inst->hw.cs.Gpio, inst->hw.cs.pin, GPIO_PIN_SET);
    osMutexRelease(s_sx1262_mutex[idx]);

    return (st == HAL_OK) ? 0 : 1;
}

uint8_t sx1262_interface_reset_gpio_init(lora_if_ctx_t *ctx)
{
    (void)ctx;
    return 0;
}

uint8_t sx1262_interface_reset_gpio_deinit(lora_if_ctx_t *ctx)
{
    (void)ctx;
    return 0;
}

uint8_t sx1262_interface_reset_gpio_write(lora_if_ctx_t *ctx, uint8_t data)
{
    LoraInstance *inst = sx_if_inst(ctx);

    if (inst == NULL)
    {
        return 1;
    }
    HAL_GPIO_WritePin(inst->hw.reset.Gpio, inst->hw.reset.pin,
                      data ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return 0;
}

uint8_t sx1262_interface_busy_gpio_init(lora_if_ctx_t *ctx)
{
    (void)ctx;
    return 0;
}

uint8_t sx1262_interface_busy_gpio_deinit(lora_if_ctx_t *ctx)
{
    (void)ctx;
    return 0;
}

uint8_t sx1262_interface_busy_gpio_read(lora_if_ctx_t *ctx, uint8_t *value)
{
    LoraInstance *inst = sx_if_inst(ctx);

    if (inst == NULL || value == NULL)
    {
        return 1;
    }
    *value = (HAL_GPIO_ReadPin(inst->hw.busy.Gpio,
                               inst->hw.busy.pin) == GPIO_PIN_SET) ? 1 : 0;
    return 0;
}

void sx1262_interface_delay_ms(lora_if_ctx_t *ctx, uint32_t ms)
{
    (void)ctx;
    HAL_Delay(ms);
}

void sx1262_interface_debug_print(lora_if_ctx_t *ctx, const char *const fmt, ...)
{
    va_list args;

    (void)ctx;
    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);
}

void sx1262_interface_receive_callback(lora_if_ctx_t *ctx, uint16_t type,
                                       uint8_t *buf, uint16_t len)
{
    LoraInstance *inst = (LoraInstance *)ctx;

    if (inst != NULL && inst->callBack != NULL)
    {
        inst->callBack(type, buf, len);
    }
}
