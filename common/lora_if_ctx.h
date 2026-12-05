#ifndef LORA_IF_CTX_H
#define LORA_IF_CTX_H

/* =====================================================================
 * 中立驱动上下文槽位 —— 第三方驱动库唯一允许认识的项目类型。
 *
 * 设计约定(生命线,不得破坏):
 *   1. LoraInstance 必须把本类型作为第一个成员,因此 &inst->ctx == inst,
 *      指针可双向强转(C 标准保证首成员前无 padding)。
 *   2. 库侧只允许从 ctx->drv 取自己的 handle,严禁解引用 ctx 的其他内容
 *      (它也没有其他内容可解);拿到 inst 全貌的只有 interface 层。
 *   3. drv 由 bind 时写入(inst->ctx.drv = handle),库不感知谁填的。
 * ===================================================================== */
typedef struct lora_if_ctx {
    void *drv;   /* 驱动私有状态,由各库自行解释:
                  *   SX1262/LLCC68(LibDriver)  -> bind 时填 xxx_handle_t*,库经 ctx->drv 取自己的
                  *                                每设备状态(buf/标志位),回调透传 ctx 供 interface 回溯;
                  *   LR1121(Semtech)           -> 恒为 NULL。该库零内存状态(组包用栈上缓冲,状态在
                  *                                芯片寄存器里),ctx 本身就是它要的全部东西,
                  *                                HAL 原样透传给 interface 回溯 inst。 */

} lora_if_ctx_t;

#endif /* LORA_IF_CTX_H */
