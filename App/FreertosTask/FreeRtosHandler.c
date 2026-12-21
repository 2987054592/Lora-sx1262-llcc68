//
// Created by 114514 on 2026/11/11.
//

#include "FreeRtosHandler.h"
#include "iwdg.h"
#include "stm32f4xx_hal.h"
#include "cmsis_os.h"
#include "../../common/LoraManager.h"
#include "FreeRTOS.h"
#include "lwip.h"
#include "sockets.h"
#include "task.h"
#include "../../App/UsartHandler/usartHandler.h"
#include "stream_buffer.h"
#include "../../App/Tcp/TcpDataProcess.h"
osThreadId_t WatchDogTaskHandle;
osThreadId_t InitLWIPTaskHandle;
osThreadId_t CreateIrqTaskHandle;
osThreadId_t UsartTaskHandle;
osThreadId_t TcpTaskHandle;
const osThreadAttr_t WatchDogTask_attributes = {
    .name = "WatchDogTask",
    .stack_size = 512 * 4,
    .priority = osPriorityRealtime,
};
const osThreadAttr_t InitLWIPTask_attributes = {
    .name = "InitLWIPTask",
    .stack_size = 1024 * 4,
    .priority = osPriorityAboveNormal,
};
const osThreadAttr_t CreateIrqTask_attributes = {
    .name = "CreateIrqTask",
    .stack_size = 1024 * 4,
    .priority = osPriorityAboveNormal,
};
const osThreadAttr_t UsartTask_attributes = {
    .name = "UsartTask",
    .stack_size = 512 * 4,
    .priority = osPriorityAboveNormal,
};
const osThreadAttr_t TcpTask_attributes = {
    .stack_size = 512 * 4,
    .priority = osPriorityNormal,
    .name = "TcpTask",
};

//ethTcp任务
osThreadId_t EthTcpConnectTaskHandle;
osThreadId_t EthTcpSendTaskHandle;
osThreadId_t EthTcpReceiveTaskHandle;
osThreadId_t EthTcpProcessTaskHandle;
const osThreadAttr_t EthTcpConnectTask_attributes = {
    .name = "EthTcpConnectTask",
    .stack_size = 512 * 4,
    .priority = osPriorityNormal3,
};
const osThreadAttr_t EthTcpSendTask_attributes = {
    .name = "EthTcpSendTask",
    .stack_size = 512 * 4,
    /* 发送任务必须高于芯片业务任务(Normal)：CAD 命中突发时业务任务持续抢 CPU，
     * 发送任务排不空队列会直接丢命中帧（现场 ETH TX DROP）。 */
    .priority = osPriorityAboveNormal,
};
const osThreadAttr_t EthTcpReceiveTask_attributes = {
    .name = "EthTcpReceiveTask",
    .stack_size = 512 * 4,
    .priority = osPriorityNormal,
};
const osThreadAttr_t EthTcpProcessTask_attributes = {
    .name = "EthTcpProcessTask",
    .stack_size = 1024 * 4,
    .priority = osPriorityAboveNormal,
};



//lora 任务:按「任务类型」划分 —— LoraRxTask(接收:取数据)与 LoraChipTask(业务:RX/扫描 + TX)
//都是类型模板,每颗芯片各实例化一次(入口函数由 argument 区分目标芯片实例)。
//没有独立的 TX 任务:TX 作为 phase 由 lora_chip_process -> lora_rt_step -> lora_tx_step 调度。
/* 属性按类型共用(同类型两实例同栈/同优先级);句柄按芯片实例区分,
 * 供 ISR 按 GPIO 分派通知 + LoraManager 的 inst->task 绑定使用。 */
osThreadId_t Llcc68RxTaskHandle;    /* LR1121 接收任务实例(取数据) */
osThreadId_t Sx1262RxTaskHandle;    /* SX1262_0 接收任务实例(取数据) */
osThreadId_t Sx1RxTaskHandle;       /* SX1262_1 接收任务实例(取数据) */
osThreadId_t Sx2RxTaskHandle;       /* SX1262_2 接收任务实例(取数据) */
osThreadId_t Llcc68ChipTaskHandle;  /* LR1121 芯片业务任务实例(RX/扫描 + TX 发送) */
osThreadId_t Sx1262ChipTaskHandle;  /* SX1262_0 芯片业务任务实例(RX/扫描 + TX 发送) */
osThreadId_t Sx1ChipTaskHandle;     /* SX1262_1 芯片业务任务实例 */
osThreadId_t Sx2ChipTaskHandle;     /* SX1262_2 芯片业务任务实例 */
const osThreadAttr_t LoraRxTask_attributes = {
    .name = "LoraRxTask",
    .stack_size = 1024 * 4,
    .priority = osPriorityAboveNormal
};
const osThreadAttr_t LoraChipTask_attributes = {
    .name = "LoraChipTask",
    .stack_size = 1024 * 4,
    .priority = osPriorityNormal
};


void TcpTask(void *argument);
void WatchDogTask(void *argument);
void InitLWIPTask(void *argument);
void UsartTask(void *argument);
void CreateIrqTask(void *argument);


//lora任务
osThreadId_t LoraInitTaskHandle;
void LoraInitTask(void *argument);
const osThreadAttr_t LoraInitTask_attributes = {
    .name = "LoraInitTask",
    .stack_size = 512 * 4,
    .priority = osPriorityNormal,
};



/**
 * irq中断任务（两个lora芯片的中断）
 * 看门狗任务
 * 初始化lora芯片的
 *
 */
void CreateWatchDogTask() {
    WatchDogTaskHandle = osThreadNew(WatchDogTask, NULL, &WatchDogTask_attributes);
    if (WatchDogTaskHandle == NULL) {
        printf("WATCHDOG CREATE FAILED   free=%d\r\n", (int)xPortGetFreeHeapSize());
    }
    const uint16_t ux_task_get_stack_high_water_mark2 = uxTaskGetStackHighWaterMark2(WatchDogTaskHandle);
    printf("WATCHDOG STACK HIGH WATER MARK: %d\r\n", ux_task_get_stack_high_water_mark2);
}

void CreateInitAllTask() {
    InitLWIPTaskHandle = osThreadNew(InitLWIPTask, NULL, &InitLWIPTask_attributes);
    if (InitLWIPTaskHandle == NULL) {
        printf("INIT LWIP CREATE FAILED   free=%d\r\n", (int)xPortGetFreeHeapSize());
    }
    uint16_t ux_task_get_stack_high_water_mark2 = uxTaskGetStackHighWaterMark2(InitLWIPTaskHandle);
    printf("INIT LWIP STACK HIGH WATER MARK: %d\r\n", ux_task_get_stack_high_water_mark2);

    CreateIrqTaskHandle = osThreadNew(CreateIrqTask, NULL, &CreateIrqTask_attributes);
    if (CreateIrqTaskHandle == NULL) {
        printf("IRQ WRAPPER CREATE FAILED   free=%d\r\n", (int)xPortGetFreeHeapSize());
    }
    ux_task_get_stack_high_water_mark2 = uxTaskGetStackHighWaterMark2(CreateIrqTaskHandle);
    printf("IRQQ STACK HIGH WATER MARK: %d\r\n", ux_task_get_stack_high_water_mark2);

    UsartTaskHandle = osThreadNew(UsartTask, NULL, &UsartTask_attributes);
    if (UsartTaskHandle == NULL) {
        printf("USART CREATE FAILED   free=%d\r\n", (int)xPortGetFreeHeapSize());
    }
    ux_task_get_stack_high_water_mark2 = uxTaskGetStackHighWaterMark2(UsartTaskHandle);
    printf("USART STACK HIGH WATER MARK: %d\r\n", ux_task_get_stack_high_water_mark2);

    TcpTaskHandle = osThreadNew(TcpTask, NULL, &TcpTask_attributes);
    if (TcpTaskHandle == NULL) {
        printf("TCP CREATE FAILED   free=%d\r\n", (int)xPortGetFreeHeapSize());
    }
    ux_task_get_stack_high_water_mark2 = uxTaskGetStackHighWaterMark2(TcpTaskHandle);
    printf("TCP STACK HIGH WATER MARK: %d\r\n", ux_task_get_stack_high_water_mark2);

    LoraInitTaskHandle = osThreadNew(LoraInitTask, NULL, &LoraInitTask_attributes);
    if (LoraInitTaskHandle == NULL) {
        printf("LORA INIT CREATE FAILED   free=%d\r\n", (int)xPortGetFreeHeapSize());
    }
    ux_task_get_stack_high_water_mark2 = uxTaskGetStackHighWaterMark2(LoraInitTaskHandle);
    printf("LORA INIT STACK HIGH WATER MARK: %d\r\n", ux_task_get_stack_high_water_mark2);


    vTaskDelete(NULL);


}

void WatchDogTask(void *argument) {
    for(;;) {
        HAL_IWDG_Refresh(&hiwdg);
        vTaskDelay(500);
    }
}

void InitLWIPTask(void *argument) {
    MX_LWIP_Init();
    vTaskDelete(NULL);
}

void UsartTask(void *argument) {
    InitUsart();
    UsartDataProcess();   /* 内部阻塞等信号量 + 非阻塞取数据 */
}
/* Lora 接收任务(每颗芯片一个):中断上下文只唤醒本任务;
 * 本任务做全部 SPI 读取(lora_rx_receive),读完后通知业务任务 LoraChipTask。
 * 即:ISR → LoraRxTask(取数据)→ LoraChipTask(只做业务)。 */
void LoraRxTask(void *argument) {
    LoraInstance *inst = (LoraInstance *)argument;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   /* 等 DIO1 中断 */
        /* 芯片复位/上电毛刺会在初始化完成前唤醒本任务;
         * ready 未置位时丢弃,跳过向未初始化句柄写参数的路径,
         * 避免把复位毛刺当成真实中断(旧时是刷一堆 APPLY FAIL) */
        if (!inst->ready) {
            continue;
        }
        lora_rx_receive(inst);                     /* 只读数据(SPI 只在这里做) */
    }
}

/* 芯片专属业务任务:类型模板,每颗芯片各实例化一次。
 * RX/SCAN/MONITOR/GUARD 由 DIO1 中断经接收任务(LoraRxTask)驱动;
 * TX 模式同样走 lora_chip_process -> lora_rt_step -> lora_tx_step(一次唤醒一步)。
 * argument = 各芯片 LoraInstance*。
 * 只做业务,不读 SPI。数据由 IRQ 任务读好放在 runtime 的 rx_active_buf/rx_len/rx_valid 里。
 * 运行阶段(SCAN/MONITOR/GUARD)按 rx_timeout_ms 软超时等通知:即使 DIO1 事件
 * 丢失(如 CAD 假阳性后 RX 一直无包),超时也会空转一次推进状态机,不挂死;
 * 非运行阶段(IDLE 长听)则永久等待收包通知。 */
void LoraChipTask(void *argument) {
    LoraInstance *inst = (LoraInstance *)argument;
    inst->task = xTaskGetCurrentTaskHandle();   /* 登记自己为业务任务 */
    for (;;) {
        /* TX/SCAN/MONITOR/GUARD 统一由 lora_chip_process -> lora_rt_step 调度,
         * 本任务只负责"等事件/超时",不直接跑任何模式的循环。 */
        uint32_t timeout = portMAX_DELAY;
        if (inst->rt != NULL && inst->rt->running) {
            if (inst->rt->phase == LORA_PHASE_TX) {
                if (inst->rt->radio == LORA_RADIO_TX) {
                    /* 发完等 TX_DONE:给 interval+500 的容忍窗 */
                    timeout = (uint32_t)inst->rt->tx_interval_ms + 500;
                } else {
                    /* 包间等待:只等"距离上一包还差多少",保证严格按 interval 发,
                     * 又不会因为固定睡满一个 interval 把周期拉长 */
                    uint32_t elapsed = HAL_GetTick() - inst->rt->tx_sent_ms;
                    timeout = (elapsed >= inst->rt->tx_interval_ms)
                              ? 1                                        /* 已到点,立即发 */
                              : (uint32_t)(inst->rt->tx_interval_ms - elapsed);
                }
            } else {
                timeout = inst->rt->rx_timeout_ms;
            }
            if (timeout == 0) {
                timeout = portMAX_DELAY;        /* 未配置超时则永久等 */
            }
        }
        BaseType_t notified = ulTaskNotifyTake(pdTRUE, timeout);  /* 等 IRQ 任务的通知;超时返回 pdFALSE,同样空转 */
        (void)notified;                         /* 保留返回值便于调试打断点 */
        lora_chip_process(inst);                /* 业务处理;超时空转时 irq_status 为 0 走兜底 */
    }
}

/* 任务创建通用样板:osThreadNew + 失败检查 + 栈水位打印。
 * 四个 Lora 任务只是句柄/入口/参数/属性/名字不同,抽成一个辅助函数避免重复代码。
 * 注意:任务仍是三个独立实体(各持有自己的 TCB/栈),此处只是共用"创建+诊断"这段样板。 */
static void LoraCreateTask(osThreadId_t *handle, void (*entry)(void *), void *arg,
                           const osThreadAttr_t *attr, const char *name) {
    *handle = osThreadNew(entry, arg, attr);
    if (*handle == NULL) {
        printf("%s CREATE FAILED  free=%d\r\n", name, (int)xPortGetFreeHeapSize());
        return;
    }
    uint16_t high_water_mark = uxTaskGetStackHighWaterMark2(*handle);
    printf("%s STACK HIGH WATER MARK: %d\r\n", name, (int)high_water_mark);
}

void CreateIrqTask(void *argument) {
    /* 芯片业务任务先创建:LoraInit 会把它写进各芯片 inst->task,接收任务据此转发通知。
     * 类型模板 LoraChipTask/LoraRxTask 各实例化 4 次(3×SX1262 + 1×LR1121)。 */
    LoraCreateTask(&Llcc68ChipTaskHandle, LoraChipTask, (void *)lora_get_llcc68(),
                   &LoraChipTask_attributes, "LR1121 CHIP");
    LoraCreateTask(&Sx1262ChipTaskHandle, LoraChipTask, (void *)lora_get_sx1262(),
                   &LoraChipTask_attributes, "SX1262_0 CHIP");
    LoraCreateTask(&Sx1ChipTaskHandle, LoraChipTask, (void *)lora_get_sx1262_1(),
                   &LoraChipTask_attributes, "SX1262_1 CHIP");
    LoraCreateTask(&Sx2ChipTaskHandle, LoraChipTask, (void *)lora_get_sx1262_2(),
                   &LoraChipTask_attributes, "SX1262_2 CHIP");
    LoraCreateTask(&Llcc68RxTaskHandle, LoraRxTask, (void *)lora_get_llcc68(),
                   &LoraRxTask_attributes, "LR1121 RX");
    LoraCreateTask(&Sx1262RxTaskHandle, LoraRxTask, (void *)lora_get_sx1262(),
                   &LoraRxTask_attributes, "SX1262_0 RX");
    LoraCreateTask(&Sx1RxTaskHandle, LoraRxTask, (void *)lora_get_sx1262_1(),
                   &LoraRxTask_attributes, "SX1262_1 RX");
    LoraCreateTask(&Sx2RxTaskHandle, LoraRxTask, (void *)lora_get_sx1262_2(),
                   &LoraRxTask_attributes, "SX1262_2 RX");

    vTaskDelete(NULL);
}

/**
 * 发送任务
 * 接收任务
 * 建立连接任务
 */
void EthTcpReceiveTask(void *argument);
void EthTcpConnectTask(void *argument);
void EthTcpSendTask(void *argument);
void EthTcpProcessTask(void *argument);
void TcpTask(void *argument) {
    /* 先初始化任务间通信组件 (stream/queue) */
    EthTcpComInit();

    EthTcpConnectTaskHandle = osThreadNew(EthTcpConnectTask, NULL, &EthTcpConnectTask_attributes);
    if (EthTcpConnectTaskHandle==NULL) {
        printf("ETH TCP CONNECT TASK CREATE FAILED   free=%d\r\n", (int)xPortGetFreeHeapSize());
    }
    EthTcpReceiveTaskHandle = osThreadNew(EthTcpReceiveTask, NULL, &EthTcpReceiveTask_attributes);
    if (EthTcpReceiveTaskHandle==NULL) {
        printf("ETH TCP RECEIVE TASK CREATE FAILED   free=%d\r\n", (int)xPortGetFreeHeapSize());
    }
    EthTcpProcessTaskHandle = osThreadNew(EthTcpProcessTask, NULL, &EthTcpProcessTask_attributes);
    if (EthTcpProcessTaskHandle==NULL) {
        printf("ETH TCP PROCESS TASK CREATE FAILED   free=%d\r\n", (int)xPortGetFreeHeapSize());
    }
    EthTcpSendTaskHandle = osThreadNew(EthTcpSendTask, NULL, &EthTcpSendTask_attributes);
    if (EthTcpSendTaskHandle==NULL) {
        printf("ETH TCP SEND TASK CREATE FAILED   free=%d\r\n", (int)xPortGetFreeHeapSize());
    }
    vTaskDelete(NULL);
}
void EthTcpReceiveTask(void *argument) {
    EthTcpReceiveTaskLoop();
}
void EthTcpProcessTask(void *argument) {
    EthTcpProcessTaskLoop();
}
void EthTcpConnectTask(void *argument) {
    for (;;) {
        while (!netif_is_link_up(&gnetif)) {
            vTaskDelay(pdMS_TO_TICKS(500));
        }

        if (EthTcpGetSock() < 0) {
            if (EthTcpConnect() == 0) {
                printf("ETH TCP CONNECT SUCCESS\r\n");
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(500));
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
void EthTcpSendTask(void *argument) {
    EthTcpSendTaskLoop();
}

void LoraInitTask(void *argument) {
    //初始化芯片
    uint8_t lora_init = LoraInit();
    if (lora_init == 0) {
        printf("LORA INIT SUCCESS\r\n");
    } else {
        printf("LORA INIT FAILED code=%u\r\n", (unsigned)lora_init);
    }
    /* TX 已并进 lora_rt_step(phase==TX -> lora_tx_step),
     * 不再需要独立的 TX 信源任务 LoraTestTask。 */
    vTaskDelete(NULL);

}

/* ================= 故障取证钩子 =================
 * 现场已无法可靠打印(HardFault/断言时串口可能已废),先把原因写进 RTC 备份寄存器,
 * 该域跨 IWDG/软复位保留,下次开机由 main 的 [FAULT] 打印出来。 */
void vAssertFailed(unsigned long line, const char *file) {
    const char *p = file;
    const char *base = file;
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_RTC_ENABLE();
    for (; *p != '\0'; p++) {                      /* 取文件名(去掉目录) */
        if (*p == '/' || *p == '\\') {
            base = p + 1;
        }
    }
    RTC->BKP6R = (line != 0UL) ? (uint32_t)line : 1UL;   /* 失败源码行号 */
    RTC->BKP7R = ((uint32_t)(uint8_t)base[0] << 24) |    /* 文件名前 4 字节 */
                 ((uint32_t)(uint8_t)base[1] << 16) |
                 ((uint32_t)(uint8_t)base[2] << 8)  |
                  (uint32_t)(uint8_t)base[3];
    taskDISABLE_INTERRUPTS();
    for (;;) { }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, signed char *pcTaskName) {
    (void)xTask;
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_RTC_ENABLE();
    RTC->BKP4R = ((uint32_t)(uint8_t)pcTaskName[0] << 24) |   /* 任务名前 4 字节 */
                 ((uint32_t)(uint8_t)pcTaskName[1] << 16) |
                 ((uint32_t)(uint8_t)pcTaskName[2] << 8)  |
                  (uint32_t)(uint8_t)pcTaskName[3];
    RTC->BKP5R = 0x5A17UL;
    taskDISABLE_INTERRUPTS();
    for (;;) { }
}