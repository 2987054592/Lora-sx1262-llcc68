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
    .priority = osPriorityNormal,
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
osThreadId_t Llcc68RxTaskHandle;    /* LLCC68 接收任务实例(取数据) */
osThreadId_t Sx1262RxTaskHandle;    /* SX1262 接收任务实例(取数据) */
osThreadId_t Llcc68ChipTaskHandle;  /* LLCC68 芯片业务任务实例(RX/扫描 + TX 发送) */
osThreadId_t Sx1262ChipTaskHandle;  /* SX1262 芯片业务任务实例(RX/扫描 + TX 发送) */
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
    //uint32_t diag_cnt = 0;
    for(;;) {
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        HAL_IWDG_Refresh(&hiwdg);
        vTaskDelay(500);
        // if ((++diag_cnt % 20) == 0) {
        //     lora_diag_print();             /* 排障:每 10s 一条运行链快照 */
        // }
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
 * 只做业务,不读 SPI。数据由 IRQ 任务读好放在 inst->rx_active_buf/inst->rx_len/inst->rx_valid 里。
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
                /* 发完等 TX_DONE(interval+500);包间等待用 interval */
                timeout = (inst->rt->radio == LORA_RADIO_TX)
                          ? (inst->rt->tx_interval_ms + 500)
                          : inst->rt->tx_interval_ms;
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
     * 类型模板 LoraChipTask/LoraRxTask 各实例化两次,分别绑定两颗芯片。 */
    LoraCreateTask(&Llcc68ChipTaskHandle, LoraChipTask, (void *)lora_get_llcc68(),
                   &LoraChipTask_attributes, "LLCC68 CHIP");
    LoraCreateTask(&Sx1262ChipTaskHandle, LoraChipTask, (void *)lora_get_sx1262(),
                   &LoraChipTask_attributes, "SX1262 CHIP");
    LoraCreateTask(&Llcc68RxTaskHandle, LoraRxTask, (void *)lora_get_llcc68(),
                   &LoraRxTask_attributes, "LLCC68 RX");
    LoraCreateTask(&Sx1262RxTaskHandle, LoraRxTask, (void *)lora_get_sx1262(),
                   &LoraRxTask_attributes, "SX1262 RX");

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
    /* 复位原因取证(排障"PA 发射导致整机复位"):STM32F4 RCC->CSR 标志位。
     * IWDGRSTF=看门狗复位 BORRSTF=欠压复位 PORRSTF=上电复位 SFTRSTF=软复位 */
    // {
    //     volatile uint32_t csr = RCC->CSR;
    //     printf("[RST] CSR=0x%08lX %s%s%s%s%s\r\n", (unsigned long)csr,
    //            (csr & RCC_CSR_IWDGRSTF)  ? "IWDG " : "",
    //            (csr & RCC_CSR_BORRSTF)   ? "BOR "  : "",
    //            (csr & RCC_CSR_PORRSTF)   ? "POR "  : "",
    //            (csr & RCC_CSR_SFTRSTF)   ? "SFT "  : "",
    //            (csr & RCC_CSR_PINRSTF)   ? "PIN "  : "");
    //     __HAL_RCC_CLEAR_RESET_FLAGS();
    // }
    // /* 上次 HardFault 取证(HardFault_Handler 写入 RTC 备份寄存器) */
    // __HAL_RCC_PWR_CLK_ENABLE();
    // HAL_PWR_EnableBkUpAccess();
    // __HAL_RCC_RTC_ENABLE();
    // if (RTC->BKP3R == 0xFA17) {
    //     printf("[FAULT] CFSR=0x%08lX HFSR=0x%08lX BFAR=0x%08lX (上次 HardFault)\r\n",
    //            (unsigned long)RTC->BKP0R, (unsigned long)RTC->BKP1R, (unsigned long)RTC->BKP2R);
    //     RTC->BKP3R = 0;
    // }
    uint8_t lora_init = LoraInit();
    if (lora_init == 0) {
        printf("LORA INIT SUCCESS\r\n");
    } else {
        printf("LORA INIT FAILED\r\n");
    }
    /* TX 已并进 lora_rt_step(phase==TX -> lora_tx_step),
     * 不再需要独立的 TX 信源任务 LoraTestTask。 */
    vTaskDelete(NULL);

}