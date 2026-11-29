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



//lora 任务:按「任务类型」划分 —— LoraIrqTask(IRQ 读数据)与 LoraChipTask(非 TX 业务)
//都是类型模板,每颗芯片各实例化一次(入口函数由 argument 区分目标芯片实例);
//LoraTestTask(TX 信源,TX 不发中断、由定时器驱动)全局唯一。
/* 属性按类型共用(同类型两实例同栈/同优先级);句柄按芯片实例区分,
 * 供 ISR 按 GPIO 分派通知 + LoraManager 的 inst->task 绑定使用。 */
osThreadId_t Llcc68IrqTaskHandle;   /* LLCC68 IRQ 读数据任务实例 */
osThreadId_t Sx1262IrqTaskHandle;   /* SX1262 IRQ 读数据任务实例 */
osThreadId_t Llcc68ChipTaskHandle;  /* LLCC68 非 TX 业务任务实例(SCAN/MONITOR/GUARD/RX 收包) */
osThreadId_t Sx1262ChipTaskHandle;  /* SX1262 非 TX 业务任务实例(SCAN/MONITOR/GUARD/RX 收包) */
const osThreadAttr_t LoraIrqTask_attributes = {
    .name = "LoraIrqTask",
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
osThreadId_t LoraTestTaskHandle;
void LoraInitTask(void *argument);
void LoraTestTask(void *argument);
const osThreadAttr_t LoraInitTask_attributes = {
    .name = "LoraInitTask",
    .stack_size = 512 * 4,
    .priority = osPriorityNormal,
};
const osThreadAttr_t LoraTestTask_attributes = {
    .name = "LoraTestTask",
    .stack_size = 1024 * 4,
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
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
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
/* IRQ 读数据任务:类型模板,每颗芯片各实例化一次,argument = 各芯片 LoraInstance*。
 * 只做"读数据"(SPI 只在这里做),不做出任何业务决策 */
void LoraIrqTask(void *argument) {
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

/* 非 TX 业务任务:类型模板,每颗芯片各实例化一次(由 DIO1 中断经 IRQ 任务驱动;
 * TX 由定时器驱动、不发中断,不走本任务)。argument = 各芯片 LoraInstance*。
 * 只做业务,不读 SPI。数据由 IRQ 任务读好放在 inst->rx_active_buf/inst->rx_len/inst->rx_valid 里。
 * 运行阶段(SCAN/MONITOR/GUARD)按 rx_timeout_ms 软超时等通知:即使 DIO1 事件
 * 丢失(如 CAD 假阳性后 RX 一直无包),超时也会空转一次推进状态机,不挂死;
 * 非运行阶段(IDLE 长听)则永久等待收包通知。 */
void LoraChipTask(void *argument) {
    LoraInstance *inst = (LoraInstance *)argument;
    inst->task = xTaskGetCurrentTaskHandle();   /* 登记自己为业务任务 */
    for (;;) {
        uint32_t timeout = portMAX_DELAY;
        if (inst->rt != NULL && inst->rt->running) {
            timeout = inst->rt->rx_timeout_ms;
            if (timeout == 0) {
                timeout = portMAX_DELAY;        /* 未配置超时则永久等 */
            }
        }
        ulTaskNotifyTake(pdTRUE, timeout);      /* 等 IRQ 任务的通知;超时返回 pdFALSE,同样空转 */
        lora_chip_process(inst);                /* 业务处理;超时空转时 irq_status 为 0 走兜底 */
    }
}

/* 任务创建通用样板:osThreadNew + 失败检查 + 栈水位打印。
 * 三个 Lora 任务只是句柄/入口/参数/属性/名字不同,抽成一个辅助函数避免三份重复代码。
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
    /* 非 TX 业务任务先创建:LoraInit 会把它写进各芯片 inst->task,IRQ 任务据此转发通知。
     * 类型模板 LoraChipTask/LoraIrqTask 各实例化两次,分别绑定两颗芯片。 */
    LoraCreateTask(&Llcc68ChipTaskHandle, LoraChipTask, (void *)lora_get_llcc68(),
                   &LoraChipTask_attributes, "LLCC68 CHIP");
    LoraCreateTask(&Sx1262ChipTaskHandle, LoraChipTask, (void *)lora_get_sx1262(),
                   &LoraChipTask_attributes, "SX1262 CHIP");
    LoraCreateTask(&Llcc68IrqTaskHandle, LoraIrqTask, (void *)lora_get_llcc68(),
                   &LoraIrqTask_attributes, "LLCC68 IRQ");
    LoraCreateTask(&Sx1262IrqTaskHandle, LoraIrqTask, (void *)lora_get_sx1262(),
                   &LoraIrqTask_attributes, "SX1262 IRQ");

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
        printf("LORA INIT FAILED\r\n");
    }
    //TX 发送任务(上位机 TX_REQ/TX_STOP_REQ 驱动的单一发送器:
    //开机后不自动发包,也不绑定某颗芯片,等待 TX_REQ 置目标芯片 runtime
    //(phase=TX/running)后按请求里的 chip 字段解析目标实例持续发)
    LoraTestTaskHandle = osThreadNew(LoraTestTask, NULL, &LoraTestTask_attributes);
    if (LoraTestTaskHandle == NULL) {
        printf("LORA TEST CREATE FAILED   free=%d\r\n", (int)xPortGetFreeHeapSize());
    }
    vTaskDelete(NULL);

}
//注意，llcc68和sx1262在同一时间只能有一个处于tx状态
void LoraTestTask(void *argument) {
    (void)argument;                     /* TX 信源任务不绑定芯片:目标芯片由 TX_REQ 的 chip 字段解析 */
    LoraTest();
}