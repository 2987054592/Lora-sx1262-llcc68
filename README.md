# LoraCopy 下位机固件

基于 **STM32F429IGT6** 的多通道 LoRa 扫描/复制/控守设备固件。下位机以 **裸 TCP** 方式主动连接上位机服务器，接收上位机下发的 CAD 盲扫、重点监测、控守、发射等任务指令并实时上报结果。

## 功能特性

- **四路射频芯片并发工作**：通过 4 路独立 SPI 挂载 1×LR1121 + 3×SX1262，各芯片独立接入/发射；
- **多任务调度**（FreeRTOS / CMSIS-OS2）：每颗芯片一套「IRQ 取数任务 + 芯片业务任务」，另含看门狗、TCP 连接/收发/处理、USART 转发等任务；
- **三种业务模式**：CAD 盲扫（SCAN）、重点监测（MONITOR）、控守（GUARD），参数由上位机动态下发；
- **持续发射**：按上位机指定频点/参数循环发包，支持停止并回传累计统计快照；
- **TCP 命令框架**：`AP_HEADER(8B) + AP_RESULT(3B Head) + payload` 统一收发，支持请求应答配对与异步任务完成上报；
- **大扫描结果表置于 CCMRAM**：主 RAM 192KB 不足（原占用超限 105.84%），将 4×12KB 纯 CPU 读写的扫描结果表迁入 64KB CCMRAM；
- **ETH RMII + LAN8742 PHY**，静态 IP 由 Flash 中配置下发后生效。

## 硬件平台

| 项 | 说明 |
|---|---|
| MCU | STM32F429IGT6（180MHz，192KB RAM / 1MB Flash，64KB CCMRAM） |
| 射频芯片 | LR1121（SPI1）、SX1262_0（SPI2）、SX1262_1（SPI3）、SX1262_2（SPI4） |
| 网络 | ETH RMII + LAN8742 PHY，LwIP v2.1.2 |
| 调试/转发口 | USART（DMA） |
| 看门狗 | IWDG（256 分频 / 625 reload） |

> 注：工程变量/任务名中 `llcc68` 为历史沿用名称，该通道硬件实际为 **LR1121**。

## 目录结构

```
LoraCopy/
├── App/
│   ├── Flash/            # Flash 存储（ETH 等配置读写）
│   ├── FreertosTask/     # FreeRTOS 任务创建与入口（FreeRtosHandler.c）
│   ├── Tcp/              # TCP 收发、命令分发、组包（TcpDataProcess.c）
│   └── UsartHandler/     # USART 转发
├── common/               # 核心业务层
│   ├── LoraStruct.h      # 数据结构/协议枚举（芯片、参数、状态、协议载荷）
│   ├── LoraDevice.c      # 驱动绑定与芯片操作封装（QoS 表）
│   ├── LoraManager.c     # 芯片实例、任务状态机、上位机命令入口
│   └── lora_if_ctx.h     # 驱动接口上下文约束
├── Core/                 # STM32CubeMX 生成（HAL、时钟、GPIO 等）
├── cmake/                # CMake 工程与 arm-none-eabi 工具链
├── sx1262/  llcc68/      # LibDriver 风格底层驱动 + interface 适配层
├── lr1121/  SWDR001/     # Semtech 官方 LR11XX 驱动（含 WiFi/GNSS）
├── Middlewares/          # FreeRTOS、LwIP 中间件
└── CMakeLists.txt        # 工程构建（源文件/Include/宏定义）
```

## 构建

工程使用 **CMake + Ninja + arm-none-eabi-gcc**。

```bash
# 配置（Debug / Release）
cmake --preset Debug
# 构建
cmake --build --preset Debug
```

需要的工具链：
- ARM GCC 交叉编译器（`arm-none-eabi-gcc`，路径见 `cmake/gcc-arm-none-eabi.cmake`）
- Ninja、CMake ≥ 3.22

生成固件位于 `build/Debug/` 下，可通过 ST-Link 等工具烧录。

## 上电流程

```
main → HAL/时钟/外设初始化（GPIO/DMA/IWDG/SPI/LWIP 等）
     → osKernelInitialize → 创建各 FreeRTOS 任务
     → osKernelStart
     → WatchDogTask / InitLWIP 初始化网络并主动连接上位机
     → 创建各芯片 IRQ 任务与业务任务，LoraInit 配好四颗芯片进入连续接收
```

## 上位机协议

- 传输：裸 TCP，下位机为客户端，主动连接上位机服务器；
- 帧格式：`AP_HEADER(8B) + payload`（上位机→MCU，Magic=0x1234），`AP_HEADER(8B) + AP_RESULT(3B Head) + payload`（MCU→上位机，Magic=0x5678）；
- 多字节字段一律小端；命令类型、载荷结构与错误码定义见 `common/LoraStruct.h`，分发/组包见 `App/Tcp/TcpDataProcess.c`。

## 设计要点与注意

- **CCMRAM 使用约束**：`.ccmram` 段由链接脚本 `STM32F429xx_FLASH.ld` 定位到 64KB CCMRAM（地址 0x10000000），该段不做启动清零，且 CCMRAM 无法被 DMA/外设访问。扫描结果表为纯 CPU 读写数据，适用该区域；读取前必须先 memset（LoraInit 中已兜底清零）。
- **任务优先级**：TCP 发送任务优先级高于芯片业务任务，防止 CAD 命中突发时队列堆积丢命中帧。
- **ISR 与 SPI**：ISR 只做 `vTaskNotifyGiveFromISR` 唤醒接收任务，SPI 操作全部由任务上下文完成。