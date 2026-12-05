# STM32H750_LHA7924

基于 `STM32H750VBT6`（STM32CubeMX + Keil MDK-ARM + STM32H7 HAL 库）驱动 24 位 I2C ADC `LHA7924` 的示例工程。

## 硬件与引脚配置

- **MCU**：`STM32H750VBT6`（外部晶振 HSE + PLL，SYSCLK = 75 MHz）
- **I2C1**：`PB8` (SCL)、`PB9` (SDA)，LHA7924 默认 7 位从机地址 `0x48`（`ADDR` 引脚接 GND）
- **USART2**：`PA2` (TX)、`PA3` (RX)，波特率 `115200-8-N-1`，已重定向 `fputc` 用于串口输出电压读数（MicroLIB 下以整数 mV 格式打印）
- **SWD 调试接口**：`PA13` (SWDIO)、`PA14` (SWCLK)

## 驱动说明

LHA7924 驱动位于 [LHA7924.h](Core/Inc/LHA7924.h) 和 [LHA7924.c](Core/Src/LHA7924.c)，主要 API 包括：

- `LHA7924_Init`：检测 I2C 设备在线状态并写入默认配置
- `LHA7924_SetConfig`：配置输入通道（MUX）、PGA 量程、工作模式及采样率
- `LHA7924_ReadRaw`：读取 24 位转换结果并符号扩展为 `int32_t`
- `LHA7924_ConvertToVoltage`：将原始码值转换为电压值（单位：V）
- `LHA7924_ReadSingleShotVoltage`：触发单次转换、轮询等待完成并直接返回电压值
- `LHA7924_WriteReg16` / `LHA7924_ReadReg16`：读写 16 位寄存器
- `LHA7924_EnableRdyInterrupt` / `LHA7924_ReadSingleShotVoltageIrq`：使能 ALERT/RDY 转换完成中断（PB10/EXTI）并以中断等待代替 OS 轮询的单次采样

[main.c](Core/Src/main.c) 默认配置为：差分通道 `AIN0-AIN1`、PGA 量程 `±2.048V`、单次转换模式、`100 SPS`，主循环每 `500 ms` 采集一次并通过 `USART2` 打印结果。

## Demo 板硬件（据原理图 LHA79X4_DEMO_V2_1 核实）

- **I2C 地址**：ADDR 由 R8 4.7kΩ 下拉到 GND（R3 上拉、R2/R7 地址跳线均不贴），固定 `0x48`
- **I2C 上拉**：SCL/SDA 各有 4.7kΩ 上拉到 VDD（R5/R6），到 MCU 侧各串 22Ω（R13/R14）
- **ALERT/RDY**：R4 4.7kΩ 上拉到 VDD，经 R15 22Ω 接 STM32 的 `PB10`（EXTI 线 10）
- **供电**：芯片 VDD（DUT_VDD）经 J5 跳线接 VDD 轨，可选外部供电或 MCU 3.3V（J8）；J5 未插帽时芯片无电。3.3V 供电时 ±4.096V/±6.144V 量程达不到满量程，±2.048V 档不受影响
- **模拟输入**：AIN0~AIN3 每路串 499Ω 并对地 4.7nF（约 68kHz 低通）

## 仓库结构

- `Core/`：应用层源码与头文件（含 `LHA7924` 驱动与 CubeMX 外设初始化代码）
- `Drivers/`：CMSIS 与 `STM32H7xx_HAL_Driver` 库文件
- `MDK-ARM/`：Keil MDK-ARM 工程文件（`H750_LHA7924.uvprojx`、`H750_LHA7924.uvoptx`、`startup_stm32h750xx.s`）
- `H750_LHA7924.ioc`：STM32CubeMX 工程配置文件
- `LHA7924_Datasheet_CN_Rev.C.pdf`：LHA7924 中文数据手册
- `LHA79X4_DEMO_V2_1_SCH.pdf`：Demo 板原理图（待上传）

## 编译与使用

1. 使用 Keil MDK-ARM 打开 `MDK-ARM/H750_LHA7924.uvprojx`。
2. 直接编译并下载到 `STM32H750VBT6` 目标板（需开启 MicroLIB 或保持现有工程配置以支持 `fputc` 重定向）。
3. 连接 `USART2`（`PA2`/`PA3`，`115200-8-N-1`）查看初始化状态及 `AIN0-AIN1` 差分电压打印输出。
