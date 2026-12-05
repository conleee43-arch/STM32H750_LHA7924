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

[main.c](Core/Src/main.c) 默认配置为：差分通道 `AIN0-AIN1`、PGA 量程 `±2.048V`、单次转换模式、`100 SPS`，主循环每 `500 ms` 采集一次并通过 `USART2` 打印结果。

## 仓库结构

- `Core/`：应用层源码与头文件（含 `LHA7924` 驱动与 CubeMX 外设初始化代码）
- `Drivers/`：CMSIS 与 `STM32H7xx_HAL_Driver` 库文件
- `MDK-ARM/`：Keil MDK-ARM 工程文件（`H750_LHA7924.uvprojx`、`H750_LHA7924.uvoptx`、`startup_stm32h750xx.s`）
- `H750_LHA7924.ioc`：STM32CubeMX 工程配置文件
- `LHA7924_Datasheet_CN_Rev.C.pdf`：LHA7924 中文数据手册

## 编译与使用

1. 使用 Keil MDK-ARM 打开 `MDK-ARM/H750_LHA7924.uvprojx`。
2. 直接编译并下载到 `STM32H750VBT6` 目标板（需开启 MicroLIB 或保持现有工程配置以支持 `fputc` 重定向）。
3. 连接 `USART2`（`PA2`/`PA3`，`115200-8-N-1`）查看初始化状态及 `AIN0-AIN1` 差分电压打印输出。
