#ifndef __LHA7924_H
#define __LHA7924_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h7xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * 驱动特性与调用约束（务必阅读）
 * ----------------------------------------------------------------------------
 * 1. 阻塞式实现：本驱动所有寄存器/转换读写函数（LHA7924_WriteReg16 /
 *    LHA7924_ReadReg16 / LHA7924_ReadRaw / LHA7924_Init / LHA7924_SetConfig /
 *    LHA7924_ReadSingleShotVoltage / LHA7924_ReadSingleShotVoltageIrq）内部
 *    均调用 HAL_I2C_Mem_Write/Read，并可能用 HAL_Delay()/HAL_GetTick() 忙等待。
 *    调用方会被阻塞，直到 I2C 传输完成或超时返回。
 * 2. 非可重入：不要让两个任务或中断同时对同一个 LHA7924_HandleTypeDef 实例
 *    调用上述函数——它们共享该句柄的状态字段（mux/pga/mode/dr）和内部静态
 *    变量（如 s_rdy_done），并发调用会破坏这些状态或引发 I2C 总线冲突。
 * 3. 禁止在中断服务程序（ISR）中调用任何阻塞式函数：HAL_Delay() 以及内部
 *    依赖 HAL_GetTick() 的忙等待循环都依赖 SysTick 中断持续递增 tick 计数。
 *    若在中断上下文中调用这些函数，SysTick 可能被阻塞或延迟触发，导致
 *    tick 永不前进、循环永久不退出，程序会在中断里死锁。
 *    在 ISR 中唯一允许调用的函数是 LHA7924_RdyNotifyFromISR()：它只做一次
 *    标志位置位，不访问 I2C 总线、不调用 HAL_Delay，可安全用于中断上下文。
 * ============================================================================ */

/* ==================== I2C 从机地址 (7位地址) ==================== */
#define LHA7924_ADDR_GND        0x48U   /* ADDR 接 GND 时的 7 位从机地址 (1001000) */

/* ==================== 寄存器地址映射 (P[4:0]) ==================== */
#define LHA7924_REG_CONVERSION  0x00U   /* 24-bit 只读: 转换结果寄存器 */
#define LHA7924_REG_CONFIG      0x01U   /* 16-bit 读写: 配置寄存器 (复位值 0x8583) */
#define LHA7924_REG_LO_THRESH   0x02U   /* 16-bit 读写: 比较器低阈值 (RDY 模式下只用 MSB) */
#define LHA7924_REG_HI_THRESH   0x03U   /* 16-bit 读写: 比较器高阈值 (RDY 模式下只用 MSB) */

/* ==================== ALERT/RDY 转换完成引脚 (按板子实际接线改) ==================== */
/* 手册 9.3.8: ALERT/RDY(2脚) 可作转换完成输出, 开漏, 需上拉; 单次模式 COMP_POL=0 时
 * 转换中=高电平, 完成=低电平 (下降沿即完成时刻)。下面两行是占位值, 必须改成板上
 * 本板接线: ALERT/RDY -> PB10 (EXTI 线 10, 与线 11~15 共用 EXTI15_10 中断)。 */
#define LHA7924_RDY_GPIO_PORT   GPIOB
#define LHA7924_RDY_GPIO_PIN    GPIO_PIN_10

/* 默认 I2C 超时时间 (ms) */
#define LHA7924_I2C_TIMEOUT     100U

/* ==================== 配置寄存器位域定义 ==================== */
/* 输入多路复用器 MUX[2:0] (Bits 14:12) */
typedef enum {
    LHA7924_MUX_AIN0_AIN1 = 0x00U,  /* 差分: AINP=AIN0, AINN=AIN1 (默认) */
    LHA7924_MUX_AIN0_AIN3 = 0x01U,  /* 差分: AINP=AIN0, AINN=AIN3 */
    LHA7924_MUX_AIN1_AIN3 = 0x02U,  /* 差分: AINP=AIN1, AINN=AIN3 */
    LHA7924_MUX_AIN2_AIN3 = 0x03U,  /* 差分: AINP=AIN2, AINN=AIN3 */
    LHA7924_MUX_AIN0_GND  = 0x04U,  /* 单端: AINP=AIN0, AINN=GND */
    LHA7924_MUX_AIN1_GND  = 0x05U,  /* 单端: AINP=AIN1, AINN=GND */
    LHA7924_MUX_AIN2_GND  = 0x06U,  /* 单端: AINP=AIN2, AINN=GND */
    LHA7924_MUX_AIN3_GND  = 0x07U   /* 单端: AINP=AIN3, AINN=GND */
} LHA7924_Mux_t;

/* 可编程增益放大器 PGA[2:0] (Bits 11:9) -> 满量程范围 FSR */
typedef enum {
    LHA7924_PGA_6_144V = 0x00U,     /* FSR = ±6.144V (输入不可超 VDD+0.3V) */
    LHA7924_PGA_4_096V = 0x01U,     /* FSR = ±4.096V (输入不可超 VDD+0.3V) */
    LHA7924_PGA_2_048V = 0x02U,     /* FSR = ±2.048V (默认) */
    LHA7924_PGA_1_024V = 0x03U,     /* FSR = ±1.024V */
    LHA7924_PGA_0_512V = 0x04U,     /* FSR = ±0.512V */
    LHA7924_PGA_0_256V = 0x05U      /* FSR = ±0.256V */
} LHA7924_Pga_t;

/* 操作模式 MODE (Bit 8) */
typedef enum {
    LHA7924_MODE_CONTINUOUS = 0x00U, /* 连续转换模式 */
    LHA7924_MODE_SINGLE     = 0x01U  /* 单次转换/掉电模式 (默认) */
} LHA7924_Mode_t;

/* 输出数据速率 DR[2:0] (Bits 7:5) */
typedef enum {
    LHA7924_DR_5SPS    = 0x00U,     /* 5 SPS */
    LHA7924_DR_10SPS   = 0x01U,     /* 10 SPS */
    LHA7924_DR_20SPS   = 0x02U,     /* 20 SPS */
    LHA7924_DR_50SPS   = 0x03U,     /* 50 SPS */
    LHA7924_DR_100SPS  = 0x04U,     /* 100 SPS (默认) */
    LHA7924_DR_250SPS  = 0x05U,     /* 250 SPS */
    LHA7924_DR_500SPS  = 0x06U,     /* 500 SPS */
    LHA7924_DR_1000SPS = 0x07U      /* 1000 SPS */
} LHA7924_DataRate_t;

/* 设备句柄结构体 */
typedef struct {
    I2C_HandleTypeDef *hi2c;        /* I2C 句柄指针 (如 &hi2c1) */
    uint8_t            dev_addr_7b; /* 7 位从机地址 */
    LHA7924_Mux_t      mux;         /* 当前通道配置 */
    LHA7924_Pga_t      pga;         /* 当前 PGA 量程 */
    LHA7924_Mode_t     mode;        /* 转换模式 */
    LHA7924_DataRate_t dr;          /* 数据速率 */
    bool               rdy_enabled; /* ALERT/RDY 转换完成中断已使能 */
    GPIO_TypeDef      *rdy_port;    /* RDY 引脚端口 */
    uint16_t           rdy_pin;     /* RDY 引脚编号 */
} LHA7924_HandleTypeDef;

/* ==================== 外部 API 声明 ==================== */
HAL_StatusTypeDef LHA7924_Init(LHA7924_HandleTypeDef *hlha, I2C_HandleTypeDef *hi2c, uint8_t dev_addr_7b);
HAL_StatusTypeDef LHA7924_WriteReg16(LHA7924_HandleTypeDef *hlha, uint8_t reg, uint16_t val);
HAL_StatusTypeDef LHA7924_ReadReg16(LHA7924_HandleTypeDef *hlha, uint8_t reg, uint16_t *val);
HAL_StatusTypeDef LHA7924_SetConfig(LHA7924_HandleTypeDef *hlha,
                                    LHA7924_Mux_t mux,
                                    LHA7924_Pga_t pga,
                                    LHA7924_Mode_t mode,
                                    LHA7924_DataRate_t dr);
HAL_StatusTypeDef LHA7924_ReadRaw(LHA7924_HandleTypeDef *hlha, int32_t *raw_code);
float             LHA7924_ConvertToVoltage(const LHA7924_HandleTypeDef *hlha, int32_t raw_code);
/* 按数据速率(dr)查表返回"足够完成一次转换"的最小超时时间 (ms)，已包含
 * 转换基准耗时的安全余量（基准 x1.5 后再加 5ms 的 I2C 固定开销）。
 * timeout_ms 参数若小于本函数的返回值会被内部自动抬高，详见下方两个
 * ReadSingleShotVoltage* 函数的说明；外部也可直接调用它来决定自己的等待策略。 */
uint32_t LHA7924_GetConversionTimeoutMs(LHA7924_DataRate_t dr);

/* [已弃用] 纯 OS 位轮询版单次采样。原问题（超时与 dr 脱钩、超时后数据归属
 * 不可靠）中的"超时与 dr 脱钩"已通过内部自动按 dr 抬高超时下限修复：传入
 * 的 timeout_ms 会与 LHA7924_GetConversionTimeoutMs(dr) 取较大值生效，不会
 * 再小于该数据速率下的最小安全等待时间。但"超时后数据归属不可靠"（句柄
 * mux/mode 已提前更新、器件可能仍在转换）仍未解决，故继续标记弃用。新代码
 * 请使用下方的 LHA7924_ReadSingleShotVoltageIrq。保留本函数仅为兼容旧调用
 * 点，计划在后续版本中移除。 */
#if defined(__GNUC__) || defined(__clang__) || (defined(__ARMCC_VERSION) && __ARMCC_VERSION >= 6010050)
HAL_StatusTypeDef LHA7924_ReadSingleShotVoltage(LHA7924_HandleTypeDef *hlha,
                                              LHA7924_Mux_t mux,
                                              float *voltage_v,
                                              uint32_t timeout_ms)
    __attribute__((deprecated("改用 LHA7924_ReadSingleShotVoltageIrq")));
#else
HAL_StatusTypeDef LHA7924_ReadSingleShotVoltage(LHA7924_HandleTypeDef *hlha,
                                              LHA7924_Mux_t mux,
                                              float *voltage_v,
                                              uint32_t timeout_ms);
#endif
/* 使能 ALERT/RDY 转换完成中断: 写阈值寄存器切 RDY 模式 (与比较器报警功能互斥),
 * 并把 port/pin 配置为下降沿 EXTI 输入 (内部上拉兜底, 板上有外部上拉更好)。
 * 调用方还需提供 EXTI 中断处理: 见 LHA7924_RdyNotifyFromISR 说明。 */
HAL_StatusTypeDef LHA7924_EnableRdyInterrupt(LHA7924_HandleTypeDef *hlha,
                                             GPIO_TypeDef *port, uint16_t pin);
/* 在 EXTI 回调中调用 (中断上下文只置标志, 不做 I2C 操作):
 *   void HAL_GPIO_EXTI_Callback(uint16_t pin) {
 *       if (pin == LHA7924_RDY_GPIO_PIN) LHA7924_RdyNotifyFromISR();
 *   }
 * 并为对应 EXTI 线提供 IRQHandler (PB10 线 10~15 共用):
 *   void EXTI15_10_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(LHA7924_RDY_GPIO_PIN); } */
void              LHA7924_RdyNotifyFromISR(void);
/* 单次采样 (RDY 中断版): 启动转换后以 __WFI 睡眠等待下降沿, 唤醒后读结果。
 * 需先调用 LHA7924_EnableRdyInterrupt。timeout_ms 同样会与
 * LHA7924_GetConversionTimeoutMs(hlha->dr) 取较大值生效——中断只是改变了
 * "如何判断转换完成"，不会自动让超时判据跟着数据速率走，仍需显式抬高。 */
HAL_StatusTypeDef LHA7924_ReadSingleShotVoltageIrq(LHA7924_HandleTypeDef *hlha,
                                                   LHA7924_Mux_t mux,
                                                   float *voltage_v,
                                                   uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* __LHA7924_H */
