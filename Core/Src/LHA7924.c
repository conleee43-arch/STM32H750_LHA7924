#include "LHA7924.h"

#define LHA7924_CFG_OS_MASK         0x8000U
#define LHA7924_CFG_COMP_DISABLE    0x0003U
#define LHA7924_RAW_SIGN_BIT        0x00800000U
#define LHA7924_RAW_SIGN_EXT_MASK   0xFF000000U
#define LHA7924_FULL_SCALE_CODE     8388608.0f

/* 将 7 位地址转换为 HAL 要求的左移 1 位格式 */
static inline uint16_t LHA7924_DevAddr8b(const LHA7924_HandleTypeDef *hlha)
{
    return (uint16_t)((uint16_t)hlha->dev_addr_7b << 1);
}

/* 获取当前 PGA 对应的单边满量程电压 (V) */
static float LHA7924_GetFullScaleVoltage(LHA7924_Pga_t pga)
{
    static const float kFullScaleV[] = {
        6.144f, 4.096f, 2.048f, 1.024f, 0.512f, 0.256f
    };
    uint32_t idx = (uint32_t)pga;

    if (idx < (uint32_t)(sizeof(kFullScaleV) / sizeof(kFullScaleV[0]))) {
        return kFullScaleV[idx];
    }
    return 2.048f;
}

/* 组装 16 位配置寄存器值 (默认禁用比较器) */
static uint16_t LHA7924_BuildConfig(LHA7924_Mux_t mux,
                                    LHA7924_Pga_t pga,
                                    LHA7924_Mode_t mode,
                                    LHA7924_DataRate_t dr,
                                    bool start_single,
                                    bool rdy_enabled)
{
    /* RDY 模式要求 COMP_QUE != 11 (手册 9.3.8), 取 00; 否则写 11 禁用比较器 */
    uint16_t cfg = rdy_enabled ? 0x0000U : LHA7924_CFG_COMP_DISABLE;

    if (start_single) {
        cfg |= LHA7924_CFG_OS_MASK;
    }
    cfg |= (uint16_t)(((uint16_t)mux  & 0x07U) << 12);
    cfg |= (uint16_t)(((uint16_t)pga  & 0x07U) << 9);
    cfg |= (uint16_t)(((uint16_t)mode & 0x01U) << 8);
    cfg |= (uint16_t)(((uint16_t)dr   & 0x07U) << 5);
    return cfg;
}

/* ======== 参数范围校验：避免掩码环绕导致静默配置错通道/模式/量程 ======== */
static HAL_StatusTypeDef LHA7924_ValidateMux(LHA7924_Mux_t mux)
{
    switch (mux) {
        case LHA7924_MUX_AIN0_AIN1:
        case LHA7924_MUX_AIN0_AIN3:
        case LHA7924_MUX_AIN1_AIN3:
        case LHA7924_MUX_AIN2_AIN3:
        case LHA7924_MUX_AIN0_GND:
        case LHA7924_MUX_AIN1_GND:
        case LHA7924_MUX_AIN2_GND:
        case LHA7924_MUX_AIN3_GND:
            return HAL_OK;
        default:
            return HAL_ERROR;
    }
}

static HAL_StatusTypeDef LHA7924_ValidatePga(LHA7924_Pga_t pga)
{
    switch (pga) {
        case LHA7924_PGA_6_144V:
        case LHA7924_PGA_4_096V:
        case LHA7924_PGA_2_048V:
        case LHA7924_PGA_1_024V:
        case LHA7924_PGA_0_512V:
        case LHA7924_PGA_0_256V:
            return HAL_OK;
        default:
            return HAL_ERROR;
    }
}

static HAL_StatusTypeDef LHA7924_ValidateMode(LHA7924_Mode_t mode)
{
    switch (mode) {
        case LHA7924_MODE_CONTINUOUS:
        case LHA7924_MODE_SINGLE:
            return HAL_OK;
        default:
            return HAL_ERROR;
    }
}

static HAL_StatusTypeDef LHA7924_ValidateDataRate(LHA7924_DataRate_t dr)
{
    switch (dr) {
        case LHA7924_DR_5SPS:
        case LHA7924_DR_10SPS:
        case LHA7924_DR_20SPS:
        case LHA7924_DR_50SPS:
        case LHA7924_DR_100SPS:
        case LHA7924_DR_250SPS:
        case LHA7924_DR_500SPS:
        case LHA7924_DR_1000SPS:
            return HAL_OK;
        default:
            return HAL_ERROR;
    }
}

/**
 * @brief  按数据速率(dr)返回一次转换足够安全的最小超时时间 (ms)
 * @note   基准值取自每个数据速率对应的理论单次转换周期 (1000/SPS，向上取整)，
 *         再乘 1.5 倍余量并加 5ms 的 I2C 事务固定开销，兼顾器件/总线抖动。
 *         越界 dr 走最保守档位 (5SPS 对应的基准)，不会返回过小的值。
 */
uint32_t LHA7924_GetConversionTimeoutMs(LHA7924_DataRate_t dr)
{
    /* 下标与 LHA7924_DataRate_t 枚举值一一对应: 5/10/20/50/100/250/500/1000 SPS */
    static const uint32_t kBaseConversionMs[] = {
        200U, /* 5SPS   -> 1000/5   = 200ms */
        100U, /* 10SPS  -> 1000/10  = 100ms */
        50U,  /* 20SPS  -> 1000/20  = 50ms  */
        20U,  /* 50SPS  -> 1000/50  = 20ms  */
        10U,  /* 100SPS -> 1000/100 = 10ms  */
        4U,   /* 250SPS -> 1000/250 = 4ms   */
        2U,   /* 500SPS -> 1000/500 = 2ms   */
        1U    /* 1000SPS-> 1000/1000= 1ms   */
    };
    uint32_t idx = (uint32_t)dr;
    uint32_t base_ms;

    if (idx < (uint32_t)(sizeof(kBaseConversionMs) / sizeof(kBaseConversionMs[0]))) {
        base_ms = kBaseConversionMs[idx];
    } else {
        base_ms = kBaseConversionMs[0]; /* 越界时按最慢速率估算，保守不会超时过早 */
    }
    /* 基准 x1.5 (整数运算: *3/2) + 5ms I2C 固定开销余量 */
    return (base_ms * 3U) / 2U + 5U;
}

/**
 * @brief  向 16 位寄存器写入数据 (MSB 在前)
 */
HAL_StatusTypeDef LHA7924_WriteReg16(LHA7924_HandleTypeDef *hlha, uint8_t reg, uint16_t val)
{
    uint8_t buf[2];

    if (hlha == NULL || hlha->hi2c == NULL) {
        return HAL_ERROR;
    }

    buf[0] = (uint8_t)((val >> 8) & 0xFFU);
    buf[1] = (uint8_t)(val & 0xFFU);

    return HAL_I2C_Mem_Write(hlha->hi2c,
                             LHA7924_DevAddr8b(hlha),
                             reg & 0x1FU,
                             I2C_MEMADD_SIZE_8BIT,
                             buf,
                             2U,
                             LHA7924_I2C_TIMEOUT);
}

/**
 * @brief  从 16 位寄存器读取数据 (MSB 在前)
 */
HAL_StatusTypeDef LHA7924_ReadReg16(LHA7924_HandleTypeDef *hlha, uint8_t reg, uint16_t *val)
{
    uint8_t buf[2] = {0};
    HAL_StatusTypeDef status;

    if (hlha == NULL || hlha->hi2c == NULL || val == NULL) {
        return HAL_ERROR;
    }

    status = HAL_I2C_Mem_Read(hlha->hi2c,
                              LHA7924_DevAddr8b(hlha),
                              reg & 0x1FU,
                              I2C_MEMADD_SIZE_8BIT,
                              buf,
                              2U,
                              LHA7924_I2C_TIMEOUT);
    if (status == HAL_OK) {
        *val = ((uint16_t)buf[0] << 8) | (uint16_t)buf[1];
    }
    return status;
}

/**
 * @brief  初始化 LHA7924 句柄并写入默认配置
 * @param  hi2c        通常传入 &hi2c1
 * @param  dev_addr_7b 7 位从机地址 (如 LHA7924_ADDR_GND)
 */
HAL_StatusTypeDef LHA7924_Init(LHA7924_HandleTypeDef *hlha, I2C_HandleTypeDef *hi2c, uint8_t dev_addr_7b)
{
    HAL_StatusTypeDef status;

    if (hlha == NULL || hi2c == NULL) {
        return HAL_ERROR;
    }

    hlha->hi2c        = hi2c;
    hlha->dev_addr_7b = dev_addr_7b;
    hlha->rdy_enabled = false;
    hlha->rdy_port    = NULL;
    hlha->rdy_pin     = 0U;

    status = HAL_I2C_IsDeviceReady(hi2c, LHA7924_DevAddr8b(hlha), 3U, LHA7924_I2C_TIMEOUT);
    if (status != HAL_OK) {
        return status;
    }

    return LHA7924_SetConfig(hlha,
                             LHA7924_MUX_AIN0_AIN1,
                             LHA7924_PGA_2_048V,
                             LHA7924_MODE_SINGLE,
                             LHA7924_DR_100SPS);
}

/**
 * @brief  配置通道、PGA 量程、工作模式及采样率
 */
HAL_StatusTypeDef LHA7924_SetConfig(LHA7924_HandleTypeDef *hlha,
                                    LHA7924_Mux_t mux,
                                    LHA7924_Pga_t pga,
                                    LHA7924_Mode_t mode,
                                    LHA7924_DataRate_t dr)
{
    HAL_StatusTypeDef status;
    uint16_t cfg;

    if (hlha == NULL) {
        return HAL_ERROR;
    }

    /* 入口范围校验：拒绝非法枚举值，避免 BuildConfig 内部的位掩码把越界值
     * 静默环绕成另一个合法值（例如 mux=8 -> 0、mode=2 -> 0、pga=6/7 落到
     * 查表兜底的 2.048V 档）。 */
    if (LHA7924_ValidateMux(mux) != HAL_OK ||
        LHA7924_ValidatePga(pga) != HAL_OK ||
        LHA7924_ValidateMode(mode) != HAL_OK ||
        LHA7924_ValidateDataRate(dr) != HAL_OK) {
        return HAL_ERROR;
    }

    cfg = LHA7924_BuildConfig(mux, pga, mode, dr, false, hlha->rdy_enabled);
    status = LHA7924_WriteReg16(hlha, LHA7924_REG_CONFIG, cfg);
    if (status == HAL_OK) {
        hlha->mux  = mux;
        hlha->pga  = pga;
        hlha->mode = mode;
        hlha->dr   = dr;
    }
    return status;
}

/**
 * @brief  读取 24 位转换结果 (二进制补码，带符号扩展为 int32_t)
 */
HAL_StatusTypeDef LHA7924_ReadRaw(LHA7924_HandleTypeDef *hlha, int32_t *raw_code)
{
    uint8_t buf[3] = {0};
    HAL_StatusTypeDef status;
    uint32_t raw;

    if (hlha == NULL || hlha->hi2c == NULL || raw_code == NULL) {
        return HAL_ERROR;
    }

    status = HAL_I2C_Mem_Read(hlha->hi2c,
                              LHA7924_DevAddr8b(hlha),
                              LHA7924_REG_CONVERSION,
                              I2C_MEMADD_SIZE_8BIT,
                              buf,
                              3U,
                              LHA7924_I2C_TIMEOUT);
    if (status == HAL_OK) {
        raw = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | (uint32_t)buf[2];
        if ((raw & LHA7924_RAW_SIGN_BIT) != 0U) {
            raw |= LHA7924_RAW_SIGN_EXT_MASK;
        }
        *raw_code = (int32_t)raw;
    }
    return status;
}

/**
 * @brief  将 24 位原始码值转换为电压 (单位: V)
 */
float LHA7924_ConvertToVoltage(const LHA7924_HandleTypeDef *hlha, int32_t raw_code)
{
    float fs_v;

    if (hlha == NULL) {
        return 0.0f;
    }

    fs_v = LHA7924_GetFullScaleVoltage(hlha->pga);
    return ((float)raw_code) * (fs_v / LHA7924_FULL_SCALE_CODE);
}

/**
 * @brief  阻塞式单次采样并直接返回电压值 (单位: V)
 */
/* [已弃用] 见 LHA7924.h 中的声明注释：超时与 dr 脱钩、且超时后数据归属不
 * 可靠，请迁移到 LHA7924_ReadSingleShotVoltageIrq。保留仅为兼容旧调用点。 */
HAL_StatusTypeDef LHA7924_ReadSingleShotVoltage(LHA7924_HandleTypeDef *hlha,
                                              LHA7924_Mux_t mux,
                                              float *voltage_v,
                                              uint32_t timeout_ms)
{
    HAL_StatusTypeDef status;
    uint32_t tick_start;
    uint32_t min_timeout_ms;
    uint16_t cfg = 0U;
    int32_t raw = 0;

    if (hlha == NULL || voltage_v == NULL) {
        return HAL_ERROR;
    }
    if (LHA7924_ValidateMux(mux) != HAL_OK) {
        return HAL_ERROR;
    }

    /* 按当前 dr 抬高超时下限，不再允许外部传入一个比转换周期还短的超时值 */
    min_timeout_ms = LHA7924_GetConversionTimeoutMs(hlha->dr);
    if (timeout_ms < min_timeout_ms) {
        timeout_ms = min_timeout_ms;
    }

    cfg = LHA7924_BuildConfig(mux, hlha->pga, LHA7924_MODE_SINGLE, hlha->dr, true, hlha->rdy_enabled);
    status = LHA7924_WriteReg16(hlha, LHA7924_REG_CONFIG, cfg);
    if (status != HAL_OK) {
        return status;
    }

    hlha->mux  = mux;
    hlha->mode = LHA7924_MODE_SINGLE;

    tick_start = HAL_GetTick();
    for (;;) {
        status = LHA7924_ReadReg16(hlha, LHA7924_REG_CONFIG, &cfg);
        if (status != HAL_OK) {
            return status;
        }
        if ((cfg & LHA7924_CFG_OS_MASK) != 0U) {
            break;
        }
        if ((HAL_GetTick() - tick_start) >= timeout_ms) {
            return HAL_TIMEOUT;
        }
        HAL_Delay(1U);
    }

    status = LHA7924_ReadRaw(hlha, &raw);
    if (status == HAL_OK) {
        *voltage_v = LHA7924_ConvertToVoltage(hlha, raw);
    }
    return status;
}

/* ==================== ALERT/RDY 转换完成中断 ==================== */
static volatile uint8_t s_rdy_done = 0U;

void LHA7924_RdyNotifyFromISR(void)
{
    s_rdy_done = 1U;
}

/* 由引脚编号推导 EXTI 中断号 */
static IRQn_Type LHA7924_ExtiIRQn(uint16_t pin)
{
    uint32_t pos = 0U;
    while (((pin >> pos) & 1U) == 0U) {
        pos++;
    }
    if (pos <= 4U) {
        return (IRQn_Type)((int)EXTI0_IRQn + (int)pos);
    }
    if (pos <= 9U) {
        return EXTI9_5_IRQn;
    }
    return EXTI15_10_IRQn;
}

static void LHA7924_GpioClockEnable(GPIO_TypeDef *port)
{
    if (port == GPIOA)      { __HAL_RCC_GPIOA_CLK_ENABLE(); }
    else if (port == GPIOB) { __HAL_RCC_GPIOB_CLK_ENABLE(); }
    else if (port == GPIOC) { __HAL_RCC_GPIOC_CLK_ENABLE(); }
    else if (port == GPIOD) { __HAL_RCC_GPIOD_CLK_ENABLE(); }
    else if (port == GPIOE) { __HAL_RCC_GPIOE_CLK_ENABLE(); }
}

/**
 * @brief  使能 ALERT/RDY 转换完成中断 (手册 9.3.8)
 * @note   Hi_thresh MSB=1 + Lo_thresh MSB=0 切入 RDY 模式; 此后阈值寄存器被占用,
 *         比较器报警功能不可再用。COMP_POL 保持 0: 单次模式完成时引脚拉低。
 */
HAL_StatusTypeDef LHA7924_EnableRdyInterrupt(LHA7924_HandleTypeDef *hlha,
                                             GPIO_TypeDef *port, uint16_t pin)
{
    HAL_StatusTypeDef status;
    GPIO_InitTypeDef gpio = {0};

    if (hlha == NULL || hlha->hi2c == NULL || port == NULL || pin == 0U) {
        return HAL_ERROR;
    }

    status = LHA7924_WriteReg16(hlha, LHA7924_REG_HI_THRESH, 0xFFFFU);
    if (status != HAL_OK) {
        return status;
    }
    status = LHA7924_WriteReg16(hlha, LHA7924_REG_LO_THRESH, 0x0000U);
    if (status != HAL_OK) {
        return status;
    }

    hlha->rdy_port    = port;
    hlha->rdy_pin     = pin;
    hlha->rdy_enabled = true;

    LHA7924_GpioClockEnable(port);
    gpio.Pin  = pin;
    gpio.Mode = GPIO_MODE_IT_FALLING;
    gpio.Pull = GPIO_PULLUP;   /* 板上已有 R4 4.7k 外部上拉 (原理图核实), 此为冗余兜底 */
    HAL_GPIO_Init(port, &gpio);
    HAL_NVIC_SetPriority(LHA7924_ExtiIRQn(pin), 5U, 0U);
    HAL_NVIC_EnableIRQ(LHA7924_ExtiIRQn(pin));

    /* 立即按当前句柄配置重写一次 Config, 使 COMP_QUE=00 生效 */
    return LHA7924_SetConfig(hlha, hlha->mux, hlha->pga, hlha->mode, hlha->dr);
}

/**
 * @brief  单次采样 (RDY 中断版): 睡眠等下降沿, 唤醒后读结果
 * @note   中断里只置标志 (LHA7924_RdyNotifyFromISR), I2C 读取仍在线程上下文,
 *         不违反本驱动"不可在中断中调用"的约束。__WFI 会被 SysTick(1ms) 唤醒,
 *         超时判断粒度 1ms, 与轮询版一致。
 */
HAL_StatusTypeDef LHA7924_ReadSingleShotVoltageIrq(LHA7924_HandleTypeDef *hlha,
                                                   LHA7924_Mux_t mux,
                                                   float *voltage_v,
                                                   uint32_t timeout_ms)
{
    HAL_StatusTypeDef status;
    uint32_t tick_start;
    uint16_t cfg;
    int32_t raw = 0;

    if (hlha == NULL || voltage_v == NULL || !hlha->rdy_enabled) {
        return HAL_ERROR;
    }
    if (LHA7924_ValidateMux(mux) != HAL_OK) {
        return HAL_ERROR;
    }

    /* 中断只改变"如何判断转换完成"，超时判据仍需按 dr 抬高下限 */
    {
        uint32_t min_timeout_ms = LHA7924_GetConversionTimeoutMs(hlha->dr);
        if (timeout_ms < min_timeout_ms) {
            timeout_ms = min_timeout_ms;
        }
    }

    cfg = LHA7924_BuildConfig(mux, hlha->pga, LHA7924_MODE_SINGLE, hlha->dr,
                              true, true);
    /* 先清标志与 EXTI 挂起位, 再启动转换, 避免把上一次的下降沿当成本次完成 */
    s_rdy_done = 0U;
    __HAL_GPIO_EXTI_CLEAR_IT(hlha->rdy_pin);
    status = LHA7924_WriteReg16(hlha, LHA7924_REG_CONFIG, cfg);
    if (status != HAL_OK) {
        return status;
    }
    hlha->mux  = mux;
    hlha->mode = LHA7924_MODE_SINGLE;

    tick_start = HAL_GetTick();
    while (s_rdy_done == 0U) {
        if ((HAL_GetTick() - tick_start) >= timeout_ms) {
            return HAL_TIMEOUT;
        }
        __WFI();
    }

    status = LHA7924_ReadRaw(hlha, &raw);
    if (status == HAL_OK) {
        *voltage_v = LHA7924_ConvertToVoltage(hlha, raw);
    }
    return status;
}
