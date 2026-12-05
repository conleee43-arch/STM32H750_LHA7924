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
HAL_StatusTypeDef LHA7924_ReadSingleShotVoltage(LHA7924_HandleTypeDef *hlha,
                                              LHA7924_Mux_t mux,
                                              float *voltage_v,
                                              uint32_t timeout_ms)
{
    HAL_StatusTypeDef status;
    uint32_t tick_start;
    uint16_t cfg = 0U;
    int32_t raw = 0;

    if (hlha == NULL || voltage_v == NULL) {
        return HAL_ERROR;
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
