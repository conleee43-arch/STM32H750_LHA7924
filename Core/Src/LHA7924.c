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
                                    bool start_single)
{
    uint16_t cfg = LHA7924_CFG_COMP_DISABLE;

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

    cfg = LHA7924_BuildConfig(mux, pga, mode, dr, false);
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

    cfg = LHA7924_BuildConfig(mux, hlha->pga, LHA7924_MODE_SINGLE, hlha->dr, true);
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
