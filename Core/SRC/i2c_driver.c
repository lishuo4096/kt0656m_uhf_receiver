/**
 * @file    i2c_driver.c
 * @brief   I2C 阻塞式读写驱动实现 (对应 i2c_driver.h)
 * @note    全部基于 HAL 库轮询(阻塞)接口, 不使用 DMA、不使用 I2C 中断:
 *            - 寄存器读写 : HAL_I2C_Mem_Read / HAL_I2C_Mem_Write
 *            - 裸数据收发 : HAL_I2C_Master_Transmit / HAL_I2C_Master_Receive
 *            - 器件探测   : HAL_I2C_IsDeviceReady
 *          dev7 均为 7-bit 地址, 调用方无需移位。
 *          超时(HAL_TIMEOUT)或状态机卡住(HAL_BUSY)后调用 I2C_BusRecover()
 *          复位外设状态机, 保证下一笔传输能重新开始(接收机主循环不能卡死)。
 *          依赖 i2c.c 的 MspInit 只做三件事: 外设时钟、GPIO 复用开漏、外设复位;
 *          不再需要任何 DMA 通道与 NVIC 配置。
 */
#include "main.h"
#include "i2c_driver.h"

/* HAL 返回码 -> 驱动返回码; 超时单独区分, 其余统一归为总线错误 */
static int8_t I2C_StatusToCode(HAL_StatusTypeDef st)
{
    if (st == HAL_OK) {
        return I2C_OK;
    }
    return (st == HAL_TIMEOUT) ? I2C_TIMEOUT : I2C_ERR;
}

/* 超时/卡死后的兜底恢复: 关外设 -> 复位 HAL 状态机 -> 重新使能。
 * 纯寄存器操作(HAL 宏), 不涉及 DMA 与中断, 调用后下一笔传输可立即重新开始。 */
void I2C_BusRecover(I2C_HandleTypeDef *h)
{
    if (h == 0) {
        return;
    }
    __HAL_I2C_DISABLE(h);
    h->State         = HAL_I2C_STATE_READY;
    h->Mode          = HAL_I2C_MODE_NONE;
    h->ErrorCode     = HAL_I2C_ERROR_NONE;
    h->PreviousState = HAL_I2C_STATE_READY;
    __HAL_UNLOCK(h);
    __HAL_I2C_ENABLE(h);
}

/* 统一收尾: 超时/忙才恢复(NACK 等错误 HAL 已自行回到 READY, 无需干预) */
static int8_t I2C_Finish(I2C_HandleTypeDef *h, HAL_StatusTypeDef st)
{
    if ((st == HAL_TIMEOUT) || (st == HAL_BUSY)) {
        I2C_BusRecover(h);
    }
    return I2C_StatusToCode(st);
}

/* ==================== 底层: 寄存器读写(阻塞) ==================== */
int8_t I2C_ReadReg(I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                   uint16_t reg_size, uint8_t *buf, uint16_t len)
{
    if ((h == 0) || (buf == 0) || (len == 0U)) {
        return I2C_ERR_PARAM;
    }
    return I2C_Finish(h,
                      HAL_I2C_Mem_Read(h, (uint16_t)((uint16_t)dev7 << 1), reg,
                                       reg_size, buf, len, I2C_DRV_TIMEOUT));
}

int8_t I2C_WriteReg(I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                    uint16_t reg_size, const uint8_t *buf, uint16_t len)
{
    if ((h == 0) || (buf == 0) || (len == 0U)) {
        return I2C_ERR_PARAM;
    }
    /* HAL 原型无 const, 但发送方向只读缓冲, 去 const 安全 */
    return I2C_Finish(h,
                      HAL_I2C_Mem_Write(h, (uint16_t)((uint16_t)dev7 << 1), reg,
                                        reg_size, (uint8_t *)buf, len,
                                        I2C_DRV_TIMEOUT));
}

/* ==================== 底层: 无寄存器地址的裸收发(阻塞) ==================== */
int8_t I2C_Send(I2C_HandleTypeDef *h, uint8_t dev7,
                const uint8_t *buf, uint16_t len)
{
    if ((h == 0) || (buf == 0) || (len == 0U)) {
        return I2C_ERR_PARAM;
    }
    return I2C_Finish(h,
                      HAL_I2C_Master_Transmit(h, (uint16_t)((uint16_t)dev7 << 1),
                                              (uint8_t *)buf, len,
                                              I2C_DRV_TIMEOUT));
}

int8_t I2C_Recv(I2C_HandleTypeDef *h, uint8_t dev7,
                uint8_t *buf, uint16_t len)
{
    if ((h == 0) || (buf == 0) || (len == 0U)) {
        return I2C_ERR_PARAM;
    }
    return I2C_Finish(h,
                      HAL_I2C_Master_Receive(h, (uint16_t)((uint16_t)dev7 << 1),
                                             buf, len, I2C_DRV_TIMEOUT));
}

/* ==================== 便捷层: 单/双字节寄存器 ==================== */
uint8_t I2C_ReadReg8(I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                     int8_t *err)
{
    uint8_t val = 0xFFU;
    int8_t  r = I2C_ReadReg(h, dev7, reg, I2C_REG_ADDR_8, &val, 1U);

    if (err != 0) {
        *err = r;
    }
    return (r == I2C_OK) ? val : 0xFFU;
}

uint16_t I2C_ReadReg16(I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                       int8_t *err)
{
    uint8_t tmp[2] = {0xFFU, 0xFFU};
    int8_t  r = I2C_ReadReg(h, dev7, reg, I2C_REG_ADDR_8, tmp, 2U);

    if (err != 0) {
        *err = r;
    }
    /* 多数 I2C 器件 16bit 寄存器高字节在前; 特殊器件请改这里或用数组接口 */
    return (r == I2C_OK) ? (uint16_t)(((uint16_t)tmp[0] << 8) | tmp[1]) : 0xFFFFU;
}

int8_t I2C_WriteReg8(I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                     uint8_t val)
{
    return I2C_WriteReg(h, dev7, reg, I2C_REG_ADDR_8, &val, 1U);
}

int8_t I2C_WriteReg16(I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                      uint16_t val)
{
    uint8_t tmp[2];

    tmp[0] = (uint8_t)(val >> 8);
    tmp[1] = (uint8_t)(val & 0xFFU);
    return I2C_WriteReg(h, dev7, reg, I2C_REG_ADDR_8, tmp, 2U);
}

uint8_t I2C_Probe(I2C_HandleTypeDef *h, uint8_t dev7)
{
    HAL_StatusTypeDef st;

    if (h == 0) {
        return 0U;
    }
    st = HAL_I2C_IsDeviceReady(h, (uint16_t)((uint16_t)dev7 << 1), 2U,
                               I2C_DRV_TIMEOUT);
    if ((st == HAL_TIMEOUT) || (st == HAL_BUSY)) {
        I2C_BusRecover(h);
    }
    return (st == HAL_OK) ? 1U : 0U;
}
