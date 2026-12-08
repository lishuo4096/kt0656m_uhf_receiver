/**
 * @file    i2c_driver.h
 * @brief   I2C 阻塞式读写驱动 (hi2c1 / hi2c2), 支持 8/16bit 寄存器地址
 *
 * @note    本驱动 100% 建立在 HAL 库轮询(阻塞)接口之上, 不使用 DMA、不使用中断:
 *            读寄存器 : HAL_I2C_Mem_Read
 *            写寄存器 : HAL_I2C_Mem_Write
 *            裸收发   : HAL_I2C_Master_Transmit / HAL_I2C_Master_Receive
 *            器件探测 : HAL_I2C_IsDeviceReady
 *          函数返回时传输已经结束(成功或失败), 没有"启动/查询/等待"三段式,
 *          也没有 I2C_IsBusy / I2C_WaitDone / I2C_Abort 这类异步原语。
 *          每次传输的超时统一为 I2C_DRV_TIMEOUT(ms)。
 *          - 设备地址一律 7-bit(内部 <<1), 寄存器地址支持 8bit/16bit
 *            (reg_size 传 I2C_REG_ADDR_8 / I2C_REG_ADDR_16);
 *          - 超时/卡死由 I2C_BusRecover() 复位外设状态机, 不会把外设留在 BUSY。
 *
 * 用法示例:
 *      // 读一个 16bit 寄存器(KT0656M 即此用法)
 *      uint16_t v = I2C_ReadReg16(&hi2c2, 0x31, 0x0A, NULL);
 *
 *      // 连读 6 字节
 *      uint8_t buf[6];
 *      (void)I2C_ReadReg(&hi2c1, 0x39, 0x3B, I2C_REG_ADDR_16, buf, 6U);
 *
 *      // 写 1 字节寄存器
 *      (void)I2C_WriteReg8(&hi2c1, 0x39, 0x12, 0x5A);
 */
#ifndef __I2C_DRIVER_H
#define __I2C_DRIVER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 单次传输默认超时(ms): 400kHz 下 16 字节约 0.5ms, 留足从机时钟拉伸余量 */
#ifndef I2C_DRV_TIMEOUT
#define I2C_DRV_TIMEOUT     3U
#endif

/* 寄存器地址宽度(与 HAL 宏取值一致, 单独命名便于阅读) */
#define I2C_REG_ADDR_8      I2C_MEMADD_SIZE_8BIT      /* 0x0100 */
#define I2C_REG_ADDR_16     I2C_MEMADD_SIZE_16BIT     /* 0x0200 */

/* 返回码 */
#define I2C_OK              0       /* 成功 */
#define I2C_ERR            (-1)     /* 总线错误(NACK/仲裁丢失/位错误等) */
#define I2C_TIMEOUT        (-2)     /* 超时(从机无响应/总线锁死) */
#define I2C_ERR_PARAM      (-3)     /* 参数非法 */

/* ==================== 寄存器读写(阻塞) ==================== */
int8_t I2C_ReadReg (I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                    uint16_t reg_size, uint8_t *buf, uint16_t len);
int8_t I2C_WriteReg(I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                    uint16_t reg_size, const uint8_t *buf, uint16_t len);

/* ==================== 无寄存器地址的裸收发(阻塞) ==================== */
int8_t I2C_Send(I2C_HandleTypeDef *h, uint8_t dev7,
                const uint8_t *buf, uint16_t len);
int8_t I2C_Recv(I2C_HandleTypeDef *h, uint8_t dev7,
                uint8_t *buf, uint16_t len);

/* ==================== 便捷层: 单/双字节寄存器 ==================== */
uint8_t  I2C_ReadReg8 (I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                       int8_t *err);              /* 读 1 字节寄存器 */
uint16_t I2C_ReadReg16(I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                       int8_t *err);              /* 读 2 字节(高字节在前) */
int8_t  I2C_WriteReg8 (I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                       uint8_t val);
int8_t  I2C_WriteReg16(I2C_HandleTypeDef *h, uint8_t dev7, uint16_t reg,
                       uint16_t val);             /* 写 2 字节(高字节在前) */
uint8_t I2C_Probe(I2C_HandleTypeDef *h, uint8_t dev7);   /* 1=设备在位 */

/* ==================== 异常恢复 ==================== */
/* 复位外设状态机 + 重新使能; 传输超时(I2C_TIMEOUT)后驱动已自动调用,
 * 需要手工救总线时也可直接调用。纯寄存器操作, 不涉及 DMA/中断。 */
void I2C_BusRecover(I2C_HandleTypeDef *h);

#ifdef __cplusplus
}
#endif

#endif /* __I2C_DRIVER_H */
