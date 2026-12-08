/**
 * @file    kt0656m_driver.c
 * @brief   KT0656M 无线麦克风接收机 初始化/配置驱动 (昆腾微电子)
 *
 * @note    移植自厂商 SDK `KT0656M_demoboard/KT_WirelessMicRxdrv.c` V1.15, 按本项目风格重写:
 *            KT_Bus_Write/Read         -> KT_Write/KT_Read(16bit寄存器地址，短时轮询+超时)
 *            KT_WirelessMicRx_PreInit  -> KT0656M_PreInit
 *            KT_WirelessMicRx_Init     -> KT0656M_Init
 *            KT_WirelessMicRx_Volume   -> KT0656M_SetVolume / KT0656M_SetMute
 *            KT_WirelessMicRx_Tune     -> KT0656M_Tune
 *            KT_WirelessMicRx_FastTune -> KT0656M_FastTune
 *            KT_WirelessMicRx_SAIInit  -> KT0656M_SaiInit / KT0656M_SaiInitDefault
 *            Pll_Band_Cali / PLL_Reset -> KT_PllBandCali / KT_PllReset (static)
 *            GetAF/GetRSSI/GetFastRSSI/GetSNR/Automute/CheckPilot/CheckAUXCH/
 *            BatteryMeter_Read         -> KT0656M_GetXxx / KT0656M_CheckAuxCh
 *            rfIntCtl/pilotMuteRefresh/snrMuteRefresh/Patch -> KT0656M_Patch
 *            KT_WirelessMicRx_SetMaxRfGain -> KT0656M_SetMaxRfGain
 *          未移植(本项目不用): EQ / ECHO / 激励器 / Line-In(仅 KT0655M)
 *            / 天线分集主从选择(单天线) / 双晶振自动选择(caclXtal/oldCaclXtal, 本板仅一颗 24.576MHz)
 *
 *          与厂商代码的两处差异(都是"不死等"):
 *            1) 所有 while(状态位) 等待都带超时, 超时返回 KT0656M_ERR_TIMEOUT;
 *            2) KT_PllBandCali 等 I_VCOCNT_RDY 失败时放弃带校准直接返回(厂商会永久阻塞)。
 */
#include "main.h"
#include "i2c.h"
#include "i2c_driver.h"
#include "kt0656m_driver.h"
#include "kt_async.h"

/* ============================================================================
 * 内部常量(只服务上电/tune/PLL 校准, 取值与厂商一致, 改前请对照手册)
 * ==========================================================================*/
#define KT0656M_INIT_FAIL_TH        3U     /* PreInit 重试次数(厂商 INIT_FAIL_TH) */
#define KT0656M_POWER_ON_TO_MS      200U   /* 等 power_on_finish */
#define KT0656M_PLL_LOCK_TO_MS      500U   /* 等 PLL done; FAQ #19: Tune 最慢 250ms, 取 500ms 余量 */
#define KT0656M_PLL_LOCK_FAST_MS     30U
#define KT0656M_CAL_SCAN_TO_MS      200U   /* 等 LOBAND_CALI_SCAN 自清 */
#define KT0656M_VCOCNT_TO_MS        50U    /* 等 I_VCOCNT_RDY */
#define KT0656M_VCO_BAND_SEL_MAX    255U   /* KT_PllBandCali 扫描上界(厂商 CLh) */
#define KT0656M_VCO_BAND_SCAN_MAX   256U   /* KT_PllBandCali 循环兜底次数(防死循环) */
#define KT0656M_RF_GAIN_BASE_DB     42U    /* SetMaxRfGain: 档位基准增益(dB) */
#define KT0656M_RF_GAIN_STEP_DB     4U     /* SetMaxRfGain: 每档 4dB */
#define KT0656M_SNR_MUTE_LOWTH      0x78U  /* 厂商 AUTOMUTE_SNR_LOWTH */
#define KT0656M_SNR_MUTE_HIGHTH     0x80U  /* 厂商 AUTOMUTE_SNR_HIGHTH */
#define KT0656M_FAST_RSSI_MUTE_TH   0x89U  /* 厂商 fast_rssi_mute_th */
#define KT0656M_FIXED_LO_CUR        0xCFU  /* 0x0D: 6mA 偏置 */
#define KT0656M_FIXED_SW_CFG7       0x90U  /* 0x109: pll noise +3dB, KVCO coarse aim=120MHz/V */
#define KT0656M_FIXED_SW_CFG9       0x60U  /* 0x10B: 固定值 */
#define KT0656M_FIXED_BPSK_CFG2     0x22U  /* 0x245: 连续正确/错误包数门限 */
#define KT0656M_VAL_VTR_0P4V        0x40U  /* 0x1F: VTR 门限 0.4V */
#define KT0656M_AFC_CFG0_FIXED_BIT0 0x01U  /* 0x217 bit0 固定为 1 */
#define KT0656M_AFC_CFG1_EN_VAL     0x02U  /* 0x218: afc_en=1, AFC_FROZEN=0 */
#define KT0656M_DE_EXP_TC_1         0x10U  /* 0x256: comp_tc=1(厂商 V1.5 起) */

/* --- 位掩码(名称取自厂商注释) --- */
#define KT0656M_MSK_VCOCNT_WIN      0x38U  /* 0x61 5:3 O_VCOCNT_WIN */
#define KT0656M_VAL_VCOCNT_WIN_5    0x28U  /* 取 5 */
#define KT0656M_MSK_VCOCNT_START    0x40U  /* 0x61 bit6 S_VCOCNT_START */
#define KT0656M_MSK_LOMC_SEL        0x02U  /* 0x61 bit1 S_LOMC_SEL */
#define KT0656M_MSK_LO_MMD_MC       0x3FU  /* 0x1A 5:0 O_LO_MMD_MC */
#define KT0656M_VAL_LO_MMD_MC_32    0x20U  /* 取 32 */
#define KT0656M_MSK_VCOCNT_RST      0x20U  /* 0x42 bit5 C_VCOCNT_RST */
#define KT0656M_MSK_DSP_RST         0x04U  /* 0x42 bit2 S/C_DSP_RST */
#define KT0656M_MSK_PLL_SDM_RST     0x10U  /* 0x42 bit4 S/C_PLL_SDM_RST */
#define KT0656M_MSK_LO_DIV128_EN    0x80U  /* 0x16 bit7 S_LO_DIV128_EN */
#define KT0656M_MSK_LO_KVCO_CALI_EN 0x40U  /* 0x16 bit6 S_LO_KVCO_CALI_EN */
#define KT0656M_MSK_BAND_CALI_EN    0x40U  /* 0x1C bit6 S_LO_VCO_BAND_CALI_EN */
#define KT0656M_MSK_LO_LOCK_DET_PD  0x80U  /* 0x30 bit7 LO_LOCK_DET_PD */
#define KT0656M_MSK_PLL_RESET_EN    0x08U  /* 0x133 bit3 I_PLL_RESET_EN */
#define KT0656M_MSK_DLL_RST_EN      0x40U  /* 0x133 bit6 dll_rst_en */
#define KT0656M_MSK_VCO_RDY         0x40U  /* 0x5C bit6 */
#define KT0656M_MSK_VCOCNT_RDY      0x80U  /* 0x64 bit7 I_VCOCNT_RDY */
#define KT0656M_MSK_KVCO_VREF_SEL   0x07U  /* 0x16/0x18 2:0 */
#define KT0656M_MSK_VTR_0P4V        0x60U  /* 0x1F 6:5 */
#define KT0656M_MSK_VTR_TH0_SEL     0x80U  /* 0x10 bit7 REF_VTR_VTH_SEL */
/* SAI 从设备解锁配置寄存器 0x4D(见厂商 SAIInit 从机分支) */
#define KT0656M_MSK_SAI_SLV_UNLOCK_CFG   0x01U  /* bit0 = 1: 自动估算/快速模式/phase=0/unlock_tw=0 */
#define KT0656M_MSK_SAI_SLV_UNLOCK_RDY   0x80U  /* bit7 unlock_tw_cfg_rdy = 1 */
#define KT0656M_MSK_RFAMP_INT_EN    0x40U  /* 0x53 bit6 RFAMP_INT_EN */
#define KT0656M_MSK_RF_GAIN         0x7FU  /* 0x5B 6:0 RF_GAIN */
#define KT0656M_MSK_SW_CFG2_GAINSEL 0x03U  /* 0x102 1:0 最大 RF 增益档 */
#define KT0656M_MSK_PKG_SYNC_INT    0x10U  /* 0x57 bit4 pkg_sync 中断(写 1 清除) */
#define KT0656M_MSK_ANTDIV_SW_FSM   0x08U  /* 0x10E bit3 软分集状态机 */
#define KT0656M_MSK_AUDIO_SEL       0x30U  /* 0x21C 5:4 AUDIO_SEL */
#define KT0656M_MSK_SOFT_AFC_MUTE   0x08U  /* 0x87 bit3 */
#define KT0656M_MSK_SOFT_PILOT_MUTE 0x04U  /* 0x87 bit2 */
#define KT0656M_MSK_SOFT_SNR_MUTE   0x02U  /* 0x87 bit1 */
#define KT0656M_MSK_CALI_SCAN_EN    0x10U  /* 0x108 bit4 LOBAND_CALI_SCAN_EN */
#define KT0656M_MSK_INCREMENTAL_SNR 0x20U  /* 0x100 bit5 automute_snr_en */
#define KT0656M_MSK_PILOT_EN        0x80U  /* 0x100 bit7 导频检测使能 */
#define KT0656M_MSK_PKG_SYNC_STA    0x40U  /* 0x209 bit6 同步码状态 */
#define KT0656M_MSK_ABS(x)          (((x) < 0) ? (-(x)) : (x))

/* ============================================================================
 * 本板器件实例(U2 = hi2c2/0x31/right, U3 = hi2c1/0x31/left)
 * ==========================================================================*/
KT0656M_Dev g_kt1 = {
    .hi2c            = &hi2c2,
    .addr7           = KT0656M_I2C_ADDR1,
    .i2s_master      = KT0656M_CFG_DEV1_I2S_MASTER,
    .vol_before_mute = KT0656M_CFG_VOLUME_DEFAULT,
};

KT0656M_Dev g_kt2 = {
    .hi2c            = &hi2c1,
    .addr7           = KT0656M_I2C_ADDR2,
    .i2s_master      = KT0656M_CFG_DEV2_I2S_MASTER,
    .vol_before_mute = KT0656M_CFG_VOLUME_DEFAULT,
};

/* 最近一次内部寄存器访问的错误码(KT0656M_ERR_*), 供状态位等待函数判定用 */
static int8_t s_kt_err = KT0656M_OK;

/**
 * @brief 该器件是否被本版固件屏蔽(KT0656M_CFG_DEV2_DISABLED)
 * @note  屏蔽点是**最底层的两个 I2C 原语**, 所以 KT2 的探测/初始化/改频/读状态/AUX
 *        全部会在这里瞬间返回, 一行都不用去改上层调用链。
 */
static uint8_t KT_DevDisabled(const KT0656M_Dev *dev)
{
#if (KT0656M_CFG_DEV2_DISABLED != 0U)
    if (dev == &g_kt2) {
        return 1U;
    }
#else
    (void)dev;
#endif
    return 0U;
}

/**
 * @brief 读1字节；失败返回0并记录错误；对外应用使用KT_ReadChecked。
 */
static uint8_t KT_Read(const KT0656M_Dev *dev, uint16_t reg)
{
    uint8_t val = 0U;

    if (dev == 0) {
        s_kt_err = KT0656M_ERR_PARAM;
        return 0xFFU;
    }
    if (KT_DevDisabled(dev) != 0U) {
        ((KT0656M_Dev *)dev)->io_errors++;
        ((KT0656M_Dev *)dev)->last_error = KT0656M_ERR_IO;
        s_kt_err = KT0656M_ERR_IO;
        return 0U;
    }
    if (I2C_ReadReg(dev->hi2c, dev->addr7, reg, I2C_REG_ADDR_16, &val, 1U) != I2C_OK) {
        ((KT0656M_Dev *)dev)->io_errors++;
        ((KT0656M_Dev *)dev)->last_error = KT0656M_ERR_IO;
        s_kt_err = KT0656M_ERR_IO;
        return 0U;
    }
    s_kt_err = KT0656M_OK;
    return val;
}

/**
 * @brief 写 1 字节(内部用)
 */
static int8_t KT_Write(const KT0656M_Dev *dev, uint16_t reg, uint8_t val)
{
    if ((dev == 0) || (dev->hi2c == 0)) {
        return KT0656M_ERR_PARAM;
    }
    if (KT_DevDisabled(dev) != 0U) {
        return KT0656M_ERR_IO;
    }
    if (I2C_WriteReg(dev->hi2c, dev->addr7, reg, I2C_REG_ADDR_16, &val, 1U) != I2C_OK) {
        ((KT0656M_Dev *)dev)->io_errors++;
        ((KT0656M_Dev *)dev)->last_error = KT0656M_ERR_IO;
        return KT0656M_ERR_IO;
    }
    return KT0656M_OK;
}

/**
 * @brief 读-改-写(内部用): reg = (reg & ~msk) | (val & msk)
 */
static int8_t KT_Update(const KT0656M_Dev *dev, uint16_t reg, uint8_t msk, uint8_t val)
{
    uint8_t regx = KT_Read(dev, reg);

    if (s_kt_err != KT0656M_OK) {
        return KT0656M_ERR_IO;
    }
    return KT_Write(dev, reg, (uint8_t)((regx & (uint8_t)(~msk)) | (val & msk)));
}

/* ==================== Legacy value-only access; prefer KT_ReadChecked ==================== */
uint8_t KT0656M_RegRead(const KT0656M_Dev *dev, uint16_t reg)
{
    return KT_Read(dev, reg);
}

int8_t KT0656M_RegWrite(KT0656M_Dev *dev, uint16_t reg, uint8_t val)
{
    return KT_Write(dev, reg, val);
}

int8_t KT0656M_RegUpdate(KT0656M_Dev *dev, uint16_t reg, uint8_t msk, uint8_t val)
{
    return KT_Update(dev, reg, msk, val);
}

/* ==================== 状态位等待(带超时, 厂商代码在这里是死等) ==================== */
/**
 * @brief 等待 reg 的 msk 位全部为 1
 * @return 1 = 已置位; 0 = 超时或 I2C 出错
 */
static uint8_t KT_WaitBitSet(const KT0656M_Dev *dev, uint16_t reg, uint8_t msk, uint32_t timeout_ms)
{
    uint8_t regx;

    while (timeout_ms > 0U) {
        regx = KT_Read(dev, reg);
        if ((s_kt_err == KT0656M_OK) && ((regx & msk) == msk)) {
            return 1U;
        }
        HAL_Delay(1U);
        timeout_ms--;
    }
    return 0U;
}

/**
 * @brief 等待 reg 的 msk 位全部为 0
 * @return 1 = 已清零; 0 = 超时或 I2C 出错
 */
static uint8_t KT_WaitBitClear(const KT0656M_Dev *dev, uint16_t reg, uint8_t msk, uint32_t timeout_ms)
{
    uint8_t regx;

    while (timeout_ms > 0U) {
        regx = KT_Read(dev, reg);
        if ((s_kt_err == KT0656M_OK) && ((regx & msk) == 0U)) {
            return 1U;
        }
        HAL_Delay(1U);
        timeout_ms--;
    }
    return 0U;
}

/* ============================================================================
 * 初始化
 * ==========================================================================*/
/**
 * @brief 触发一次 LOBAND_CALI_SCAN 并等其自清(为 FastTune 准备带校准表)
 */
static int8_t KT_LobandScan(const KT0656M_Dev *dev)
{
    (void)KT_Update(dev, KT0656M_REG_SW_CFG8, KT0656M_MSK_CALI_SCAN_EN, KT0656M_MSK_CALI_SCAN_EN);
    if (KT_WaitBitClear(dev, KT0656M_REG_SW_CFG8, KT0656M_MSK_CALI_SCAN_EN,
                        KT0656M_CAL_SCAN_TO_MS) == 0U) {
        return KT0656M_ERR_TIMEOUT;
    }
    return KT0656M_OK;
}

uint8_t KT0656M_PreInit(KT0656M_Dev *dev)
{
    uint8_t i;
    uint8_t manuf;

    if ((dev == 0) || (dev->hi2c == 0)) {
        return 0U;
    }
    dev->online  = 0U;
    dev->version = 0U;

    for (i = 0U; i < KT0656M_INIT_FAIL_TH; i++) {
        manuf = KT_Read(dev, KT0656M_REG_MANUFACTURER_ID0);   /* CHIP_ID<15:8> = 0x4B */
        if ((manuf == 0x4BU) && (KT_Read(dev, KT0656M_REG_MANUFACTURER_ID1) == 0x54U) && (s_kt_err == KT0656M_OK)) {
            (void)KT_Update(dev, KT0656M_REG_ANA_CFG38, KT0656M_ANA_CFG38_DCDC_EN_MSK,
                            (uint8_t)(KT0656M_CFG_DCDC_EN << KT0656M_ANA_CFG38_DCDC_EN_POS));
            /* 上电先静音, Init + Tune 完成后再给音量 */
            (void)KT0656M_SetVolume(dev, KT0656M_VOL_MIN);
            dev->online = 1U;
            return 1U;
        }
        HAL_Delay(1U);
    }
    return 0U;
}

uint8_t KT0656M_Init(KT0656M_Dev *dev)
{
    uint8_t regx;
    uint32_t errors = dev ? dev->io_errors : 0U;

    if ((dev == 0) || (dev->online == 0U)) {
        return 0U;
    }

    /* 1. 等芯片内部上电完成(0x7F bit0) */
    if (KT_WaitBitSet(dev, KT0656M_REG_POWER_STA_CTRL1, KT0656M_POWER_STA_FINISH_MSK,
                      KT0656M_POWER_ON_TO_MS) == 0U) {
        return 0U;
    }

    /* 2. 固件版本判定(A: 0x10, B: 0x11) —— 多处行为按版本分叉 */
    regx = KT_Read(dev, KT0656M_REG_FIRMWARE_VER);
    if ((regx != KT0656M_VER_A) && (regx != KT0656M_VER_B)) {
        return 0U;
    }
    dev->version = regx;

    /* 3. 晶振配置: 0x12 bit7 选 XI/XO1 间的晶体(本板单 24.576M 接 XO1);
          0x108 bit7/6 标注两颗晶体各自的频率 */
    (void)KT_Update(dev, KT0656M_REG_ANA_CFG, KT0656M_ANA_CFG_XTAL_SEL_MSK,
                    (uint8_t)(KT0656M_CFG_XTAL_SEL << KT0656M_ANA_CFG_XTAL_SEL_POS));

    regx = KT_Read(dev, KT0656M_REG_SW_CFG8);
    (void)KT_Write(dev, KT0656M_REG_SW_CFG8,
                   (uint8_t)((regx & 0x1FU) |
                             (uint8_t)(KT0656M_CFG_XTAL1_24P576M << 7) |
                             (uint8_t)(KT0656M_CFG_XTAL2_24P576M << 6) |
                             (uint8_t)(KT0656M_CFG_HLSI_INV << 5)));

    /* 4. VTR 门限 0.4V(0x1F 6:5) */
    regx = KT_Read(dev, KT0656M_REG_VTR_TH1);
    (void)KT_Write(dev, KT0656M_REG_VTR_TH1, (uint8_t)((regx & 0x1FU) | KT0656M_VAL_VTR_0P4V));

    /* 5. LO 偏置 6mA(0x0D) + PLL 噪声/KVCO coarse aim(0x109) */
    (void)KT_Write(dev, KT0656M_REG_LO_CUR, KT0656M_FIXED_LO_CUR);
    (void)KT_Write(dev, KT0656M_REG_SW_CFG7, KT0656M_FIXED_SW_CFG7);

    /* 6. 自动静音: fast RSSI + SNR 双门限(0x81/0x82/0x79/0x7A) */
    if (KT0656M_CFG_AUTOMUTE_EN != 0U) {
        (void)KT_Write(dev, KT0656M_REG_FAST_RSSI_TH, KT0656M_FAST_RSSI_MUTE_TH);

        regx = KT_Read(dev, KT0656M_REG_AUTOMUTE_CFG1);
        (void)KT_Write(dev, KT0656M_REG_AUTOMUTE_CFG1,
                       (uint8_t)((regx & 0x8FU) |
                                 ((KT0656M_CFG_FAST_RSSI_MUTE_EN << 6) & 0x40U) |
                                 ((KT0656M_CFG_FAST_RSSI_PD_EN << 5) & 0x20U) |
                                 ((KT0656M_CFG_SUPER_RSSI_MUTE_EN << 4) & 0x10U)));

        (void)KT_Write(dev, KT0656M_REG_AUTOMUTE_SNR_LOW, KT0656M_SNR_MUTE_LOWTH);
        (void)KT_Write(dev, KT0656M_REG_AUTOMUTE_SNR_HIGH, KT0656M_SNR_MUTE_HIGHTH);

        /* NBW=1(宽带解调, 配 0x200 的 adjust_gain) */
        regx = KT_Read(dev, KT0656M_REG_TOP_CFG1);
        (void)KT_Write(dev, KT0656M_REG_TOP_CFG1, (uint8_t)(regx | KT0656M_TOP_CFG1_NBW_MSK));

        /* automute_snr_en=1 */
        (void)KT_Update(dev, KT0656M_REG_SW_CFG0, KT0656M_SW_CFG0_SNR_MUTE_EN_MSK,
                        KT0656M_SW_CFG0_SNR_MUTE_EN_MSK);

        /* 无导频自动静音(0x100 bit7) */
        (void)KT_Update(dev, KT0656M_REG_SW_CFG0, KT0656M_SW_CFG0_PILOT_MUTE_EN_MSK,
                        (uint8_t)(KT0656M_CFG_PILOT_MUTE_EN << KT0656M_SW_CFG0_PILOT_MUTE_EN_POS));

        /* DC_NOTCH_MUTE_EN=1: 自动静音时同时静音 DC notch 输出 */
        regx = KT_Read(dev, KT0656M_REG_AUTOMUTE_CFG0);
        (void)KT_Write(dev, KT0656M_REG_AUTOMUTE_CFG0, (uint8_t)(regx & 0xF1U));
    } else {
        /* DC_NOTCH_MUTE_EN=0 */
        regx = KT_Read(dev, KT0656M_REG_AUTOMUTE_CFG0);
        (void)KT_Write(dev, KT0656M_REG_AUTOMUTE_CFG0, (uint8_t)(regx & 0xF0U));
    }

    /* 7. 啸叫抑制(anti-howling, 0x26F~0x272) */
    if (KT0656M_CFG_SQUEAL_EN != 0U) {
        regx = KT_Read(dev, KT0656M_REG_SQUEAL_CFG0);
        (void)KT_Write(dev, KT0656M_REG_SQUEAL_CFG0,
                       (uint8_t)((regx & 0xC0U) |
                                 ((KT0656M_CFG_SQUEAL_ELIM_EN << 5) & 0x20U) |
                                 ((KT0656M_CFG_SQUEAL_DET_EN << 3) & 0x08U) |
                                 ((KT0656M_CFG_SQUEAL_FNOTCH_TH << 2) & 0x04U) |
                                 (KT0656M_CFG_SQUEAL_N_OCTAVE & 0x03U)));
        (void)KT_Write(dev, KT0656M_REG_SQUEAL_CFG1,
                       (uint8_t)(((KT0656M_CFG_SQUEAL_FFT_R_TH << 4) & 0xF0U) |
                                 (KT0656M_CFG_SQUEAL_FRAME_NUM & 0x0FU)));
        (void)KT_Write(dev, KT0656M_REG_SQUEAL_CFG2,
                       (uint8_t)(((KT0656M_CFG_SQUEAL_PMAX_HI << 4) & 0xF0U) |
                                 (KT0656M_CFG_SQUEAL_PMAX_LO & 0x0FU)));
        (void)KT_Write(dev, KT0656M_REG_SQUEAL_CFG3,
                       (uint8_t)(((KT0656M_CFG_SQUEAL_FDIFF_HI << 4) & 0xF0U) |
                                 (KT0656M_CFG_SQUEAL_FDIFF_LO & 0x0FU)));
    }

    /* 8. 辅助数字信道(BPSK/AUXDATA): 对码/握手数据通道 */
    regx = KT_Read(dev, KT0656M_REG_BPSK_CFG0);
    (void)KT_Write(dev, KT0656M_REG_BPSK_CFG0,
                   (uint8_t)((regx & 0x3FU) |
                             ((KT0656M_CFG_AUXDATA_EN << 7) & 0x80U) |
                             ((KT0656M_CFG_BPSK_NEW_MODE << 6) & 0x40U)));
    regx = KT_Read(dev, KT0656M_REG_BPSK_CFG1);
    (void)KT_Write(dev, KT0656M_REG_BPSK_CFG1,
                   (uint8_t)((regx & 0x88U) |
                             ((KT0656M_CFG_AUX_CARRY_NUM << 4) & 0x70U) |
                             (KT0656M_CFG_CARRY_NUM_TH & 0x0FU)));
    (void)KT_Write(dev, KT0656M_REG_BPSK_CFG2, KT0656M_FIXED_BPSK_CFG2);

    /* 9. 解调增益补偿(最大频偏 50kHz 档) + AFC */
    (void)KT_Update(dev, KT0656M_REG_TOP_CFG0, KT0656M_TOP_CFG0_ADJUST_GAIN_MSK,
                    (uint8_t)(KT0656M_CFG_ADJUST_GAIN << KT0656M_TOP_CFG0_ADJUST_GAIN_POS));

    /* AFC 自动控制: A 版本必须关(内部 FSM 会把 AFC 写坏), B 版本开 */
    (void)KT_Update(dev, KT0656M_REG_SW_CFG14, KT0656M_SW_CFG14_AFC_CTRL_EN_MSK,
                    (uint8_t)(((dev->version == KT0656M_VER_A) || (KT0656M_CFG_AFC_EN_AUTO == 0U)) ?
                              0U : KT0656M_SW_CFG14_AFC_CTRL_EN_MSK));

    /* 解除软 AFC 静音 + AFC 跟踪范围/使能 */
    (void)KT_Update(dev, KT0656M_REG_SOFT_MUTE, KT0656M_MSK_SOFT_AFC_MUTE, 0U);
    (void)KT_Update(dev, KT0656M_REG_AFC_CFG0, KT0656M_AFC_RNG_MSK,
                    (uint8_t)(KT0656M_CFG_AFC_RNG << KT0656M_AFC_RNG_POS));
    (void)KT_Update(dev, KT0656M_REG_AFC_CFG0, KT0656M_AFC_CFG0_FIXED_BIT0,
                    KT0656M_AFC_CFG0_FIXED_BIT0);
    (void)KT_Write(dev, KT0656M_REG_AFC_CFG1,
                   (uint8_t)((KT0656M_CFG_AFC_EN != 0U) ? KT0656M_AFC_CFG1_EN_VAL : 0U));

    /* 10. 去加重 + DRE 动态扩展(0x256) */
    regx = KT_Read(dev, KT0656M_REG_DE_EXP_CFG);
    (void)KT_Write(dev, KT0656M_REG_DE_EXP_CFG,
                   (uint8_t)((regx & (uint8_t)(~KT0656M_DE_EXP_TC_MSK)) |
                             ((KT0656M_CFG_DE_EXP_TC << KT0656M_DE_EXP_TC_POS) &
                              KT0656M_DE_EXP_TC_MSK) |
                             ((KT0656M_CFG_DEEMPHASIS_EN << KT0656M_DE_EXP_DEEMPHASIS_EN_POS) &
                              KT0656M_DE_EXP_DEEMPHASIS_EN_MSK) |
                             ((KT0656M_CFG_DRE_EN << KT0656M_DE_EXP_EN_POS) &
                              KT0656M_DE_EXP_EN_MSK)));

    /* 11. VTR 监测: vtr_monitor_en=1(0x2D) + ref_vtr_vth_sel=1(0x10) */
    (void)KT_Update(dev, KT0656M_REG_ANA_CFG38, KT0656M_ANA_CFG38_VTR_MONITOR_EN_MSK,
                    KT0656M_ANA_CFG38_VTR_MONITOR_EN_MSK);
    (void)KT_Update(dev, KT0656M_REG_VTR_TH0, KT0656M_MSK_VTR_TH0_SEL, KT0656M_MSK_VTR_TH0_SEL);

    /* 12. LO 锁定检测(先关) + DLL 复位使能(tune 时重锁 PLL 用) */
    (void)KT_Update(dev, KT0656M_REG_LO_LOCK_CTRL, KT0656M_MSK_LO_LOCK_DET_PD, 0U);
    (void)KT_Update(dev, KT0656M_REG_PLL_RESET_EN, KT0656M_MSK_DLL_RST_EN, KT0656M_MSK_DLL_RST_EN);

    /* 13. 关天线分集软件状态机(本项目用硬件单天线) + AUDIO_SEL=0(输出合并信号) */
    (void)KT_Update(dev, KT0656M_REG_SW_CFG14, KT0656M_MSK_ANTDIV_SW_FSM, 0U);
    (void)KT_Update(dev, KT0656M_REG_ANTDIV_CFG1, KT0656M_MSK_AUDIO_SEL, 0U);

    /* 14. 预扫带, 供后续 FastTune 使用; 最后写 SW_CFG9 固定值 */
    if (KT_LobandScan(dev) != KT0656M_OK) {
        return 0U;
    }
    (void)KT_Write(dev, KT0656M_REG_SW_CFG9, KT0656M_FIXED_SW_CFG9);

    /* 15. 音频激励器(0x269/0x26A): 按 CFG 宏配置; EN=0 时与芯片默认一致(关闭) */
    if (KT0656M_ExciterInit(dev) != KT0656M_OK) {
        return 0U;
    }

    return (dev->io_errors == errors) ? 1U : 0U;
}

/* ============================================================================
 * 两片一次性初始化
 * ==========================================================================*/
/**
 * @brief 单片刻初始化: PreInit → Init → 中断使能 → Tune → 音量(FAQ #2: Tune 完成后再给音量)
 */
static uint8_t KT_InitOne(KT0656M_Dev *dev, int32_t freq_khz)
{
    if (KT0656M_PreInit(dev) == 0U) {
        return 0U;
    }
    if (KT0656M_Init(dev) == 0U) {
        dev->online = 0U;
        return 0U;
    }
    (void)KT0656M_IntEnable(dev);
    
    if ((KT0656M_Tune(dev, freq_khz) != KT0656M_OK) &&
        (KT0656M_Tune(dev, freq_khz) != KT0656M_OK)) {
        dev->online = 0U;
        return 0U;
    }

    /* FAQ 流程: PLL 锁定/SAI 就绪后再放开音量, 避免调台过程出声 */
    (void)KT0656M_SetVolume(dev, 0U);
    return 1U;
}

int8_t KT0656M_InitAll(void)
{
    int8_t ready = 0;

    /* 调用本函数前请确保 KT1_EN/KT2_EN 已拉高并稳定(建议 ≥10ms) */
    if (KT_InitOne(&g_kt1, (int32_t)KT0656M_CFG_FREQ1_KHZ) != 0U) {
        ready++;
    }
    if (KT_InitOne(&g_kt2, (int32_t)KT0656M_CFG_FREQ2_KHZ) != 0U) {
        ready++;
    }
    return ready;
}

/* ============================================================================
 * PLL 带 / KVCO 校准(厂商 Pll_Band_Cali / PLL_Reset, 只服务 Tune)
 * ==========================================================================*/
/**
 * @brief 读 I_VCOCNT_RES<19:2>(0x64 低 4 位为高 4 位, 结果右移 2)
 */
static int32_t KT_ReadVcoCnt(const KT0656M_Dev *dev)
{
    int32_t v;

    v  = (int32_t)(KT_Read(dev, KT0656M_REG_VCOCNT0) & 0x0FU) << 16;
    v |= (int32_t)KT_Read(dev, KT0656M_REG_VCOCNT1) << 8;
    v |= (int32_t)KT_Read(dev, KT0656M_REG_VCOCNT2);
    return v >> 2;
}

/**
 * @brief 读 I_VCOFREQ_REF<17:0>(0x67 低 2 位为高 2 位)
 */
static int32_t KT_ReadVcoFreqRef(const KT0656M_Dev *dev)
{
    int32_t v;

    v  = (int32_t)(KT_Read(dev, KT0656M_REG_VCOFREQ0) & 0x03U) << 16;
    v |= (int32_t)KT_Read(dev, KT0656M_REG_VCOFREQ1) << 8;
    v |= (int32_t)KT_Read(dev, KT0656M_REG_VCOFREQ2);
    return v;
}

/**
 * @brief VCO 带校准: 逐带扫描 R_LO_VCO_BAND_SEL, 取差分过零的那一档(解温漂)
 * @param cll 起始带值(厂商 Tune 传 0)
 * @param clh 扫描上界(厂商 Tune 传 255)
 * @note  与厂商实现的差异: 等 I_VCOCNT_RDY 带超时, 失败即放弃带校准原样返回
 *        (厂商为死等); 另加循环次数兜底, 避免差分判断恒真时死循环。
 */
static void KT_PllBandCali(const KT0656M_Dev *dev, uint8_t cll, uint8_t clh)
{
    int32_t diff_new;
    int32_t diff_old;
    uint8_t band_sel;
    uint16_t i;

    /* 0x5C bit6 = 1 才允许做带校准 */
    if ((KT_Read(dev, KT0656M_REG_VCO_RDY) & KT0656M_MSK_VCO_RDY) == 0U) {
        return;
    }

    /* 准备测量条件: 计数窗口=5, 带校准使能, MMD_MC=32, LOMC_SEL=1, DIV128=1 */
    (void)KT_Update(dev, KT0656M_REG_PLL_FSM_CTRL5, KT0656M_MSK_VCOCNT_WIN, KT0656M_VAL_VCOCNT_WIN_5);
    (void)KT_Update(dev, KT0656M_REG_LO_BAND_CALI, KT0656M_MSK_BAND_CALI_EN, KT0656M_MSK_BAND_CALI_EN);
    (void)KT_Update(dev, KT0656M_REG_LO_MMD_MC, KT0656M_MSK_LO_MMD_MC, KT0656M_VAL_LO_MMD_MC_32);
    (void)KT_Update(dev, KT0656M_REG_PLL_FSM_CTRL5, KT0656M_MSK_LOMC_SEL, KT0656M_MSK_LOMC_SEL);
    (void)KT_Update(dev, KT0656M_REG_LO_KVCO0, KT0656M_MSK_LO_DIV128_EN, KT0656M_MSK_LO_DIV128_EN);

    /* 起始带值: 上次用过的带值 >5 时从"当前 -5"起扫, 减少扫描次数 */
    band_sel = KT_Read(dev, KT0656M_REG_LO_VCO_BAND);
    if (band_sel < 5U) {
        (void)KT_Write(dev, KT0656M_REG_LO_VCO_BAND, cll);
    } else {
        (void)KT_Write(dev, KT0656M_REG_LO_VCO_BAND, (uint8_t)(band_sel - 5U));
    }

    /* 第一次测量(基准): VCOCNT_RST=0 -> START=1 -> 等 RDY -> 读差分 */
    (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, KT0656M_MSK_VCOCNT_RST, 0U);
    (void)KT_Update(dev, KT0656M_REG_PLL_FSM_CTRL5, KT0656M_MSK_VCOCNT_START, KT0656M_MSK_VCOCNT_START);
    if (KT_WaitBitSet(dev, KT0656M_REG_VCOCNT0, KT0656M_MSK_VCOCNT_RDY, KT0656M_VCOCNT_TO_MS) == 0U) {
        return;    /* 芯片没响应: 放弃带校准, 保留原带值 */
    }
    diff_old = KT_ReadVcoCnt(dev) - KT_ReadVcoFreqRef(dev);
    (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, KT0656M_MSK_VCOCNT_RST, KT0656M_MSK_VCOCNT_RST);

    /* 逐带扫描: 找到 |diff| 不再变小且 diff<=0 的带值 */
    for (i = 0U; i < KT0656M_VCO_BAND_SCAN_MAX; i++) {
        band_sel = KT_Read(dev, KT0656M_REG_LO_VCO_BAND);
        band_sel++;
        (void)KT_Write(dev, KT0656M_REG_LO_VCO_BAND, band_sel);

        (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, KT0656M_MSK_VCOCNT_RST, 0U);
        (void)KT_Update(dev, KT0656M_REG_PLL_FSM_CTRL5, KT0656M_MSK_VCOCNT_START, KT0656M_MSK_VCOCNT_START);
        if (KT_WaitBitSet(dev, KT0656M_REG_VCOCNT0, KT0656M_MSK_VCOCNT_RDY, KT0656M_VCOCNT_TO_MS) == 0U) {
            break;
        }
        diff_new = KT_ReadVcoCnt(dev) - KT_ReadVcoFreqRef(dev);
        (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, KT0656M_MSK_VCOCNT_RST, KT0656M_MSK_VCOCNT_RST);

        if ((KT0656M_MSK_ABS(diff_new) >= KT0656M_MSK_ABS(diff_old)) && (diff_new <= 0)) {
            /* 过零点落在上一档: 回退一档即为最佳带值 */
            band_sel = KT_Read(dev, KT0656M_REG_LO_VCO_BAND);
            band_sel--;
            (void)KT_Write(dev, KT0656M_REG_LO_VCO_BAND, band_sel);
            break;
        }
        if (band_sel == clh) {
            break;
        }
        diff_old = diff_new;
    }

    /* 退出带校准状态, 恢复正常工作配置 */
    (void)KT_Update(dev, KT0656M_REG_LO_BAND_CALI, KT0656M_MSK_BAND_CALI_EN, 0U);
    (void)KT_Update(dev, KT0656M_REG_LO_KVCO0, KT0656M_MSK_LO_DIV128_EN, 0U);
    (void)KT_Update(dev, KT0656M_REG_PLL_FSM_CTRL5, KT0656M_MSK_LOMC_SEL, 0U);
}

/**
 * @brief KVCO 校准值刷新(仅在 0x133 bit3 I_PLL_RESET_EN=1 时执行)
 */
static void KT_PllReset(const KT0656M_Dev *dev)
{
    uint8_t kvco_cali_en;
    uint8_t vref_sel;
    uint8_t vref_rst;
    uint8_t regx;

    if ((KT_Read(dev, KT0656M_REG_PLL_RESET_EN) & KT0656M_MSK_PLL_RESET_EN) == 0U) {
        return;
    }

    regx         = KT_Read(dev, KT0656M_REG_LO_KVCO0);
    kvco_cali_en = (uint8_t)((regx >> 6) & 0x01U);                                          /* I_LO_KVCO_CALI_EN */
    vref_sel     = (uint8_t)(KT_Read(dev, KT0656M_REG_LO_KVCO0) & KT0656M_MSK_KVCO_VREF_SEL);
    vref_rst     = (uint8_t)(KT_Read(dev, KT0656M_REG_PLL_RESET_EN) & 0x07U);               /* I_..._VREF_SEL_RST */

    /* O_LO_KVCO_COARSE_VREF_SEL = 复位值 */
    (void)KT_Update(dev, KT0656M_REG_LO_KVCO1, KT0656M_MSK_KVCO_VREF_SEL, vref_rst);

    /* S_LO_KVCO_CALI_EN = 1, 等 10ms 让校准值稳定 */
    (void)KT_Update(dev, KT0656M_REG_LO_KVCO0, KT0656M_MSK_LO_KVCO_CALI_EN, KT0656M_MSK_LO_KVCO_CALI_EN);
    HAL_Delay(10U);

    /* 恢复原来的 KVCO 校准使能状态 */
    (void)KT_Update(dev, KT0656M_REG_LO_KVCO0, KT0656M_MSK_LO_KVCO_CALI_EN,
                    (uint8_t)((kvco_cali_en != 0U) ? KT0656M_MSK_LO_KVCO_CALI_EN : 0U));

    /* 恢复 COARSE_VREF_SEL */
    (void)KT_Update(dev, KT0656M_REG_LO_KVCO1, KT0656M_MSK_KVCO_VREF_SEL, vref_sel);
}

/* ============================================================================
 * 改频 / RF 增益
 * ==========================================================================*/
/**
 * @brief 发起一次改频: 只写频点寄存器 + 触发 chan_valid, **不等 PLL 锁定**
 * @param scan_mode 0 = 常规(SCAN_MODE=0), 1 = 快速(SCAN_MODE=1, 带内扫描)
 * @note  Non-blocking 版改频的第一步。调用后必须反复调 KT0656M_TunePoll() 直到它返回 1。
 *        芯片要求"内部先把 PLL done 清 0 再查", 所以**发起后至少隔 1ms** 才允许第一次轮询;
 *        放在 TIM14 节拍里跑时天然满足(一拍 33ms)。
 */
int8_t KT0656M_TuneBegin(KT0656M_Dev *dev, int32_t freq_khz, uint8_t scan_mode)
{
    uint32_t freq;

    if ((dev == 0) || (dev->online == 0U)) {
        return KT0656M_ERR_PARAM;
    }
    uint32_t errors = dev->io_errors;

    /* 0x108 bit3 SCAN_MODE */
    (void)KT_Update(dev, KT0656M_REG_SW_CFG8, 0x08U, (uint8_t)((scan_mode != 0U) ? 0x08U : 0U));

    freq = (uint32_t)freq_khz & 0x000FFFFFU;
    (void)KT_Write(dev, KT0656M_REG_CHAN_CFG0, (uint8_t)(freq >> 12));
    (void)KT_Write(dev, KT0656M_REG_CHAN_CFG1, (uint8_t)((freq & 0x00000FFFU) >> 4));
    (void)KT_Update(dev, KT0656M_REG_CHAN_CFG2, 0xF0U, (uint8_t)((freq & 0x0000000FU) << 4));

    /* A 版本改频前必须把 rfamp_int_en 清 0, B 版本不能清(厂商 V1.12) */
    if (dev->version == KT0656M_VER_A) {
        (void)KT_Update(dev, KT0656M_REG_RFAMP_CTRL, KT0656M_MSK_RFAMP_INT_EN, 0U);
    }

    /* CHAN_VALID=1 触发内部改频 */
    (void)KT_Update(dev, KT0656M_REG_CHAN_CFG2, KT0656M_CHAN_CFG2_CHAN_VALID_MSK,
                    KT0656M_CHAN_CFG2_CHAN_VALID_MSK);
    return errors == dev->io_errors ? KT0656M_OK : KT0656M_ERR_IO;
}

/**
 * @brief 查询改频是否完成(非阻塞): 1 = PLL 已锁 / 0 = 还在等, 下拍再查
 * @note  离线片直接返回 1, 让调用方立即走失败路径, 不要在这里空转。
 */
uint8_t KT0656M_TunePoll(const KT0656M_Dev *dev)
{
    if ((dev == 0) || (dev->online == 0U)) {
        return 0U;
    }
    return ((KT_Read(dev, KT0656M_REG_PLL_FSM_CTRL5) & KT0656M_PLL_FSM5_READY_MSK) != 0U)
           ? 1U : 0U;
}

/** @brief 阻塞版改频(仅上电 Init 与 PAIR 落点用): Begin + 等 PLL 锁定 */
static int8_t KT_TuneChan(KT0656M_Dev *dev, int32_t freq_khz, uint8_t scan_mode, uint32_t to_ms)
{
    if (KT0656M_TuneBegin(dev, freq_khz, scan_mode) != KT0656M_OK) {
        return KT0656M_ERR_PARAM;
    }

    /* 必须等内部先把 PLL done 清 0 再查, 否则双方同时操作内部状态机会死机(厂商 V1.6) */
    HAL_Delay(1U);
    if (KT_WaitBitSet(dev, KT0656M_REG_PLL_FSM_CTRL5, KT0656M_PLL_FSM5_READY_MSK,
                      to_ms) == 0U) {
        return KT0656M_ERR_TIMEOUT;
    }
    return KT0656M_OK;
}

int8_t KT0656M_Tune(KT0656M_Dev *dev, int32_t freq_khz)
{
    uint8_t regx;
    uint8_t lo_lock_save;
    uint8_t state;

    if ((dev == 0) || (dev->online == 0U) || (freq_khz < 100000) || (freq_khz > 1000000)) {
        return KT0656M_ERR_PARAM;
    }

    if (KT_TuneChan(dev, freq_khz, 0U, KT0656M_PLL_LOCK_TO_MS) != KT0656M_OK) {
        return KT0656M_ERR_TIMEOUT;
    }

    /* A 版本: DSP/PLL_SDM 复位 -> VCO 带校准 -> KVCO 校准 -> 放开复位 */
    if (dev->version == KT0656M_VER_A) {
        (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, KT0656M_MSK_DSP_RST, KT0656M_MSK_DSP_RST);
        (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, KT0656M_MSK_PLL_SDM_RST, KT0656M_MSK_PLL_SDM_RST);

        lo_lock_save = (uint8_t)(KT_Read(dev, KT0656M_REG_LO_LOCK_CTRL) & KT0656M_MSK_LO_LOCK_DET_PD);
        (void)KT_Update(dev, KT0656M_REG_LO_LOCK_CTRL, KT0656M_MSK_LO_LOCK_DET_PD, KT0656M_MSK_LO_LOCK_DET_PD);

        /* double + 16MHz/V: locoarse/lofine_var_sel 由 0~2 映射到 3/5/7, >=3 保持 7 */
        regx  = KT_Read(dev, KT0656M_REG_LO_COARSE_SEL);
        state = (uint8_t)(regx & 0x07U);
        if (state >= 3U) {
            state = 7U;
        } else {
            state = (uint8_t)((state << 1) + 3U);
        }
        (void)KT_Write(dev, KT0656M_REG_LO_COARSE_SEL, (uint8_t)((regx & 0xF8U) | state));

        KT_PllBandCali(dev, 0U, (uint8_t)KT0656M_VCO_BAND_SEL_MAX);
        KT_PllReset(dev);

        (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, KT0656M_MSK_PLL_SDM_RST, 0U);
        (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, KT0656M_MSK_DSP_RST, 0U);
        HAL_Delay(10U);

        /* 恢复 LO_LOCK_DET_PD 原值 */
        (void)KT_Update(dev, KT0656M_REG_LO_LOCK_CTRL, KT0656M_MSK_LO_LOCK_DET_PD, lo_lock_save);

        /* SNR 足够好时解除软 SNR 静音, 避免重锁后残留静音 */
        if (KT0656M_GetSnr(dev) > KT0656M_SNR_MUTE_LOWTH) {
            (void)KT_Update(dev, KT0656M_REG_SOFT_MUTE, KT0656M_MSK_SOFT_SNR_MUTE, 0U);
        }
    }

    /* SAI is configured centrally after both RF devices initialise. */

    dev->freq_khz = freq_khz;
    return KT0656M_OK;
}

int8_t KT0656M_FastTune(KT0656M_Dev *dev, int32_t freq_khz)
{
    if ((dev == 0) || (dev->online == 0U) || (freq_khz < 100000) || (freq_khz > 1000000)) {
        return KT0656M_ERR_PARAM;
    }

    if (KT_TuneChan(dev, freq_khz, 1U, KT0656M_PLL_LOCK_FAST_MS) != KT0656M_OK) {
        return KT0656M_ERR_TIMEOUT;
    }

    (void)KT0656M_SaiInitDefault(dev);

    if (KT0656M_GetSnr(dev) > KT0656M_SNR_MUTE_LOWTH) {
        (void)KT_Update(dev, KT0656M_REG_SOFT_MUTE, KT0656M_MSK_SOFT_SNR_MUTE, 0U);
    }

    dev->freq_khz = freq_khz;
    return KT0656M_OK;
}

/* ============================================================================
 * 扫频专用改频 v1 —— 【已停用, 保留作对照】
 * 带内快调 + 短 PLL 超时, 但不重配 SAI(射频频点与 I2S 时钟分开处理)。
 * 停用原因: 上板实测这条路径下读不到 AUX DATA, 而 SAI 未启动时 AUX/BPSK
 * 解调链路可能本来就没在跑。改成下面的 ScanTuneFast 验证这个假设。
 * ==========================================================================
int8_t KT0656M_ScanTune(KT0656M_Dev *dev, int32_t freq_khz)
{
    if ((dev == 0) || (dev->online == 0U) || (freq_khz < 100000) || (freq_khz > 1000000)) {
        return KT0656M_ERR_PARAM;
    }
    if (KT_TuneChan(dev, freq_khz, 1U, KT0656M_PLL_LOCK_FAST_MS) != KT0656M_OK) {
        return KT0656M_ERR_TIMEOUT;
    }
    return KT0656M_OK;
}
 * ==========================================================================*/

/* 扫频专用改频 v2: FAST TUNE 语义 —— 带内快调 + 短 PLL 超时 + **重建 SAI**。
 *
 * 与 v1 的唯一区别就是末尾那次 KT0656M_SaiInitDefault()。这一版的用途是做个判别实验:
 *   能读到 AUX DATA  → AUX/BPSK 解调依赖 SAI/音频通路在跑, 之后的扫频都得带上 SAI;
 *   仍然读不到      → 问题在 SCAN_MODE=1 本身或 AUX 通道配置, 与 SAI 无关。
 * 没有加 SNR 解除软静音的步骤(那是 KT0656M_FastTune 为"出声"加的), 扫频期间音量门闸
 * 本来就是 0 档, 不需要在这里动静音位。
 *
 * 读到 AUX 之后由 ST_PAIR 走一次完整 KT0656M_Tune() 落点, 把 SCAN_MODE 归零、
 * PLL/VCO 与 SAI 全部按正常接收状态重建。 */
int8_t KT0656M_ScanTuneFast(KT0656M_Dev *dev, int32_t freq_khz)
{
    if ((dev == 0) || (dev->online == 0U) || (freq_khz < 100000) || (freq_khz > 1000000)) {
        return KT0656M_ERR_PARAM;
    }
    if (KT_TuneChan(dev, freq_khz, 1U, KT0656M_PLL_LOCK_FAST_MS) != KT0656M_OK) {
        return KT0656M_ERR_TIMEOUT;
    }
    (void)KT0656M_SaiInitDefault(dev);
    dev->freq_khz = freq_khz;
    return KT0656M_OK;
}

void KT0656M_SetMaxRfGain(KT0656M_Dev *dev, uint8_t sel)
{
    uint8_t rf_gain;
    uint8_t limit;

    if ((dev == 0) || (dev->online == 0U)) {
        return;
    }
    if (sel > 3U) {
        sel = 3U;
    }

    /* 0x102 1:0 = 最大增益档; 0x5B 6:0 = 当前 RF 增益(dB), 超过上限时压到上限 */
    (void)KT_Update(dev, KT0656M_REG_SW_CFG2, KT0656M_MSK_SW_CFG2_GAINSEL, sel);

    rf_gain = (uint8_t)(KT_Read(dev, KT0656M_REG_VCO_CTRL) & KT0656M_MSK_RF_GAIN);
    limit   = (uint8_t)((sel * KT0656M_RF_GAIN_STEP_DB) + KT0656M_RF_GAIN_BASE_DB);
    if (rf_gain > limit) {
        (void)KT_Update(dev, KT0656M_REG_VCO_CTRL, KT0656M_MSK_RF_GAIN, limit);
    }
}

/* ============================================================================
 * 音频激励器(原厂 SW_Exciter / SetExciter)
 * ==========================================================================*/
int8_t KT0656M_Exciter_Config(KT0656M_Dev *dev, uint8_t en, uint8_t tune, uint8_t drive,
                              uint8_t odd_harm, uint8_t even_harm)
{
    uint8_t regx;

    if ((dev == 0) || (dev->online == 0U) || (tune > 3U) || (drive > 5U) ||
        (odd_harm > 6U) || (even_harm > 6U)) {
        return KT0656M_ERR_PARAM;
    }

    /* 0x26A: bit6:4 奇次衰减, bit2:0 偶次衰减, 保留 bit7/bit3(原厂 SetExciter 写法) */
    regx = KT_Read(dev, KT0656M_REG_EXCITER_CFG1);
    if (s_kt_err != KT0656M_OK) {
        return KT0656M_ERR_IO;
    }
    if (KT_Write(dev, KT0656M_REG_EXCITER_CFG1,
                 (uint8_t)((regx & 0x88U) | ((odd_harm & 0x07U) << 4) | (even_harm & 0x07U))) != KT0656M_OK) {
        return KT0656M_ERR_IO;
    }

    /* 0x269: bit7 使能, bit6:5 起始频率, bit2:0 驱动增益, 保留 bit4:3(原厂 SW_Exciter 写法) */
    regx = KT_Read(dev, KT0656M_REG_EXCITER_CFG0);
    if (s_kt_err != KT0656M_OK) {
        return KT0656M_ERR_IO;
    }
    if (KT_Write(dev, KT0656M_REG_EXCITER_CFG0,
                 (uint8_t)((regx & 0x18U) | ((en & 0x01U) << 7) |
                           ((tune & 0x03U) << 5) | (drive & 0x07U))) != KT0656M_OK) {
        return KT0656M_ERR_IO;
    }
    return KT0656M_OK;
}

int8_t KT0656M_ExciterInit(KT0656M_Dev *dev)
{
    return KT0656M_Exciter_Config(dev, KT0656M_CFG_EXCITER_EN, KT0656M_CFG_EXCITER_TUNE,
                                  KT0656M_CFG_EXCITER_DRIVE, KT0656M_CFG_EXCITER_ODD,
                                  KT0656M_CFG_EXCITER_EVEN);
}

int8_t KT0656M_PkgSyncIntEn(KT0656M_Dev *dev, uint8_t en)
{
    if ((dev == 0) || (dev->online == 0U)) {
        return KT0656M_ERR_PARAM;
    }
    /* 0x53 bit4: 只动这一位, 保留 bit6(RFAMP_INT_EN 等)与其它位 */
    return KT_Update(dev, KT0656M_REG_RFAMP_CTRL, 0x10U, (en != 0U) ? 0x10U : 0x00U);
}

/* ============================================================================
 * SAI(I2S) 数字音频输出配置
 * ==========================================================================*/
int8_t KT0656M_SaiInit(KT0656M_Dev *dev, const KT0656M_SaiCfg *cfg)
{
    uint8_t regx;

    if ((dev == 0) || (cfg == 0) || (dev->online == 0U)) {
        return KT0656M_ERR_PARAM;
    }
    if ((cfg->mode > 3U) || (cfg->dsize > 3U)) {
        return KT0656M_ERR_PARAM;
    }

    /* 先写 0x04 复位 SAI(厂商 V1.9 起的做法) */
    (void)KT_Write(dev, KT0656M_REG_SAI_INTERFACE_EN, KT0656M_SAI_EN_INIT_VAL);

    if (cfg->master != 0U) {
        /* --- 主设备: 输出 BCLK/LRCLK, LRCK 由 0x51 的 MCLK 档 + 分频决定 --- */
        regx = KT_Read(dev, KT0656M_REG_SAI_SLAVE_CFG);
        (void)KT_Write(dev, KT0656M_REG_SAI_SLAVE_CFG,
                       (uint8_t)((regx & 0xC0U) |
                                 ((cfg->stereo << KT0656M_SAI_SLV_STEREO_MONO_POS) &
                                  KT0656M_SAI_SLV_STEREO_MONO_MSK) |
                                 ((cfg->left << KT0656M_SAI_SLV_LR_SEL_POS) &
                                  KT0656M_SAI_SLV_LR_SEL_MSK) |
                                 ((cfg->mode << KT0656M_SAI_SLV_MODE_POS) &
                                  KT0656M_SAI_SLV_MODE_MSK) |
                                 (cfg->dsize & KT0656M_SAI_SLV_DSIZE_MSK)));

        regx = KT_Read(dev, KT0656M_REG_SAI_MASTER_CFG);
        (void)KT_Write(dev, KT0656M_REG_SAI_MASTER_CFG,
                       (uint8_t)((regx & 0xF0U) |
                                 (cfg->mode & KT0656M_SAI_MST_MODE_MSK) |
                                 ((cfg->lrclk_ratio << KT0656M_SAI_MST_LRCLK_RATIO_POS) &
                                  KT0656M_SAI_MST_LRCLK_RATIO_MSK) |
                                 ((cfg->mclk_sel << KT0656M_SAI_MST_MCLK_SEL_POS) &
                                  KT0656M_SAI_MST_MCLK_SEL_MSK) |
                                 KT0656M_SAI_MST_HIGH_CONST));

        (void)KT_Write(dev, KT0656M_REG_SAI_INTERFACE_EN,
                       (uint8_t)(KT0656M_SAI_EN_MASTER_MSK
#if (KT0656M_CFG_SAI_FORCE_SDOUT_OEN != 0U)
                                 | KT0656M_SAI_EN_SDOUT_OEN_MSK   /* 关键: 主片也要开 SDOUT 输出 */
#endif
                                 ));
    } else {
        /* --- 从设备: 时钟来自外部, 需额外配 0x4D(自动估算) 与同步使能 --- */
        (void)KT_Write(dev, KT0656M_REG_SAI_INTERFACE_EN, KT0656M_SAI_EN_SLAVE_MSK);

        (void)KT_Write(dev, KT0656M_REG_SAI_SLAVE_UNLOCK, KT0656M_MSK_SAI_SLV_UNLOCK_CFG);
        regx = KT_Read(dev, KT0656M_REG_SAI_SLAVE_UNLOCK);
        (void)KT_Write(dev, KT0656M_REG_SAI_SLAVE_UNLOCK,
                       (uint8_t)(regx | KT0656M_MSK_SAI_SLV_UNLOCK_RDY));

        regx = KT_Read(dev, KT0656M_REG_SAI_SLAVE_CFG);
        (void)KT_Write(dev, KT0656M_REG_SAI_SLAVE_CFG,
                       (uint8_t)((regx & 0xC0U) |
                                 ((cfg->stereo << KT0656M_SAI_SLV_STEREO_MONO_POS) &
                                  KT0656M_SAI_SLV_STEREO_MONO_MSK) |
                                 ((cfg->left << KT0656M_SAI_SLV_LR_SEL_POS) &
                                  KT0656M_SAI_SLV_LR_SEL_MSK) |
                                 ((cfg->mode << KT0656M_SAI_SLV_MODE_POS) &
                                  KT0656M_SAI_SLV_MODE_MSK) |
                                 (cfg->dsize & KT0656M_SAI_SLV_DSIZE_MSK)));

        /* 写完数据格式后置 sync_en=1(配完硬件自动清 0) */
        regx = KT_Read(dev, KT0656M_REG_SAI_SLAVE_CFG);
        (void)KT_Write(dev, KT0656M_REG_SAI_SLAVE_CFG,
                       (uint8_t)(regx | KT0656M_SAI_SLV_SYNC_EN_MSK));

        regx = KT_Read(dev, KT0656M_REG_SAI_INTERFACE_EN);
        (void)KT_Write(dev, KT0656M_REG_SAI_INTERFACE_EN,
                       (uint8_t)(regx | KT0656M_SAI_EN_SDOUT_OEN_MSK));
    }

    /* 同步器件对象里的主/从标记(与调用方传入的一致; 供 Tune 内部重新配置 SAI 使用) */
    dev->i2s_master = (uint8_t)((cfg->master != 0U) ? 1U : 0U);
    return KT0656M_OK;
}

int8_t KT0656M_SaiInitDefault(KT0656M_Dev *dev)
{
    KT0656M_SaiCfg cfg;

    cfg.master       = (dev != 0) ? dev->i2s_master : KT0656M_CFG_DEV1_I2S_MASTER;
    cfg.stereo       = KT0656M_CFG_SAI_STEREO;
    /* 主出右 / 从出左: 与厂商 demo 的两片配置一一对应 */
    cfg.left         = (cfg.master != 0U) ? KT0656M_CFG_SAI_LR_MASTER
                                          : KT0656M_CFG_SAI_LR_SLAVE;
    cfg.mode         = KT0656M_CFG_SAI_MODE;
    cfg.dsize        = kt_audio_48k ? 0U : 2U;
    cfg.lrclk_ratio  = kt_audio_48k ? 1U : 0U;
    cfg.mclk_sel     = KT0656M_CFG_SAI_MCLK_SEL;

    return KT0656M_SaiInit(dev, &cfg);
}

/* 读回 SAI 三个配置寄存器(排障/上板确认用): 0x50 / 0x51 / 0x52
 * 判据: 主设备 0x52 bit1=1；从设备 0x52 bit0=1 且 bit3=1。
 *       96k/24bit → 0x51 bit3=0；48k → 0x51 bit3=1；16bit → 0x50 bit1:0=0。 */
int8_t KT0656M_SaiReadState(const KT0656M_Dev *dev, uint8_t *r50, uint8_t *r51, uint8_t *r52)
{
    if ((dev == 0) || (r50 == 0) || (r51 == 0) || (r52 == 0)) {
        return KT0656M_ERR_PARAM;
    }
    *r50 = KT_Read(dev, KT0656M_REG_SAI_SLAVE_CFG);
    *r51 = KT_Read(dev, KT0656M_REG_SAI_MASTER_CFG);
    *r52 = KT_Read(dev, KT0656M_REG_SAI_INTERFACE_EN);
    return KT0656M_OK;
}

/* 强制改主/从并立刻重配 SAI(排障用: 板子上到底是哪一片该出 BCLK/LRCLK) */
int8_t KT0656M_SaiSetMaster(KT0656M_Dev *dev, uint8_t master)
{
    if (dev == 0) {
        return KT0656M_ERR_PARAM;
    }
    dev->i2s_master = (uint8_t)((master != 0U) ? 1U : 0U);
    return KT0656M_SaiInitDefault(dev);
}

/* ============================================================================
 * 音量 / 静音
 * ==========================================================================*/
int8_t KT0656M_SetVolume(KT0656M_Dev *dev, uint8_t vol)
{
    if ((dev == 0) || (dev->online == 0U)) {
        return KT0656M_ERR_PARAM;
    }
    if (vol > KT0656M_VOL_MAX) {
        vol = KT0656M_VOL_MAX;
    }

    /* 0x201 4:0 = RX_VOL(0 静音 ~ 31 最大), 高 3 位保留(NBW 等) */
    if (KT_Update(dev, KT0656M_REG_TOP_CFG1, KT0656M_TOP_CFG1_RX_VOL_MSK, vol) != KT0656M_OK) {
        return KT0656M_ERR_IO;
    }

    dev->volume = vol;
    if (vol > KT0656M_VOL_MIN) {
        dev->vol_before_mute = vol;    /* 记住静音前音量, 便于恢复 */
    }
    return KT0656M_OK;
}

uint8_t KT0656M_GetVolume(const KT0656M_Dev *dev)
{
    if (dev == 0) {
        return 0U;
    }
    return dev->volume;
}

int8_t KT0656M_SetMute(KT0656M_Dev *dev, uint8_t mute)
{
    if ((dev == 0) || (dev->online == 0U)) {
        return KT0656M_ERR_PARAM;
    }

    if (mute != 0U) {
        /* 写 0 档即静音; SetVolume 内部不会用 0 覆盖 vol_before_mute, 便于原音量恢复 */
        return KT0656M_SetVolume(dev, KT0656M_VOL_MIN);
    }

    /* 解除静音: 恢复到静音前的音量(最低保证 1 档, 否则等于没解除) */
    if (dev->vol_before_mute == KT0656M_VOL_MIN) {
        dev->vol_before_mute = KT0656M_VOL_MAX;
    }
    return KT0656M_SetVolume(dev, dev->vol_before_mute);
}

uint8_t KT0656M_IsMuted(const KT0656M_Dev *dev)
{
    if (dev == 0) {
        return 0U;
    }
    return (uint8_t)((dev->volume == KT0656M_VOL_MIN) ? 1U : 0U);
}

/* ============================================================================
 * 状态读取(单天线, 只读主路寄存器; 分集从路寄存器 0x221~0x223 不使用)
 * ==========================================================================*/
uint8_t KT0656M_GetRssi(const KT0656M_Dev *dev)
{
    return KT_Read(dev, KT0656M_REG_TOP_STATUS3);
}

uint8_t KT0656M_GetFastRssi(const KT0656M_Dev *dev)
{
    return KT_Read(dev, KT0656M_REG_TOP_STATUS1);
}

uint8_t KT0656M_GetSnr(const KT0656M_Dev *dev)
{
    return KT_Read(dev, KT0656M_REG_TOP_STATUS4);
}

uint8_t KT0656M_GetAudioPeak(const KT0656M_Dev *dev)
{
    return (uint8_t)(KT_Read(dev, KT0656M_REG_TOP_STATUS0) & KT0656M_TOP_STA0_AUDIO_PEAK_MSK);
}

uint8_t KT0656M_GetPilot(const KT0656M_Dev *dev)
{
    return (uint8_t)((KT_Read(dev, KT0656M_REG_TOP_STATUS0) & KT0656M_TOP_STA0_PILOT_DETECT_MSK) != 0U ?
                     1U : 0U);
}

uint8_t KT0656M_GetPkgSync(const KT0656M_Dev *dev)
{
    return (uint8_t)((KT_Read(dev, KT0656M_REG_TOP_STATUS0) & KT0656M_TOP_STA0_PKG_SYNC_MSK) != 0U ?
                     1U : 0U);
}

uint8_t KT0656M_GetAutomute(const KT0656M_Dev *dev)
{
    return (uint8_t)(KT_Read(dev, KT0656M_REG_AUTOMUTE_FSM_STA) & KT0656M_AUTOMUTE_STA_MSK);
}

uint8_t KT0656M_GetAfcOffset(const KT0656M_Dev *dev)
{
    return KT_Read(dev, KT0656M_REG_AFC_STATUS0);
}

uint8_t KT0656M_GetAfcCurr(const KT0656M_Dev *dev)
{
    return KT_Read(dev, KT0656M_REG_AFC_STATUS1);
}

uint8_t KT0656M_IsPllLocked(const KT0656M_Dev *dev)
{
    return (uint8_t)(KT_Read(dev, KT0656M_REG_PLL_FSM_CTRL5) & KT0656M_PLL_FSM5_READY_MSK);
}

uint8_t KT0656M_IsOnline(const KT0656M_Dev *dev)
{
    return (dev != 0) ? dev->online : 0U;
}

uint8_t KT0656M_GetVersion(const KT0656M_Dev *dev)
{
    return (dev != 0) ? dev->version : 0U;
}

uint16_t KT0656M_ReadBatteryAdc(const KT0656M_Dev *dev)
{
    uint16_t v;

    v  = (uint16_t)((uint16_t)KT_Read(dev, KT0656M_REG_ADC_CHAN0_HB) << 8);
    v |= (uint16_t)KT_Read(dev, KT0656M_REG_ADC_CHAN0_LB);
    return v;
}

/* ============================================================================
 * 中断 / 突发数据 / 辅助数字信道
 * ==========================================================================*/
uint8_t KT0656M_IntEnable(KT0656M_Dev *dev)
{
    uint8_t val = 0U;

    if ((dev == 0) || (dev->online == 0U)) {
        return 0U;
    }

    /* 0x55: bit7 INT_LEVEL(0=高有效, 1=低有效), bit6 BURST, bit5 AUTOMUTE, bit4 POWERUP */
    if (KT0656M_CFG_INT_LEVEL_HIGH == 0U) {
        val |= KT0656M_INT_EN_INT_LEVEL_MSK;
    }
    if (KT0656M_CFG_BURST_INT_EN != 0U) {
        val |= KT0656M_INT_EN_BURST_MSK;
    }
    if (KT0656M_CFG_AUTOMUTE_INT_EN != 0U) {
        val |= KT0656M_INT_EN_AUTOMUTE_MSK;
    }
    /* 故意不使能上电完成中断: 本函数在 Init 之后调用, 那时"上电完成"已发生, 开了会一直挂着一次中断 */

    if (KT_Write(dev, KT0656M_REG_INT_EN, val) != KT0656M_OK) {
        return 0U;
    }

    /* 清掉历史标志, 避免刚使能就立刻"产生"一次中断(0x59 写 0 清除) */
    (void)KT_Write(dev, KT0656M_REG_INT_FLAG, 0x00U);
    return val;
}

int8_t KT0656M_ClearIntFlag(KT0656M_Dev *dev, uint8_t flags)
{
    if ((dev == 0) || (dev->online == 0U)) {
        return KT0656M_ERR_PARAM;
    }

    /* 0x59 每个标志都是"写 0 清除": 要清的位写 0, 其余位写 1(写 1 不影响) */
    return (KT_Write(dev, KT0656M_REG_INT_FLAG, (uint8_t)(~flags)) == KT0656M_OK) ?
           KT0656M_OK : KT0656M_ERR_IO;
}

void KT0656M_ReadBurst(const KT0656M_Dev *dev, uint16_t *data)
{
    uint16_t v;

    if (data == 0) {
        return;
    }

    /* 必须先读高字节(0x246), 芯片据此锁存低字节(0x247) */
    v  = (uint16_t)((uint16_t)KT_Read(dev, KT0656M_REG_BURST_DATAH) << 8);
    v |= (uint16_t)KT_Read(dev, KT0656M_REG_BURST_DATAL);
    *data = v;
}

void KT0656M_ReadAuxData(const KT0656M_Dev *dev, uint16_t aux[4])
{
    if (aux == 0) {
        return;
    }

    /* 顺序模式 4 组数据(A~D), 每组同样先读高字节锁存 */
    aux[0]  = (uint16_t)((uint16_t)KT_Read(dev, KT0656M_REG_AUX_DATA_AH) << 8);
    aux[0] |= (uint16_t)KT_Read(dev, KT0656M_REG_AUX_DATA_AL);

    aux[1]  = (uint16_t)((uint16_t)KT_Read(dev, KT0656M_REG_AUX_DATA_BH) << 8);
    aux[1] |= (uint16_t)KT_Read(dev, KT0656M_REG_AUX_DATA_BL);

    aux[2]  = (uint16_t)((uint16_t)KT_Read(dev, KT0656M_REG_AUX_DATA_CH) << 8);
    aux[2] |= (uint16_t)KT_Read(dev, KT0656M_REG_AUX_DATA_CL);

    aux[3]  = (uint16_t)((uint16_t)KT_Read(dev, KT0656M_REG_AUX_DATA_DH) << 8);
    aux[3] |= (uint16_t)KT_Read(dev, KT0656M_REG_AUX_DATA_DL);
}

uint8_t KT0656M_CheckAuxCh(KT0656M_Dev *dev)
{
    uint8_t regx;

    if ((dev == 0) || (dev->online == 0U)) {
        return 0U;
    }

    /* 0x57 bit4 = 同步码中断标志, 写 1 清除; 状态在 0x209 bit6 */
    regx = KT_Read(dev, KT0656M_REG_PKG_INT_CTRL);
    if ((regx & KT0656M_MSK_PKG_SYNC_INT) != 0U) {
        (void)KT_Write(dev, KT0656M_REG_PKG_INT_CTRL, (uint8_t)(regx | KT0656M_MSK_PKG_SYNC_INT));
        dev->pkg_sync = KT0656M_GetPkgSync(dev);
    }
    return dev->pkg_sync;
}

/* ============================================================================
 * 中断处理(EXTI 回调 + 主循环)
 * ==========================================================================*/
void KT0656M_IrqHandler(KT0656M_Dev *dev)
{
    if (dev == 0) {
        return;
    }

    /* 中断上下文: 只置标志, 绝不在这里做 I2C */
    dev->irq_pending = 1U;
    dev->irq_cnt++;
}

void KT0656M_ProcessInt(KT0656M_Dev *dev)
{
    uint8_t  flags;
    uint16_t burst = 0U;

    if ((dev == 0) || (dev->online == 0U)) {
        return;
    }

    flags = KT_Read(dev, KT0656M_REG_INT_FLAG);
    if (s_kt_err != KT0656M_OK) {
        return;    /* I2C 失败: 保留 irq_pending, 下次再处理 */
    }

    dev->int_flag    = flags;
    dev->irq_pending = 0U;

    /* 突发数据(手动对码/握手用): 先取走数据再清标志 */
    if ((flags & KT0656M_INT_FLAG_BURST_MSK) != 0U) {
        uint32_t errors = dev->io_errors;
        KT0656M_ReadBurst(dev, &burst);
        if (errors != dev->io_errors) { dev->irq_pending = 1U; return; }
        dev->burst_data = burst;
        dev->burst_flag = 1U;
        dev->burst_new  = 1U;
    }

    /* 自动静音状态(0x88 bit0), 只有状态真变了才更新 */
    if ((flags & KT0656M_INT_FLAG_AUTOMUTE_MSK) != 0U) {
        dev->automute = KT0656M_GetAutomute(dev);
    }

    /* 同步码中断(0x57 bit4)不是 0x59 的一部分, 需要单独处理 */
    if (KT0656M_CFG_PKG_SYNC_INT_EN != 0U) {
        (void)KT0656M_CheckAuxCh(dev);
    }

    /* 清中断标志(写 0 清除), 顺便把上电完成标志一起清掉 */
    (void)KT0656M_ClearIntFlag(dev, 0xFFU);
}

/* ============================================================================
 * A 版本周期维护(厂商 rfIntCtl / pilotMuteRefresh / snrMuteRefresh)
 * ==========================================================================*/
void KT0656M_Patch(KT0656M_Dev *dev)
{
    uint8_t snr;

    if ((dev == 0) || (dev->online == 0U) || (dev->version != KT0656M_VER_A)) {
        return;    /* 这三处都是 A 版本的 bug, B 版本不需要 */
    }

    /* 1) rfIntCtl: RF_GAIN 为 0 时关掉 RFAMP 中断, 否则打开(否则 A 版本会被 0 增益反复打断) */
    if ((KT_Read(dev, KT0656M_REG_VCO_CTRL) & KT0656M_MSK_RF_GAIN) == 0U) {
        (void)KT_Update(dev, KT0656M_REG_RFAMP_CTRL, KT0656M_MSK_RFAMP_INT_EN, 0U);
    } else {
        (void)KT_Update(dev, KT0656M_REG_RFAMP_CTRL, KT0656M_MSK_RFAMP_INT_EN, KT0656M_MSK_RFAMP_INT_EN);
    }

    /* 2) pilotMuteRefresh: 导频静音使能但当前无导频 -> 补一次软导频静音; 有导频 -> 解除 */
    if (((KT_Read(dev, KT0656M_REG_SW_CFG0) & KT0656M_SW_CFG0_PILOT_MUTE_EN_MSK) != 0U) &&
        ((KT_Read(dev, KT0656M_REG_TOP_STATUS0) & KT0656M_TOP_STA0_PILOT_DETECT_MSK) == 0U)) {
        (void)KT_Update(dev, KT0656M_REG_SOFT_MUTE, KT0656M_MSK_SOFT_PILOT_MUTE, KT0656M_MSK_SOFT_PILOT_MUTE);
    } else {
        (void)KT_Update(dev, KT0656M_REG_SOFT_MUTE, KT0656M_MSK_SOFT_PILOT_MUTE, 0U);
    }

    /* 3) snrMuteRefresh: SNR<=低门限则软静音; SNR>=高门限或未使能则解除(中间区间保持不动) */
    snr = KT_Read(dev, KT0656M_REG_TOP_STATUS4);
    if (((KT_Read(dev, KT0656M_REG_SW_CFG0) & KT0656M_SW_CFG0_SNR_MUTE_EN_MSK) != 0U) &&
        (snr <= KT0656M_SNR_MUTE_LOWTH)) {
        (void)KT_Update(dev, KT0656M_REG_SOFT_MUTE, KT0656M_MSK_SOFT_SNR_MUTE, KT0656M_MSK_SOFT_SNR_MUTE);
    } else if ((snr >= KT0656M_SNR_MUTE_HIGHTH) ||
               ((KT_Read(dev, KT0656M_REG_SW_CFG0) & KT0656M_SW_CFG0_SNR_MUTE_EN_MSK) == 0U)) {
        (void)KT_Update(dev, KT0656M_REG_SOFT_MUTE, KT0656M_MSK_SOFT_SNR_MUTE, 0U);
    } else {
        /* SNR 落在 [LOWTH, HIGHTH) 之间: 维持现状 */
    }
}

/* __KT0656M_APPEND__ */
/* Board port: staged PLL and A-revision calibration. No waits in KT_Poll.
 * RF tuning deliberately leaves the shared SAI clock running. */
uint8_t kt_audio_48k;
typedef struct {
    uint8_t stage, full, band, measured, lo_save, kvco, vref;
    uint32_t due, timeout, frequency, errors;
    int32_t diff;
} KtOperation;
static KtOperation operation[2];
static KtOperation *op_for(KT0656M_Dev *d) { return &operation[d == &g_kt2]; }
static int reached(uint32_t n, uint32_t d) { return (int32_t)(n-d) >= 0; }

int KT_ReadChecked(KT0656M_Dev *dev, uint16_t reg, uint8_t *value)
{
    if (!dev || !value) return KT0656M_ERR_PARAM;
    *value = KT_Read(dev, reg);
    return s_kt_err;
}
int KT_AuxChecked(KT0656M_Dev *dev, uint16_t aux[4])
{
    if (!dev || !aux) return KT0656M_ERR_PARAM;
    uint32_t errors = dev->io_errors;
    KT0656M_ReadAuxData(dev, aux);
    return errors == dev->io_errors ? 0 : KT0656M_ERR_IO;
}
void KT_Cancel(KT0656M_Dev *dev)
{
    KtOperation *o = op_for(dev);
    if (o->stage >= 2U && o->stage <= 6U && dev->version == KT0656M_VER_A) {
        if (o->stage == 6U && o->kvco != 0xFFU) {
            (void)KT_Update(dev, KT0656M_REG_LO_KVCO0, 0x40U, o->kvco & 0x40U);
            (void)KT_Update(dev, KT0656M_REG_LO_KVCO1, 7U, o->vref);
        }
        (void)KT_Update(dev, KT0656M_REG_LO_BAND_CALI, 0x40U, 0U);
        (void)KT_Update(dev, KT0656M_REG_LO_KVCO0, 0x80U, 0U);
        (void)KT_Update(dev, KT0656M_REG_PLL_FSM_CTRL5, 0x02U, 0U);
        (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, 0x14U, 0U);
        (void)KT_Update(dev, KT0656M_REG_LO_LOCK_CTRL, 0x80U, o->lo_save);
    }
    o->stage = 0;
}
int KT_Start(KT0656M_Dev *dev, uint32_t khz, uint8_t full, uint32_t now)
{
    if (!dev || !dev->online || khz < 630000U || khz > 690000U) return -1;
    KT_Cancel(dev);
    KtOperation *o = op_for(dev);
    o->errors = dev->io_errors;
    if (KT0656M_TuneBegin(dev, (int32_t)khz, !full) != 0 || o->errors != dev->io_errors) return -3;
    o->frequency = khz; o->full = full; o->stage = 1;
    o->due = now + 2U; o->timeout = now + (full ? 500U : 180U);
    return 0;
}
int KT_Poll(KT0656M_Dev *dev, uint32_t now)
{
    KtOperation *o = op_for(dev);
    uint8_t v;
    int32_t diff;
    if (!o->stage) return -1;
    if (!reached(now, o->due)) return 0;
    if (dev->io_errors != o->errors) { KT_Cancel(dev); return -3; }
    switch (o->stage) {
    case 1:
        if (KT_ReadChecked(dev, KT0656M_REG_PLL_FSM_CTRL5, &v) != 0) break;
        if (!(v & KT0656M_PLL_FSM5_READY_MSK)) {
            if (reached(now, o->timeout)) { KT_Cancel(dev); return -2; }
            o->due = now + 1U; return 0;
        }
        if (!o->full || dev->version != KT0656M_VER_A) {
            dev->freq_khz = (int32_t)o->frequency; o->stage = 0; return 1;
        }
        (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, 0x14U, 0x14U);
        o->lo_save = KT_Read(dev, KT0656M_REG_LO_LOCK_CTRL) & 0x80U;
        (void)KT_Update(dev, KT0656M_REG_LO_LOCK_CTRL, 0x80U, 0x80U);
        v = KT_Read(dev, KT0656M_REG_LO_COARSE_SEL);
        (void)KT_Write(dev, KT0656M_REG_LO_COARSE_SEL,
                       (uint8_t)((v & 0xF8U) | ((v & 7U) >= 3U ? 7U : ((v & 7U)*2U+3U))));
        o->stage = 2; break;
    case 2:
        if (!(KT_Read(dev, KT0656M_REG_VCO_RDY) & 0x40U)) { o->stage = 5; break; }
        (void)KT_Update(dev, KT0656M_REG_PLL_FSM_CTRL5, 0x38U, 0x28U);
        (void)KT_Update(dev, KT0656M_REG_LO_BAND_CALI, 0x40U, 0x40U);
        (void)KT_Update(dev, KT0656M_REG_LO_MMD_MC, 0x3FU, 0x20U);
        (void)KT_Update(dev, KT0656M_REG_PLL_FSM_CTRL5, 0x02U, 0x02U);
        (void)KT_Update(dev, KT0656M_REG_LO_KVCO0, 0x80U, 0x80U);
        v = KT_Read(dev, KT0656M_REG_LO_VCO_BAND);
        o->band = v >= 5U ? v-5U : 0U; o->measured = 0;
        o->stage = 3; break;
    case 3:
        (void)KT_Write(dev, KT0656M_REG_LO_VCO_BAND, o->band);
        (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, 0x20U, 0);
        (void)KT_Update(dev, KT0656M_REG_PLL_FSM_CTRL5, 0x40U, 0x40U);
        o->timeout = now+50U; o->stage = 4; break;
    case 4:
        v = KT_Read(dev, KT0656M_REG_VCOCNT0);
        if (!(v & 0x80U)) {
            if (reached(now,o->timeout)) { KT_Cancel(dev); return -2; }
            break;
        }
        diff = KT_ReadVcoCnt(dev)-KT_ReadVcoFreqRef(dev);
        (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, 0x20U, 0x20U);
        if (o->measured && KT0656M_MSK_ABS(diff) >= KT0656M_MSK_ABS(o->diff) && diff <= 0) {
            if (o->band) --o->band;
            (void)KT_Write(dev, KT0656M_REG_LO_VCO_BAND, o->band); o->stage = 5;
        } else if (o->band == 255U) o->stage = 5;
        else { ++o->band; o->diff = diff; o->measured = 1; o->stage = 3; }
        break;
    case 5:
        (void)KT_Update(dev, KT0656M_REG_LO_BAND_CALI, 0x40U, 0);
        (void)KT_Update(dev, KT0656M_REG_LO_KVCO0, 0x80U, 0);
        (void)KT_Update(dev, KT0656M_REG_PLL_FSM_CTRL5, 0x02U, 0);
        v = KT_Read(dev, KT0656M_REG_PLL_RESET_EN);
        if (v & 8U) {
            o->kvco = KT_Read(dev, KT0656M_REG_LO_KVCO0);
            o->vref = o->kvco & 7U;
            (void)KT_Update(dev, KT0656M_REG_LO_KVCO1, 7U, v & 7U);
            (void)KT_Update(dev, KT0656M_REG_LO_KVCO0, 0x40U, 0x40U);
            o->due = now+10U; o->stage = 6;
        } else { o->stage = 6; o->kvco = 0xFFU; }
        break;
    case 6:
        if (o->kvco != 0xFFU) {
            (void)KT_Update(dev, KT0656M_REG_LO_KVCO0, 0x40U, o->kvco & 0x40U);
            (void)KT_Update(dev, KT0656M_REG_LO_KVCO1, 7U, o->vref);
        }
        (void)KT_Update(dev, KT0656M_REG_RESET_CTRL, 0x14U, 0U);
        (void)KT_Update(dev, KT0656M_REG_LO_LOCK_CTRL, 0x80U, o->lo_save);
        o->stage = 7; o->due = now+10U; break;
    case 7:
        if (dev->io_errors != o->errors) break;
        dev->freq_khz = (int32_t)o->frequency; o->stage = 0; return 1;
    default: KT_Cancel(dev); return -1;
    }
    if (dev->io_errors != o->errors) { KT_Cancel(dev); return -3; }
    return 0;
}

