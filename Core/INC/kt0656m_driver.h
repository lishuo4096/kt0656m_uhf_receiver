/**
 * @file    kt0656m_driver.h
 * @brief   KT0656M 无线麦克风接收机 初始化/配置驱动 (昆腾微电子)
 *
 * @note    移植来源: 厂商 SDK `KT0656M_demoboard/KT_WirelessMicRxdrv.c` (V1.15)。
 *          按本项目风格重写:
 *            - 寄存器地址/位域全部宏化, 调用处不出现裸地址;
 *            - 本板 KT1/U2 = hi2c2/0x31/right, KT2/U3 = hi2c1/0x31/left;
 *            - 保留厂商初始化与版本差异；运行期调谐使用 kt_async.h;
 *            - I2C 为短时轮询，PLL/校准等待由 KT_Poll 分步推进。
 *
 * 硬件假设(换板务必核对"板级配置"一节):
 *   - 单颗 24.576MHz 晶振(实际接 XI/XO1, XO2 悬空) → XTAL_SEL=0, XTAL1_SEL=24.576MHz
 *   - I2S 输出 96kHz: MCLK=12.288MHz, MCLK/LRCLK=128, 标准 I2S, 24bit;
 *     两片 I2S 共线: U2(I2C2) 主机/右/LR_SEL=0，U3(I2C1) 从机/左/LR_SEL=1。
 *   - DCDC 为片内电荷泵(无外部电感), 本板关闭、3.3V 直供
 *   - 中断引脚: U2_INT→PB5, U3_INT→PA12，EXTI上升沿、无内部上下拉，
 *     对应芯片 INT_EN.INT_LEVEL=0(高电平有效); 仅开 BURST 数据中断
 */
#ifndef __KT0656M_DRIVER_H
#define __KT0656M_DRIVER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ============================================================================
 * 一、寄存器地址(芯片内部 16bit 地址, 手册 4.18 "寄存器组")
 *     读写一律使用 16bit 寄存器地址(I2C_REG_ADDR_16)
 * ==========================================================================*/
/* --- 模拟/时钟/通道/SAI/中断 --- */
#define KT0656M_REG_ANA_CFG           0x0012U  /* 4.18.1  晶振选择 */
#define KT0656M_REG_ANA_CFG38         0x002DU  /* 4.18.2  DCDC_EN / VTR 监测 */
#define KT0656M_REG_CHAN_CFG0         0x0045U  /* 4.18.3  CHAN<19:12>, 单位 1kHz */
#define KT0656M_REG_CHAN_CFG1         0x0046U  /* 4.18.4  CHAN<11:4> */
#define KT0656M_REG_CHAN_CFG2         0x0047U  /* 4.18.5  CHAN<3:0> + CHAN_VALID */
#define KT0656M_REG_SAI_SLAVE_CFG     0x0050U  /* 4.18.6  SAI 从设备配置 */
#define KT0656M_REG_SAI_MASTER_CFG    0x0051U  /* 4.18.7  SAI 主设备配置 */
#define KT0656M_REG_SAI_INTERFACE_EN  0x0052U  /* 4.18.8  SAI 主/从使能 */
#define KT0656M_REG_INT_EN            0x0055U  /* 4.18.9  中断使能 */
#define KT0656M_REG_INT_FLAG          0x0059U  /* 4.18.10 中断标志(写 0 清除) */
#define KT0656M_REG_PLL_FSM_CTRL5     0x0061U  /* 4.18.11 PLL 锁定标志 */
#define KT0656M_REG_POWER_STA_CTRL1   0x007FU  /* 4.18.12 上电完成标志 */
#define KT0656M_REG_AUTOMUTE_FSM_STA  0x0088U  /* 4.18.13 自动静音状态 */
#define KT0656M_REG_ADC_CHAN0_HB      0x00C0U  /* 4.18.14 电池电压<10:8> */
#define KT0656M_REG_ADC_CHAN0_LB      0x00C1U  /* 4.18.15 电池电压<7:0> */
#define KT0656M_REG_SW_CFG0           0x0100U  /* 4.18.16 导频/SNR 静音使能 */
#define KT0656M_REG_SW_CFG8           0x0108U  /* 4.18.17 晶振选择/HLSI/扫描 */
#define KT0656M_REG_SW_CFG14          0x010EU  /* 4.18.18 AFC 自动控制使能 */
#define KT0656M_REG_MANUFACTURER_ID0  0x0192U  /* 4.18.19 CHIP_ID<15:8> = 0x4B */
#define KT0656M_REG_MANUFACTURER_ID1  0x0193U  /* 4.18.20 CHIP_ID<7:0>  = 0x54 */

/* --- RF/音频链路状态与配置 --- */
#define KT0656M_REG_TOP_CFG0          0x0200U  /* 4.18.21 ADJUST_GAIN(解调增益补偿) */
#define KT0656M_REG_TOP_CFG1          0x0201U  /* 4.18.22 RX_VOL / NBW */
#define KT0656M_REG_TOP_STATUS0       0x0209U  /* 4.18.23 PILOT / PKG_SYNC / 峰值 */
#define KT0656M_REG_TOP_STATUS1       0x020AU  /* 4.18.24 FAST_RSSI */
#define KT0656M_REG_TOP_STATUS3       0x020CU  /* 4.18.25 RSSI */
#define KT0656M_REG_TOP_STATUS4       0x020DU  /* 4.18.26 SNR */
#define KT0656M_REG_SLAVE_RSSI        0x0221U  /* 从设备 RSSI    (分集关闭时不使用) */
#define KT0656M_REG_SLAVE_FAST_RSSI   0x0222U  /* 从设备 FAST_RSSI(分集关闭时不使用) */
#define KT0656M_REG_SLAVE_SNR         0x0223U  /* 从设备 SNR     (分集关闭时不使用) */
#define KT0656M_REG_AFC_CFG0          0x0217U  /* 4.18.27 AFC_RNG */
#define KT0656M_REG_AFC_CFG1          0x0218U  /* 4.18.28 AFC_EN */
#define KT0656M_REG_AFC_STATUS0       0x0219U  /* 4.18.29 AFC 累计调节量 */
#define KT0656M_REG_AFC_STATUS1       0x021AU  /* 4.18.30 AFC 当前频偏 */
#define KT0656M_REG_ANTDIV_CFG1       0x021CU  /* 4.18.31 DIVERSITY_EN */
#define KT0656M_REG_AUDIOLINK_CFG     0x0224U  /* 4.18.32 效果器顺序/增益 */
#define KT0656M_REG_AUTOMUTE_CFG0     0x0225U  /* 4.18.33 自动静音控制 */
#define KT0656M_REG_BPSK_CFG0         0x0241U  /* 4.18.34 AUXDATA_EN / BPSK_NEW_MODE */
#define KT0656M_REG_BURST_DATAH       0x0246U  /* 4.18.35 突发模式数据<15:8> */
#define KT0656M_REG_BURST_DATAL       0x0247U  /* 4.18.36 突发模式数据<7:0> */
#define KT0656M_REG_AUX_DATA_AH       0x0248U  /* 4.18.37 顺序模式第 1 组<15:8> */
#define KT0656M_REG_AUX_DATA_AL       0x0249U  /* 4.18.38 顺序模式第 1 组<7:0> */
#define KT0656M_REG_AUX_DATA_BH       0x024AU  /* 4.18.39 顺序模式第 2 组<15:8> */
#define KT0656M_REG_AUX_DATA_BL       0x024BU  /* 4.18.40 顺序模式第 2 组<7:0> */
#define KT0656M_REG_AUX_DATA_CH       0x024CU  /* 4.18.41 顺序模式第 3 组<15:8> */
#define KT0656M_REG_AUX_DATA_CL       0x024DU  /* 4.18.42 顺序模式第 3 组<7:0> */
#define KT0656M_REG_AUX_DATA_DH       0x024EU  /* 4.18.43 顺序模式第 4 组<15:8> */
#define KT0656M_REG_AUX_DATA_DL       0x024FU  /* 4.18.44 顺序模式第 4 组<7:0> */
#define KT0656M_REG_DE_EXP_CFG        0x0256U  /* 4.18.45 去加重 / 扩展器(DRE) */
#define KT0656M_REG_EXCITER_CFG0      0x0269U  /* 4.18.67 激励器: bit7 EN(手册),
                                                  bit6:5 TUNE / bit2:0 DRIVE(原厂 SW_Exciter, 手册未公开) */
#define KT0656M_REG_EXCITER_CFG1      0x026AU  /* 4.18.68 bit6:4 奇次谐波衰减, bit2:0 偶次谐波衰减 */
#define KT0656M_REG_SQUEAL_CFG0       0x026FU  /* 4.18.66 啸叫抑制 */
/* 0x0257~0x0265 EQ, 0x0266~0x0268 ECHO: 本项目未使用, 不移植 */

/* ============================================================================
 * 二、位域宏(_POS = 起始位, _MSK = 位掩码)
 * ==========================================================================*/
/* ANA_CFG(0x12) */
#define KT0656M_ANA_CFG_XTAL_SEL_POS           7U   /* 0=XI/XO1, 1=XI/XO2 */
#define KT0656M_ANA_CFG_XTAL_SEL_MSK           (1U << 7)
/* ANA_CFG38(0x2D) */
#define KT0656M_ANA_CFG38_VTR_MONITOR_EN_POS   3U
#define KT0656M_ANA_CFG38_VTR_MONITOR_EN_MSK   (1U << 3)
#define KT0656M_ANA_CFG38_DCDC_EN_POS          2U
#define KT0656M_ANA_CFG38_DCDC_EN_MSK          (1U << 2)
/* CHAN_CFG0/1/2(0x45/0x46/0x47): CHAN = 频率(kHz) */
#define KT0656M_CHAN_CFG2_CHAN_VALID_POS       0U
#define KT0656M_CHAN_CFG2_CHAN_VALID_MSK       (1U << 0)
/* SAI_SLAVE_CFG(0x50) */
#define KT0656M_SAI_SLV_SYNC_EN_POS            6U   /* 配置同步使能位(配完自动清 0) */
#define KT0656M_SAI_SLV_SYNC_EN_MSK            (1U << 6)
#define KT0656M_SAI_SLV_STEREO_MONO_POS        5U   /* 0=单声道, 1=立体声 */
#define KT0656M_SAI_SLV_STEREO_MONO_MSK        (1U << 5)
#define KT0656M_SAI_SLV_LR_SEL_POS             4U   /* 立体声时: 0=右声道, 1=左声道 */
#define KT0656M_SAI_SLV_LR_SEL_MSK             (1U << 4)
#define KT0656M_SAI_SLV_MODE_POS               2U   /* 1=标准I2S, 2=左对齐, 3=右对齐 */
#define KT0656M_SAI_SLV_MODE_MSK               0x0CU
#define KT0656M_SAI_SLV_DSIZE_POS              0U   /* 0=16bit, 1=20bit, 2=24bit, 3=8bit */
#define KT0656M_SAI_SLV_DSIZE_MSK              0x03U
/* SAI_MASTER_CFG(0x51) */
#define KT0656M_SAI_MST_HIGH_CONST             0x10U/* 厂商固定置位(手册标注 bit4 为保留位) */
#define KT0656M_SAI_MST_LRCLK_RATIO_POS        3U   /* 0=MCLK/LRCLK=128, 1=256 */
#define KT0656M_SAI_MST_LRCLK_RATIO_MSK        (1U << 3)
#define KT0656M_SAI_MST_MCLK_SEL_POS           2U   /* 0=MCLK 12MHz 档, 1=24MHz 档(24.576M 晶振→12.288/24.576M) */
#define KT0656M_SAI_MST_MCLK_SEL_MSK           (1U << 2)
#define KT0656M_SAI_MST_MODE_POS               0U   /* 0~1=标准I2S, 2=左对齐, 3=右对齐 */
#define KT0656M_SAI_MST_MODE_MSK               0x03U
/* SAI_INTERFACE_EN(0x52) */
#define KT0656M_SAI_EN_SLAVE_POS               0U   /* 从设备使能 */
#define KT0656M_SAI_EN_SLAVE_MSK               (1U << 0)
#define KT0656M_SAI_EN_MASTER_POS              1U   /* 主设备使能 */
#define KT0656M_SAI_EN_MASTER_MSK              (1U << 1)
#define KT0656M_SAI_EN_SDOUT_OEN_POS           3U   /* 厂商置 1(手册标注 bit3 保留): SDOUT 输出使能 */
#define KT0656M_SAI_EN_SDOUT_OEN_MSK           (1U << 3)
#define KT0656M_SAI_EN_INIT_VAL                0x04U/* 厂商初始化值: 先写 0x04 复位 SAI */
/* INT_EN(0x55): 置 1 使能对应中断(默认全 0) */
#define KT0656M_INT_EN_INT_LEVEL_POS           7U   /* 0=中断输出高有效, 1=低有效 */
#define KT0656M_INT_EN_INT_LEVEL_MSK           (1U << 7)
#define KT0656M_INT_EN_BURST_POS               6U   /* 辅助数字信道收到突发数据 */
#define KT0656M_INT_EN_BURST_MSK               (1U << 6)
#define KT0656M_INT_EN_AUTOMUTE_POS            5U   /* 自动静音状态变化 */
#define KT0656M_INT_EN_AUTOMUTE_MSK            (1U << 5)
#define KT0656M_INT_EN_POWERUP_POS             4U   /* 芯片上电完成 */
#define KT0656M_INT_EN_POWERUP_MSK             (1U << 4)
/* INT_FLAG(0x59): 置 1 = 有中断, 需手动写 0 清除 */
#define KT0656M_INT_FLAG_BURST_POS             6U
#define KT0656M_INT_FLAG_BURST_MSK             (1U << 6)
#define KT0656M_INT_FLAG_AUTOMUTE_POS          5U
#define KT0656M_INT_FLAG_AUTOMUTE_MSK          (1U << 5)
#define KT0656M_INT_FLAG_POWERUP_POS           4U
#define KT0656M_INT_FLAG_POWERUP_MSK           (1U << 4)
/* PLL_FSM_CTRL5(0x61) */
#define KT0656M_PLL_FSM5_READY_POS             0U   /* 1=PLL 锁定完成 */
#define KT0656M_PLL_FSM5_READY_MSK             (1U << 0)
/* POWER_STA_CTRL1(0x7F) */
#define KT0656M_POWER_STA_FINISH_POS           0U
#define KT0656M_POWER_STA_FINISH_MSK           (1U << 0)
/* AUTOMUTE_FSM_STA(0x88) */
#define KT0656M_AUTOMUTE_STA_POS               0U
#define KT0656M_AUTOMUTE_STA_MSK               (1U << 0)
/* SW_CFG0(0x100) */
#define KT0656M_SW_CFG0_PILOT_MUTE_EN_POS      7U
#define KT0656M_SW_CFG0_PILOT_MUTE_EN_MSK      (1U << 7)
#define KT0656M_SW_CFG0_SNR_MUTE_EN_POS        5U
#define KT0656M_SW_CFG0_SNR_MUTE_EN_MSK        (1U << 5)
/* SW_CFG8(0x108) */
#define KT0656M_SW_CFG8_XTAL1_SEL_POS          7U   /* XTAL1(24/24.576MHz) 频率选择 */
#define KT0656M_SW_CFG8_XTAL1_SEL_MSK          (1U << 7)
#define KT0656M_SW_CFG8_XTAL2_SEL_POS          6U   /* XTAL2(24/24.576MHz) 频率选择 */
#define KT0656M_SW_CFG8_XTAL2_SEL_MSK          (1U << 6)
#define KT0656M_SW_CFG8_HLSI_INV_POS           5U   /* 1=反相 */
#define KT0656M_SW_CFG8_HLSI_INV_MSK           (1U << 5)
#define KT0656M_SW_CFG8_LOBAND_CALI_SCAN_EN_POS 4U
#define KT0656M_SW_CFG8_LOBAND_CALI_SCAN_EN_MSK (1U << 4)
#define KT0656M_SW_CFG8_SCAN_MODE_POS          3U   /* 0=仅扫带内, 1=带内+带外 */
#define KT0656M_SW_CFG8_SCAN_MODE_MSK          (1U << 3)
/* SW_CFG14(0x10E) */
#define KT0656M_SW_CFG14_AFC_CTRL_EN_POS       0U
#define KT0656M_SW_CFG14_AFC_CTRL_EN_MSK       (1U << 0)
#define KT0656M_SW_CFG14_ANTDIV_SW_FSM_POS     3U
#define KT0656M_SW_CFG14_ANTDIV_SW_FSM_MSK     (1U << 3)
/* TOP_CFG0(0x200) */
#define KT0656M_TOP_CFG0_ADJUST_GAIN_POS       4U   /* 0:75k 1:50k 2:37.5k 3:25k 4:20k 5:120k 6:100k(厂商表) */
#define KT0656M_TOP_CFG0_ADJUST_GAIN_MSK       0x70U
#define KT0656M_TOP_CFG0_HIGH_CONST            0x80U/* 厂商固定置位(手册未标注) */
/* TOP_CFG1(0x201) */
#define KT0656M_TOP_CFG1_NBW_POS               7U   /* 0=窄带, 1=宽带 */
#define KT0656M_TOP_CFG1_NBW_MSK               (1U << 7)
#define KT0656M_TOP_CFG1_RX_VOL_POS            0U   /* 0(静音)~31(最大) */
#define KT0656M_TOP_CFG1_RX_VOL_MSK            0x1FU
/* TOP_STATUS0(0x209) */
#define KT0656M_TOP_STA0_PILOT_DETECT_POS      7U
#define KT0656M_TOP_STA0_PILOT_DETECT_MSK      (1U << 7)
#define KT0656M_TOP_STA0_PKG_SYNC_POS          6U
#define KT0656M_TOP_STA0_PKG_SYNC_MSK          (1U << 6)
#define KT0656M_TOP_STA0_AUDIO_PEAK_POS        0U
#define KT0656M_TOP_STA0_AUDIO_PEAK_MSK        0x0FU
/* AFC_CFG0(0x217) */
#define KT0656M_AFC_RNG_POS                    6U   /* 0~3: 频偏跟踪范围 ±20/±40/±60/±90kHz(厂商用 2 = ±60kHz) */
#define KT0656M_AFC_RNG_MSK                    0xC0U
/* AFC_CFG1(0x218) */
#define KT0656M_AFC_EN_POS                     1U
#define KT0656M_AFC_EN_MSK                     (1U << 1)
/* ANTDIV_CFG1(0x21C) */
#define KT0656M_ANTDIV_EN_POS                  6U
#define KT0656M_ANTDIV_EN_MSK                  (1U << 6)
/* AUTOMUTE_CFG0(0x225) */
#define KT0656M_AUTOMUTE_MUTE_EN_POS           0U
#define KT0656M_AUTOMUTE_MUTE_EN_MSK           (1U << 0)
/* BPSK_CFG0(0x241) */
#define KT0656M_BPSK_AUXDATA_EN_POS            7U
#define KT0656M_BPSK_AUXDATA_EN_MSK            (1U << 7)
#define KT0656M_BPSK_NEW_MODE_POS              6U   /* 1=新 BPSK 控制(配套 TX=KT0646M/KT0656M) */
#define KT0656M_BPSK_NEW_MODE_MSK              (1U << 6)
/* DE_EXP_CFG(0x256): 去加重 + 动态扩展(DRE) */
#define KT0656M_DE_EXP_TC_POS                  4U   /* 扩展器整流时间常数 0~7 */
#define KT0656M_DE_EXP_TC_MSK                  0x70U
#define KT0656M_DE_EXP_DEEMPHASIS_EN_POS       3U
#define KT0656M_DE_EXP_DEEMPHASIS_EN_MSK       (1U << 3)
#define KT0656M_DE_EXP_EN_POS                  2U   /* DRE 使能 */
#define KT0656M_DE_EXP_EN_MSK                  (1U << 2)
/* EXCITER_CFG0(0x269) / EXCITER_CFG1(0x26A) */
#define KT0656M_EXCITER_EN_MSK                 (1U << 7)  /* 激励器总开关(手册 4.18.67) */
#define KT0656M_EXCITER_TUNE_MSK               0x60U      /* bit6:5 起始频率(原厂, 手册未公开) */
#define KT0656M_EXCITER_DRIVE_MSK              0x07U      /* bit2:0 驱动增益(原厂, 手册未公开) */
#define KT0656M_EXCITER_ODD_MSK                0x70U      /* bit6:4 奇次谐波衰减(手册 4.18.68) */
#define KT0656M_EXCITER_EVEN_MSK               0x07U      /* bit2:0 偶次谐波衰减(手册 4.18.68) */

/* ============================================================================
 * 三、手册未公开/局部使用的寄存器(名称取自厂商驱动注释, 只服务 tune 与 PLL 校准)
 *     正常业务代码不应直接使用本节寄存器
 * ==========================================================================*/
#define KT0656M_REG_LO_CUR            0x000DU  /* 0xCF = 6mA 偏置 */
#define KT0656M_REG_VTR_TH0           0x0010U  /* bit7 REF_VTR_VTH_SEL */
#define KT0656M_REG_DLL_CTRL          0x0015U  /* bit6 DLL_RST */
#define KT0656M_REG_LO_KVCO0          0x0016U  /* bit7 DIV128_EN, bit6 KVCO_CALI_EN, 2:0 COARSE_VREF_SEL */
#define KT0656M_REG_LO_COARSE_SEL     0x0017U  /* 2:0 COARSE/FINE_VAR_SEL */
#define KT0656M_REG_LO_KVCO1          0x0018U  /* 2:0 O_LO_KVCO_COARSE_VREF_SEL */
#define KT0656M_REG_LO_MMD_MC         0x001AU  /* 5:0 O_LO_MMD_MC */
#define KT0656M_REG_LO_BAND_CALI      0x001CU  /* bit6 LO_VCO_BAND_CALI_EN */
#define KT0656M_REG_LO_VCO_BAND       0x001EU  /* 7:0 R_LO_VCO_BAND_SEL */
#define KT0656M_REG_VTR_TH1           0x001FU  /* 6:0 R_VTR_VTH_SEL(置 0x40 → 0.4V) */
#define KT0656M_REG_IFADC_RST         0x002AU  /* bit7 IFADC_RST */
#define KT0656M_REG_LO_LOCK_CTRL      0x0030U  /* bit7 LO_LOCK_DET_PD */
#define KT0656M_REG_RESET_CTRL        0x0042U  /* bit2 DSP_RST, bit4 PLL_SDM_RST, bit5 VCOCNT_RST */
#define KT0656M_REG_SAI_SLAVE_UNLOCK  0x004DU  /* 从设备异常解锁(bit7/bit0) */
#define KT0656M_REG_RFAMP_CTRL        0x0053U  /* bit6 RFAMP_INT_EN, bit4 BPSK_PKG_SYN_INT_EN(原厂注释, 未验证) */
#define KT0656M_REG_PKG_INT_CTRL      0x0057U  /* bit4 PKG_SYNC 中断标志(写 1 清除);
                                                  手册未公开, 但原厂 CheckAUXCH() 正式使用, 与本库 CheckAuxCh 一致 */
#define KT0656M_REG_VCO_CTRL          0x005BU  /* 6:0 RF_GAIN */
#define KT0656M_REG_VCO_RDY           0x005CU  /* bit6 */
#define KT0656M_REG_VCOCNT0           0x0064U  /* bit7 I_VCOCNT_RDY, 3:0 res<19:16> */
#define KT0656M_REG_VCOCNT1           0x0065U  /* res<15:8> */
#define KT0656M_REG_VCOCNT2           0x0066U  /* res<7:0> */
#define KT0656M_REG_VCOFREQ0          0x0067U  /* 1:0 I_VCOFREQ_REF<17:16> */
#define KT0656M_REG_VCOFREQ1          0x0068U  /* I_VCOFREQ_REF<15:8> */
#define KT0656M_REG_VCOFREQ2          0x0069U  /* I_VCOFREQ_REF<7:0> */
#define KT0656M_REG_AUTOMUTE_SNR_LOW  0x0079U  /* 自动静音 SNR 低门限 */
#define KT0656M_REG_AUTOMUTE_SNR_HIGH 0x007AU  /* 自动静音 SNR 高门限 */
#define KT0656M_REG_AUTOMUTE_CFG1     0x0081U  /* bit6/5/4: fast_rssi 静音使能 */
#define KT0656M_REG_FAST_RSSI_TH      0x0082U  /* fast_rssi 静音门限 */
#define KT0656M_REG_SOFT_MUTE         0x0087U  /* bit3 AFC, bit2 PILOT, bit1 SNR 软静音 */
#define KT0656M_REG_HLSI_XTAL_STA     0x00A0U  /* 1:0 晶振状态 */
#define KT0656M_REG_SW_CFG7           0x0109U  /* PLL 噪声 / KVCO 目标值 */
#define KT0656M_REG_SW_CFG2           0x0102U  /* 1:0 最大 RF 增益档(仅 SetMaxRfGain 使用) */
#define KT0656M_REG_SW_CFG9           0x010BU  /* 固定写 0x60 */
#define KT0656M_REG_FIRMWARE_VER      0x010FU  /* 0x10=A 版本, 0x11=B 版本 */
#define KT0656M_REG_PLL_RESET_EN      0x0133U  /* bit3 I_PLL_RESET_EN, bit6 DLL_RST_EN */
#define KT0656M_REG_DLL_STA           0x0180U  /* bit3 */
#define KT0656M_REG_HLSI_CFG          0x0202U  /* bit2 SIGINV_HLSI */
#define KT0656M_REG_BPSK_CFG1         0x0243U  /* 6:4 AUX_CARRY_NUM, 3:0 CARRY_NUM_TH */
#define KT0656M_REG_BPSK_CFG2         0x0245U  /* 固定写 0x22 */
#define KT0656M_REG_AUDIO_INV         0x0255U  /* bit4 AUDIO_INV */
#define KT0656M_REG_SQUEAL_CFG1       0x0270U
#define KT0656M_REG_SQUEAL_CFG2       0x0271U
#define KT0656M_REG_SQUEAL_CFG3       0x0272U

/* ============================================================================
 * 四、板级配置(按实际硬件修改; 全部为 0/1 开关或数值)
 * ==========================================================================*/
/* --- 器件与地址 --- */
#define KT0656M_I2C_ADDR1             0x31U    /* U2 on I2C2 */
#define KT0656M_I2C_ADDR2             0x31U    /* 7bit 地址: KT2 挂 I2C2 */
#define KT0656M_DEV_NUM               2U       /* 本板 2 片 KT0656M */
/* --- 晶振(单颗 24.576MHz, 实际接 XI/XO1, XO2 悬空; FAQ #3 单晶体接法) --- */
#define KT0656M_CFG_XTAL_SEL          0U       /* 0x12 bit7 XTAL_SEL: 0=XI/XO1(本板), 1=XI/XO2 */
#define KT0656M_CFG_XTAL1_24P576M     1U       /* 0x108 bit7 XTAL1_SEL: XI/XO1 间晶体 1=24.576MHz */
#define KT0656M_CFG_XTAL2_24P576M     0U       /* 0x108 bit6 XTAL2_SEL: XO2 悬空, 保持 0 */
#define KT0656M_CFG_HLSI_INV          0U       /* 1 = HLSI 反相 */
/* --- 电源/功耗 --- */
#define KT0656M_CFG_DCDC_EN           0U       /* 片内电荷泵 DCDC(无外部电感), 本板关闭、3.3V 直供 */
#define KT0656M_CFG_BATTERY_ADC_EN    0U       /* 0 = 关电池电压 ADC */
/* --- 音频质量 --- */
#define KT0656M_CFG_DEEMPHASIS_EN     1U       /* 去加重(与发射端预加重配套) */
#define KT0656M_CFG_DRE_EN            1U       /* DRE 动态扩展 */
#define KT0656M_CFG_DE_EXP_TC         1U       /* 扩展器时间常数(厂商值 1; 手册变更记录曾建议 3) */
#define KT0656M_CFG_SQUEAL_EN         1U       /* 啸叫抑制(anti-howling) */
#define KT0656M_CFG_SQUEAL_ELIM_EN    1U       /* 0x26F bit5 啸叫抑制总使能(厂商值 1) */
#define KT0656M_CFG_SQUEAL_DET_EN     3U       /* 啸叫检测灵敏度档(厂商值 3) */
#define KT0656M_CFG_SQUEAL_FNOTCH_TH  1U       /* 陷波频点门限(厂商值 1) */
#define KT0656M_CFG_SQUEAL_N_OCTAVE   3U       /* 陷波倍频程数(厂商值 3) */
#define KT0656M_CFG_SQUEAL_FFT_R_TH   15U      /* FFT 判决门限(厂商值 15) */
#define KT0656M_CFG_SQUEAL_FRAME_NUM  0U       /* 连续帧数门限(厂商值 0) */
#define KT0656M_CFG_SQUEAL_PMAX_HI    14U      /* 峰值高门限(厂商值 14) */
#define KT0656M_CFG_SQUEAL_PMAX_LO    12U      /* 峰值低门限(厂商值 12) */
#define KT0656M_CFG_SQUEAL_FDIFF_HI   7U       /* 频率差高门限(厂商值 7) */
#define KT0656M_CFG_SQUEAL_FDIFF_LO   1U       /* 频率差低门限(厂商值 1) */
/* --- 音频激励器(0x269/0x26A): 加谐波让小扬声器听感更饱满 ---
   档位说明:
     TUNE(起始频率): 0=600Hz 1=1kHz 2=2kHz 3=3.8kHz
     DRIVE(驱动增益): 0~5 = 0/3.5/6/9/12/15dB
     ODD/EVEN(谐波衰减量): 0=-∞(不加) 1=-30dB 2=-24dB 3=-18dB 4=-12dB 5=-6dB 6=0dB
   调音原则: 偶次(温暖饱满)给得多、奇次(刺耳且落在啸叫频段)给得少 */
#define KT0656M_EXC_TUNE_600HZ      0U
#define KT0656M_EXC_TUNE_1KHZ       1U
#define KT0656M_EXC_TUNE_2KHZ       2U
#define KT0656M_EXC_TUNE_3K8HZ      3U
#define KT0656M_EXC_DRIVE_0DB       0U
#define KT0656M_EXC_DRIVE_3P5DB     1U
#define KT0656M_EXC_DRIVE_6DB       2U
#define KT0656M_EXC_DRIVE_9DB       3U
#define KT0656M_EXC_DRIVE_12DB      4U
#define KT0656M_EXC_DRIVE_15DB      5U
#define KT0656M_EXC_HARM_OFF        0U
#define KT0656M_EXC_HARM_M30DB      1U
#define KT0656M_EXC_HARM_M24DB      2U
#define KT0656M_EXC_HARM_M18DB      3U
#define KT0656M_EXC_HARM_M12DB      4U
#define KT0656M_EXC_HARM_M6DB       5U
#define KT0656M_EXC_HARM_0DB        6U
#define KT0656M_CFG_EXCITER_EN      0U       /* 激励器总开关: 0=关(芯片默认), 1=开 */
#define KT0656M_CFG_EXCITER_TUNE    KT0656M_EXC_TUNE_2KHZ    /* 起始频率 2kHz */
#define KT0656M_CFG_EXCITER_DRIVE   KT0656M_EXC_DRIVE_0DB    /* 驱动增益 0dB */
#define KT0656M_CFG_EXCITER_ODD     KT0656M_EXC_HARM_M30DB   /* 奇次 -30dB(少给) */
#define KT0656M_CFG_EXCITER_EVEN    KT0656M_EXC_HARM_M18DB   /* 偶次 -18dB(多给) */
#define KT0656M_CFG_ADJUST_GAIN       1U       /* 0:75k 1:50k 2:37.5k 3:25k 4:20k 5:120k 6:100kHz(最大频偏) */
#define KT0656M_CFG_AFC_EN            1U       /* AFC 频偏跟踪使能 */
#define KT0656M_CFG_AFC_EN_AUTO       1U       /* 1 = 由芯片自动控制 AFC(B 版本建议开) */
#define KT0656M_CFG_AFC_RNG           2U       /* 0~3 → ±20/±40/±60/±90kHz(厂商值 2 = ±60kHz) */
#define KT0656M_CFG_AUDIO_INV         0U       /* 1 = 音频反相 */
#define KT0656M_CFG_ANTDIV_EN         0U       /* 天线分集(本项目单天线, 关闭) */
#define KT0656M_CFG_PILOT_MUTE_EN     1U       /* 无导频自动静音 */
#define KT0656M_CFG_AUTOMUTE_EN       1U       /* SNR 自动静音 */
/* 0x81 6:4: 三种 RSSI 静音使能(厂商 demo 全开) */
#define KT0656M_CFG_FAST_RSSI_MUTE_EN   1U     /* 快速 RSSI 静音 */
#define KT0656M_CFG_FAST_RSSI_PD_EN     1U     /* 快速 RSSI 掉电静音 */
#define KT0656M_CFG_SUPER_RSSI_MUTE_EN  1U     /* 超强 RSSI 静音 */
#define KT0656M_CFG_VOLUME_DEFAULT    31U      /* 默认音量 0(静音)~31(最大, 即 0dB 输出) */
#define KT0656M_CFG_FREQ1_KHZ         660000U  /* KT1 默认接收频率(kHz), 与发射端频段(660±30MHz)一致 */
#define KT0656M_CFG_FREQ2_KHZ         660000U  /* KT2 默认接收频率(kHz) */
/* --- 辅助数字信道(BPSK/AUXDATA, 与发射端对码/握手用) --- */
#define KT0656M_CFG_AUXDATA_EN        1U       /* 辅助数字信道使能 */
#define KT0656M_CFG_BPSK_NEW_MODE     1U       /* 1 = 新 BPSK 控制(配 KT0646M/KT0656M 发射) */
#define KT0656M_CFG_AUX_CARRY_NUM     3U       /* 6:4 载波数(厂商值 3) */
#define KT0656M_CFG_CARRY_NUM_TH      4U       /* 3:0 载波数门限(厂商值 4) */
/* --- I2S(SAI) 输出格式开关 ---
 * KT0656M_CFG_SAI_48K16:
 *   0 = 96kHz / 24bit  (MCLK 12.288MHz, MCLK÷LRCLK=128 → 96k, 0x51=0x11)
 *   1 = 48kHz / 16bit  (MCLK 12.288MHz, MCLK÷LRCLK=256 → 48k, 0x51=0x19, 0x50 bit1:0=0)
 * 两者都保持晶振 24.576MHz 不变, 只改 0x50/0x51 的分频与字长, 不需要重新校准 PLL。 */
#define KT0656M_CFG_SAI_48K16         0U

#if (KT0656M_CFG_SAI_48K16 != 0U)
  #define KT0656M_CFG_LRCLK_RATIO     1U       /* MCLK/LRCLK: 1 = 256 → 48kHz */
  #define KT0656M_CFG_SAI_DSIZE       0U       /* 0 = 16bit */
  #define KT0656M_CFG_SAI_TAG         "48k/16b"
#else
  #define KT0656M_CFG_LRCLK_RATIO     0U       /* MCLK/LRCLK: 0 = 128 → 96kHz */
  #define KT0656M_CFG_SAI_DSIZE       2U       /* 2 = 24bit */
  #define KT0656M_CFG_SAI_TAG         "96k/24b"
#endif

/* 两片 I2S 并联: 只有一片输出 BCLK/LRCLK(MCLK 主), 另一片必须是从设备做相位同步。
 * 默认与厂商 demo(KT_WirelessMicRxdrv.c 里的 chipAI2sConfig/chipBI2sConfig)一致:
 *   主设备 → LR_SEL=0(右声道), 从设备 → LR_SEL=1(左声道)。
 * 若两片都拿 0, 两片都往右声道塞, 左声道永远没有数据。 */
#define KT0656M_CFG_DEV1_I2S_MASTER   1U       /* KT1(I2C1) 作 SAI 主设备 */
#define KT0656M_CFG_DEV2_I2S_MASTER   0U       /* KT2(I2C2) 作 SAI 从设备 */

/* 本版临时屏蔽 KT2: 设为 1 后, KT2 的**所有** I2C 访问在底层两个原语里直接返回,
 * 等于从总线上彻底消失(不做探测/初始化/改频/读状态), 上层调用链一行都不用改。
 * 想恢复 KT2 把它改回 0 即可。 */
#define KT0656M_CFG_DEV2_DISABLED     0U
#define KT0656M_CFG_SAI_MCLK_SEL      0U       /* 主设备 MCLK 档: 0 = 12MHz 档(24.576M 晶振 → 12.288MHz) */
#define KT0656M_CFG_SAI_STEREO        1U       /* 1 = 立体声输出 */
#define KT0656M_CFG_SAI_LR_MASTER     0U       /* 0x50 bit4: 0 = 右声道 */
#define KT0656M_CFG_SAI_LR_SLAVE      1U       /* 0x50 bit4: 1 = 左声道 */
#define KT0656M_CFG_SAI_MODE          1U       /* 1 = 标准 I2S, 2 = 左对齐, 3 = 右对齐 */

/* SDOUT 输出使能(0x52 bit3)。
 * 手册 4.18.8 把 bit7:2 全写成"保留", 但厂商驱动里这一位叫 i2s_pad_sdout_oen,
 * 且厂商只在【从设备】分支里置它 —— 主设备分支写的是 0x52=0x02, 不含 bit3。
 * 结果就是: 主片有 BCLK/LRCLK/MCLK, 但 SDOUT 恒低(输出管脚没使能)。
 * 这里对主设备也置位。两片各在自己那半个声道驱动 SDOUT、另一半自动高阻(手册 P15),
 * 所以两片同时置位不会对顶。 */
#define KT0656M_CFG_SAI_FORCE_SDOUT_OEN  1U
/* --- 本板中断: U2→PB5 / U3→PA12，EXTI上升沿 --- */
#define KT0656M_CFG_INT_LEVEL_HIGH    1U       /* 1 = INT 高电平有效(配 EXTI 上升沿) */
#define KT0656M_CFG_PKG_SYNC_INT_EN   0U       /* 同步码中断: 关(仅开 BURST) */
#define KT0656M_CFG_BURST_INT_EN      1U       /* 辅助信道突发数据中断使能(唯一开启的中断) */
#define KT0656M_CFG_AUTOMUTE_INT_EN   0U       /* 自动静音状态变化中断: 关(仅开 BURST) */

/* 版本号(reg 0x10F) */
#define KT0656M_VER_A                 0x10U
#define KT0656M_VER_B                 0x11U
/* 厂商标识(reg 0x192/0x193) */
#define KT0656M_CHIP_ID               0x4B54U

/* ============================================================================
 * 五、器件对象与公开 API
 * ==========================================================================*/
/* 返回码(动作类 API): 0 = 成功, 负数 = 失败原因 */
#define KT0656M_OK                    0
#define KT0656M_ERR_PARAM            (-1)      /* 入参非法/器件未就绪 */
#define KT0656M_ERR_TIMEOUT          (-2)      /* 等芯片状态位超时 */
#define KT0656M_ERR_IO               (-3)      /* I2C 读写失败 */
/* 音量范围 */
#define KT0656M_VOL_MIN               0U       /* 0 = 静音 */
#define KT0656M_VOL_MAX               31U

/**
 * @brief SAI(I2S) 输出配置
 */
typedef struct {
    uint8_t master;       /* 1 = 主设备(输出 BCLK/LRCLK/MCLK), 0 = 从设备 */
    uint8_t stereo;       /* 1 = 立体声, 0 = 单声道 */
    uint8_t left;         /* 立体声时: 1 = 左声道, 0 = 右声道 */
    uint8_t mode;         /* 1 = 标准 I2S, 2 = 左对齐, 3 = 右对齐 */
    uint8_t dsize;        /* 0 = 16bit, 1 = 20bit, 2 = 24bit, 3 = 8bit */
    uint8_t lrclk_ratio;  /* 主设备: 0 = MCLK/LRCLK=128, 1 = 256 */
    uint8_t mclk_sel;     /* 主设备: 0 = MCLK 12MHz 档, 1 = 24MHz 档 */
} KT0656M_SaiCfg;

/**
 * @brief 单片 KT0656M 器件对象(调用方只读其中的状态字段)
 */
typedef struct KT0656M_Dev {
    uint32_t io_errors;
    int8_t last_error;
    I2C_HandleTypeDef *hi2c;              /* 本片所在 I2C 句柄 */
    uint8_t            addr7;             /* 本片 7bit 从机地址 */
    uint8_t            i2s_master;        /* 板级: 本片是否作 SAI 主设备 */
    uint8_t            online;            /* 1 = PreInit 通过(芯片在位且 I2C 正常) */
    uint8_t            version;           /* KT0656M_VER_A / KT0656M_VER_B */
    int32_t            freq_khz;          /* 最近一次 Tune/FastTune 成功的频率 */
    uint8_t            volume;            /* 当前音量 0~31 */
    uint8_t            vol_before_mute;   /* 静音前的音量, 用于恢复 */
    /* --- 以下状态由 KT0656M_IrqHandler(EXTI 回调) 与 KT0656M_ProcessInt(主循环) 维护 --- */
    volatile uint8_t   irq_pending;       /* 有未处理的中断(EXTI 回调置 1) */
    volatile uint32_t  irq_cnt;           /* 累计中断次数 */
    volatile uint8_t   int_flag;          /* 最近一次读到的 0x59 原始值 */
    volatile uint8_t   burst_flag;        /* 收到过突发数据 */
    volatile uint8_t   burst_new;         /* 1 = 有未取走的新突发数据 */
    volatile uint16_t  burst_data;        /* 突发数据(手动对码/握手用) */
    volatile uint8_t   automute;          /* 0x88 自动静音状态 */
    volatile uint8_t   pkg_sync;          /* 同步码状态 */
} KT0656M_Dev;

/* ---------------------------------------------------------------------------
 * 器件实例(定义在 kt0656m_driver.c)
 * -------------------------------------------------------------------------*/
extern KT0656M_Dev g_kt1;   /* U2: I2C2 / 0x31 / right */
extern KT0656M_Dev g_kt2;   /* U3: I2C1 / 0x31 / left */

/* ---------------------------------------------------------------------------
 * Legacy value-only helpers return zero on IO failure; new code must use KT_ReadChecked.
 * -------------------------------------------------------------------------*/
uint8_t KT0656M_RegRead(const KT0656M_Dev *dev, uint16_t reg);
int8_t  KT0656M_RegWrite(KT0656M_Dev *dev, uint16_t reg, uint8_t val);
/** @brief 读-改-写: reg = (reg & ~msk) | (val & msk) */
int8_t  KT0656M_RegUpdate(KT0656M_Dev *dev, uint16_t reg, uint8_t msk, uint8_t val);

/* ---------------------------------------------------------------------------
 * 初始化流程(顺序: 上电 EN 脚拉高 → PreInit → Init → IntEnable → SetVolume → Tune)
 * -------------------------------------------------------------------------*/
/** @brief 检测芯片在位: 校验 CHIP_ID(0x4B54) + 器件版本/晶振选择基础配置。@return 1 = 在位, 0 = 不在位 */
uint8_t KT0656M_PreInit(KT0656M_Dev *dev);
/** @brief 整片上电 + 全量配置(晶振/电源/音频链路/静音/AFC/SAI 数据格式等)。@return 1 = 成功, 0 = 失败 */
uint8_t KT0656M_Init(KT0656M_Dev *dev);
/** @brief 两片一次性初始化。@return 已就绪的片数(0~KT0656M_DEV_NUM) */
int8_t  KT0656M_InitAll(void);

/* ---------------------------------------------------------------------------
 * 频率 / I2S / 增益
 * -------------------------------------------------------------------------*/
/** @brief 常规改频(带 PLL 重锁 + A 版本 VCO 带校准)。@param freq_khz 100000~1000000, 步进 50(kHz) */
int8_t  KT0656M_Tune(KT0656M_Dev *dev, int32_t freq_khz);

/* ---- 非阻塞改频: 拆成"发起 / 轮询"两步, 供状态机在定时器节拍里驱动 ----
 * 用法: KT0656M_TuneBegin() 发起 → 之后每拍(≥1ms)调 KT0656M_TunePoll():
 *         返回 0 = 还在等, 返回 1 = PLL 已锁(或该片已离线, 需按失败处理)
 *       超时由调用方按拍数自己判(本驱动不再阻塞)。
 * 注意: 用 Begin 发起的改频**只写了频点寄存器**, 不重配 SAI、不做 A 版 VCO 校准;
 *       要完整改频(换带/首次落点)仍用 KT0656M_Tune()。 */
int8_t  KT0656M_TuneBegin(KT0656M_Dev *dev, int32_t freq_khz, uint8_t scan_mode);
uint8_t KT0656M_TunePoll(const KT0656M_Dev *dev);
/** @brief 快速改频(仅扫带内, 不重做带校准, 适合相邻信道快速切换) */
int8_t  KT0656M_FastTune(KT0656M_Dev *dev, int32_t freq_khz);
/** @brief 扫频专用改频 v1(不重配 SAI) —— **已停用**, 实现保留在 .c 里作对照注释
 * int8_t  KT0656M_ScanTune(KT0656M_Dev *dev, int32_t freq_khz);
 */
/** @brief 扫频专用改频 v2: FAST TUNE 语义(带内快调 + 30ms PLL 超时 + 重建 SAI)。
 *         用途是判别"快调下 AUX DATA 能否读出"; 读到后由 ST_PAIR 走完整 Tune 落点。 */
int8_t  KT0656M_ScanTuneFast(KT0656M_Dev *dev, int32_t freq_khz);
/** @brief 按结构体配置 SAI(I2S) 输出 */
int8_t  KT0656M_SaiInit(KT0656M_Dev *dev, const KT0656M_SaiCfg *cfg);
/** @brief 按 KT0656M_CFG_SAI_xxx / KT0656M_CFG_DEVx_I2S_MASTER 配置 SAI(Tune 内部已调用) */
int8_t  KT0656M_SaiInitDefault(KT0656M_Dev *dev);
/** @brief 读回 SAI 配置寄存器 0x50/0x51/0x52(排障: 确认主从位与分频真的写进去了) */
int8_t  KT0656M_SaiReadState(const KT0656M_Dev *dev, uint8_t *r50, uint8_t *r51, uint8_t *r52);
/** @brief 运行时强制该片作主/从设备并立刻重配 SAI(排障: 确认板子上该由哪片出时钟) */
int8_t  KT0656M_SaiSetMaster(KT0656M_Dev *dev, uint8_t master);
/** @brief 设置最大 RF 增益档, 同时把当前 RF_GAIN 限制在对应档位范围内。@param sel 0~3 */
void    KT0656M_SetMaxRfGain(KT0656M_Dev *dev, uint8_t sel);

/* ---------------------------------------------------------------------------
 * 音频激励器(原厂 SW_Exciter + SetExciter 合并; Init 内部已按宏配置一次)
 * -------------------------------------------------------------------------*/
/** @brief 激励器配置。
 *  @param en       0=关 1=开(0x269 bit7)
 *  @param tune     起始频率档 0~3(600Hz/1k/2k/3.8k), 用 KT0656M_EXC_TUNE_xxx
 *  @param drive    驱动增益档 0~5(0~15dB), 用 KT0656M_EXC_DRIVE_xxx
 *  @param odd_harm 奇次谐波衰减档 0~6, 用 KT0656M_EXC_HARM_xxx
 *  @param even_harm偶次谐波衰减档 0~6, 用 KT0656M_EXC_HARM_xxx
 *  @return KT0656M_OK / KT0656M_ERR_PARAM / KT0656M_ERR_IO */
int8_t  KT0656M_Exciter_Config(KT0656M_Dev *dev, uint8_t en, uint8_t tune, uint8_t drive,
                                uint8_t odd_harm, uint8_t even_harm);
/** @brief 按 KT0656M_CFG_EXCITER_* 宏配置激励器(Init 内部已调用) */
int8_t  KT0656M_ExciterInit(KT0656M_Dev *dev);
/** @brief pkg_sync 中断使能(0x53 bit4, 原厂 Init 中被注释的 BPSK_PKG_SYN_INT_EN)。
 *  手册未记载; 依据旁证(0x53 bit6/0x133 bit5 等隐藏中断位均会拉 INT 脚)推断
 *  pkg_sync 也可能走 INT 引脚中断 —— **未经实验验证**, 仅作实验入口:
 *  开启后用示波器观察 INT 脚是否随同步码变化跳变, 确认后再接入应用层。 */
int8_t  KT0656M_PkgSyncIntEn(KT0656M_Dev *dev, uint8_t en);

/* ---------------------------------------------------------------------------
 * 音量 / 静音
 * -------------------------------------------------------------------------*/
int8_t  KT0656M_SetVolume(KT0656M_Dev *dev, uint8_t vol);  /* 0~31 */
uint8_t KT0656M_GetVolume(const KT0656M_Dev *dev);
int8_t  KT0656M_SetMute(KT0656M_Dev *dev, uint8_t mute);   /* mute=1 静音(记下当前音量), 0 恢复 */
uint8_t KT0656M_IsMuted(const KT0656M_Dev *dev);

/* ---------------------------------------------------------------------------
 * 状态读取(直接读芯片, 单位见注释)
 * -------------------------------------------------------------------------*/
uint8_t KT0656M_GetRssi(const KT0656M_Dev *dev);         /* 0x20C 慢速 RSSI, 越大信号越强 */
uint8_t KT0656M_GetFastRssi(const KT0656M_Dev *dev);     /* 0x20A 快速 RSSI */
uint8_t KT0656M_GetSnr(const KT0656M_Dev *dev);          /* 0x20D SNR, 门限见 KT0656M_CFG_* */
uint8_t KT0656M_GetAudioPeak(const KT0656M_Dev *dev);    /* 0x209 3:0 音频峰值 */
uint8_t KT0656M_GetPilot(const KT0656M_Dev *dev);        /* 1 = 检测到导频 */
uint8_t KT0656M_GetPkgSync(const KT0656M_Dev *dev);      /* 1 = 同步码有效 */
uint8_t KT0656M_GetAutomute(const KT0656M_Dev *dev);     /* 0x88 自动静音状态 */
uint8_t KT0656M_GetAfcOffset(const KT0656M_Dev *dev);    /* 0x219 AFC 累计调节量 */
uint8_t KT0656M_GetAfcCurr(const KT0656M_Dev *dev);      /* 0x21A AFC 当前频偏 */
uint8_t KT0656M_IsPllLocked(const KT0656M_Dev *dev);     /* 1 = PLL 已锁定 */
uint8_t KT0656M_IsOnline(const KT0656M_Dev *dev);        /* 1 = 芯片在位 */
uint8_t KT0656M_GetVersion(const KT0656M_Dev *dev);      /* KT0656M_VER_A / KT0656M_VER_B */
/** @brief 读电池电压 ADC 原始值(16bit, 高字节在前); 未开 ADC 时无意义 */
uint16_t KT0656M_ReadBatteryAdc(const KT0656M_Dev *dev);

/* ---------------------------------------------------------------------------
 * 中断 / 突发数据
 * -------------------------------------------------------------------------*/
/** @brief 写 INT_EN(0x55) 使能中断, 返回写入值 */
uint8_t KT0656M_IntEnable(KT0656M_Dev *dev);
/** @brief 清 INT_FLAG(0x59)。@param flags 需要清除的位(用 KT0656M_INT_FLAG_*_MSK 相或, 传 0xFF 清全部) */
int8_t  KT0656M_ClearIntFlag(KT0656M_Dev *dev, uint8_t flags);
/** @brief 读 BURST 数据(按手册要求先读高字节 0x246 再读低字节 0x247) */
void    KT0656M_ReadBurst(const KT0656M_Dev *dev, uint16_t *data);
/** @brief 读 4 组 AUX 顺序数据(0x248~0x24F, 每组高字节在前)。
 *  与发射端(kt0646m_app.c)的通道约定一一对应:
 *    aux[0]=A: Tx_Identity(16位身份, 复现频点表的种子)
 *    aux[1]=B: Vendor_Identity(私有厂商/产品 ID, 当前 0xAABB)
 *    aux[2]=C: 发射机电池电压(mV)
 *    aux[3]=D: check_sum = fold16(aux[0]+aux[1]+aux[2]), 可校验数据有效性 */
void    KT0656M_ReadAuxData(const KT0656M_Dev *dev, uint16_t aux[4]);
/** @brief 处理 0x57 同步码中断(写 1 清除), 返回同步状态 */
uint8_t KT0656M_CheckAuxCh(KT0656M_Dev *dev);
/** @brief EXTI 中断回调里调用: 只置标志, 不做 I2C(中断上下文安全) */
void    KT0656M_IrqHandler(KT0656M_Dev *dev);
/** @brief 主循环轮询调用: 处理中断标志(RSSI/突发数据/自动静音状态) */
void    KT0656M_ProcessInt(KT0656M_Dev *dev);
/** @brief A 版本周期维护: RF 中断使能刷新 + 导频/SNR 软静音刷新(建议 200ms 调用一次) */
void    KT0656M_Patch(KT0656M_Dev *dev);



#ifdef __cplusplus
}
#endif

#endif /* __KT0656M_DRIVER_H */
