/**
 * @file    kt_link_proto.h
 * @brief   KT0646M(发射机) <-> KT0656M(接收机) 单工协同协议 —— 唯一契约文件
 *
 * @note    一、这个文件解决什么问题
 *   前向链路 660MHz 是真单工(只有 TX -> RX)。要让两侧"协同"而不依赖反向链路,
 *   唯一可行的做法是: **把需要同步的状态做成双方都能独立推出的东西**。
 *   本协议用两条腿撑起这件事:
 *     1) 频点表由话筒 ID 唯一决定 => 双方算出来的表必然一致, 不需要协商;
 *     2) 当前在第几个频点、要不要静音, 由 TX 通过前向辅助通道(AUX)和突发通道
 *        (BURST)广播 => RX 只需"读懂", 不需要"回答"。
 *
 *   二、四条数据通路(全部在 660MHz 前向链路上, 无反向链路)
 *     * AUX  (辅助数字信道, 常发, ~1 秒刷新一次)
 *         aux[0] = 话筒ID     (16bit, 频点表种子, 由 96bit UID 折叠而来)
 *         aux[1] = 厂商ID     (16bit, 固定 0xAABB, 用来"认人")
 *         aux[2] = 频点索引(4bit) | 电池电压偏移(12bit, V2: mV-2750)
 *         aux[3] = 校验和     = fold16(aux[0]+aux[1]+aux[2])
 *       接收机靠 AUX 完成: 认人(VID) -> 验数据(校验和) -> 复现频点表 -> 知道当前频道
 *
 *     * BURST(突发通道, 事件触发, 16bit 一帧)
 *         帧格式: [15:12] 魔术字 0xA | [11:8] 操作码 | [7:0] 参数
 *       用于"跳频预告 / 静音预告 / 关机预告"这类必须尽快送达、且比 AUX 更频繁的事件。
 *
 *     * 导频(PILOT, 30.72kHz, 载波级)
 *         载波在 = 有一支话筒活着。这是最底层、最可靠的"活着"指示。
 *
 *     * RSSI / SNR(模拟量)
 *         用于扫频时快速筛掉空频道, 以及判定"信号是否够好"。
 *
 *   三、为什么用这套字段划分(而不是别的)
 *     * aux[0] 放 ID: 频点表种子必须是第一个能拿到的量, 否则 RX 无法复现表;
 *     * aux[1] 放 VID: 16 位完整保留, 因为"是不是我的话筒"这件事只判一次,
 *       但判错的代价很大(会去跟一支陌生话筒);
 *     * aux[2] 把频道号塞进高 4 位: 16 个频道正好 4bit; 本板锂电池为
 *       2.75~4.2V, 12bit 使用相对 2750mV 偏移，完全足够。这样**不增加帧长度**就多带了一个字段,
 *       属于零成本扩展;
 *     * aux[3] 校验和: 16bit 折叠和, 对位翻转的检出率足够(这链路误码本来就很低),
 *       比 CRC 省 ROM/RAM。
 *
 *   四、扩展方式(改这里, 两个工程各有一份**完全相同**的副本)
 *     * 要加新事件: 在 KT_LINK_OP_* 里加操作码, 0x8 以上留给自定义;
 *       参数只有一个字节, 要带更多数据就先用 BURST 发"去哪", 再用 AUX 带细节。
 *     * 要加新字段: aux[2] 的高 4 位已被频点占用, 电池还富余;
 *       真要加, 建议把 aux[3] 从"纯校验和"改成"校验和(8bit) + 扩展字段(8bit)",
 *       改完两侧必须同步更新本文件。
 *     * 要换频段: 只改 KT_LINK_BAND_* / KT_LINK_CH_NUM, 两侧自动一致。
 *
 * @warning 本文件被 **两个工程各放一份**。任何修改必须同时改两边,
 *          否则两侧算出来的频点表不同, 表现为"永远搜不到导频"。
 */

#ifndef __KT_LINK_PROTO_H
#define __KT_LINK_PROTO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 0. 协议版本
 * ==========================================================================*/
#define KT_LINK_PROTO_VER        2U

/* ============================================================================
 * 1. 频段与频点表
 *
 *    频点表由话筒ID(uid16)唯一决定, 生成规则与发射机 KT0646M_GenFreqTable()
 *    完全一致(历史原因: 那段算法原本写在发射机侧, 现在下沉到这里供两侧共用)。
 * ==========================================================================*/
#define KT_LINK_BAND_LOW_KHZ     630000UL   /* 天线可用带宽下限 */
#define KT_LINK_BAND_HIGH_KHZ    690000UL   /* 天线可用带宽上限 */
#define KT_LINK_CH_NUM           16U        /* 每支话筒的可用频道数 */
#define KT_LINK_D_MIN_KHZ        3750UL     /* 频道最小间距(≥10×180k硬限幅) */
#define KT_LINK_D_STEP_KHZ       50UL       /* 频道间距的量化步进 */
#define KT_LINK_BASE_GRID_KHZ    25UL       /* 频道表起点的量化网格 */

/* 全带盲扫步进(首次配对用)。
 * 取值依据: 接收机中频带宽约 ±200kHz, 步进 250kHz 时最坏偏心 125kHz,
 * 仍在带宽内; 再放宽就会漏掉边缘的载波。241 步扫完整个 630~690MHz。 */
#define KT_LINK_SCAN_STEP_KHZ    250UL

/* ---- 频点表(纯计算, 无状态) ---- */

/**
 * @brief  由话筒ID生成 16 点频点表
 * @param  uid16 话筒ID(必须非 0; 发射机上电时已保证)
 * @param  tbl   输出, 长度必须 >= KT_LINK_CH_NUM
 * @note   两级 UID 约束(先 base 后 d), 保证 base + 15d <= 690000 永不越界:
 *           1) 低 8 位 -> base: 在 [630000, 630000+3750] 内按 25kHz 网格滑动;
 *           2) 由 base 反算 d 上限 d_max = (690000-base)/15, 高 8 位在
 *              [D_MIN, d_max] 内按 50kHz 步进选间距。
 */
static inline void kt_link_build_table(uint16_t uid16, uint32_t tbl[KT_LINK_CH_NUM])
{
    uint32_t base_range;
    uint32_t base;
    uint32_t d_max;
    uint32_t d_span;
    uint32_t d;
    uint32_t i;

    /* 1. 低 8 位决定起点 base 在允许范围内的滑动偏移 */
    base_range = KT_LINK_BAND_HIGH_KHZ - KT_LINK_BAND_LOW_KHZ
               - (KT_LINK_CH_NUM - 1U) * KT_LINK_D_MIN_KHZ;              /* = 3750 kHz */
    base = KT_LINK_BAND_LOW_KHZ
         + ((uint32_t)(uid16 & 0xFFU) % (base_range / KT_LINK_BASE_GRID_KHZ + 1U))
         * KT_LINK_BASE_GRID_KHZ;

    /* 2. 由 base 反算间距上限, 高 8 位在 [D_MIN, d_max] 内按步进选 d */
    d_max  = (KT_LINK_BAND_HIGH_KHZ - base) / (KT_LINK_CH_NUM - 1U);
    d_span = (d_max - KT_LINK_D_MIN_KHZ) / KT_LINK_D_STEP_KHZ + 1U;
    d = KT_LINK_D_MIN_KHZ
      + ((uint32_t)(uid16 >> 8) % d_span) * KT_LINK_D_STEP_KHZ;

    /* 3. 生成频点 */
    for (i = 0U; i < KT_LINK_CH_NUM; i++) {
        tbl[i] = base + i * d;
    }
}

/**
 * @brief  默认频道索引 = 话筒ID 低 4 位
 * @note   与发射机 KT0646M_SelectFreqByUID() 完全一致;
 *         接收机读到 aux[0] 后可以用它直接算出"发射机开机在哪个点"
 */
static inline uint8_t kt_link_default_index(uint16_t uid16)
{
    return (uint8_t)(uid16 & 0x0FU);
}

/**
 * @brief  向下一个频道(发射机默认的跳频方向 = 索引递减, 到 0 回绕到 15)
 * @note   接收机"丢链后先试下一个频道"用的就是这个方向
 */
static inline uint8_t kt_link_next_down(uint8_t idx)
{
    return (uint8_t)((idx == 0U) ? (KT_LINK_CH_NUM - 1U) : (idx - 1U));
}

/** @brief 向上一个频道(留给按键向上跳/协议扩展用) */
static inline uint8_t kt_link_next_up(uint8_t idx)
{
    return (uint8_t)((idx + 1U >= KT_LINK_CH_NUM) ? 0U : (idx + 1U));
}

/* ============================================================================
 * 2. 身份标识
 * ==========================================================================*/

/** @brief 厂商/产品私有 ID。接收机用它判断"这支话筒是不是我的" */
#define KT_LINK_VID              0xAABBU

/* ============================================================================
 * 3. AUX 辅助通道字段(16bit × 4)
 *
 *     aux[0] = 话筒ID (uid16)                      —— 频点表种子
 *     aux[1] = 厂商ID (KT_LINK_VID)                —— 认人
 *     aux[2] = [15:12] 频道索引 | [11:0] 电池偏移(mV-2750)    —— 当前状态
 *     aux[3] = 校验和                               —— 数据有效性
 * ==========================================================================*/
#define KT_LINK_AUX_IDX_POS      12U
#define KT_LINK_AUX_IDX_MSK      0xF000U
#define KT_LINK_AUX_BATT_MSK     0x0FFFU
#define KT_LINK_BATT_MIN_MV      2750U
#define KT_LINK_BATT_MAX_MV      4200U
#define KT_LINK_BATT_UNKNOWN     0x0FFFU /* Missing/invalid ADC; decode as 0 mV. */

/** @brief V2: low 12 bits = mV - 2750 (0..1450); 4095 = unknown.
 * Input 0 denotes unavailable measurement. Other values clamp to 2750..4200.
 * Both ends must update together; AUX itself carries no version field. */
static inline uint16_t kt_link_aux_c(uint8_t idx, uint16_t batt_mv)
{
    uint16_t b = KT_LINK_BATT_UNKNOWN;
    if (batt_mv != 0U) {
        if (batt_mv < KT_LINK_BATT_MIN_MV) batt_mv = KT_LINK_BATT_MIN_MV;
        if (batt_mv > KT_LINK_BATT_MAX_MV) batt_mv = KT_LINK_BATT_MAX_MV;
        b = (uint16_t)(batt_mv - KT_LINK_BATT_MIN_MV);
    }
    return (uint16_t)((((uint16_t)idx << KT_LINK_AUX_IDX_POS) & KT_LINK_AUX_IDX_MSK)
                      | (b & KT_LINK_AUX_BATT_MSK));
}

/** @brief 从 aux[2] 取出频道索引 */
static inline uint8_t kt_link_aux_c_idx(uint16_t c)
{
    return (uint8_t)((c & KT_LINK_AUX_IDX_MSK) >> KT_LINK_AUX_IDX_POS);
}

/** @brief 从 aux[2] 取出电池电压(mV) */
static inline uint16_t kt_link_aux_c_batt(uint16_t c)
{
    uint16_t code = (uint16_t)(c & KT_LINK_AUX_BATT_MSK);
    if (code > KT_LINK_BATT_MAX_MV - KT_LINK_BATT_MIN_MV) return 0U;
    return (uint16_t)(code + KT_LINK_BATT_MIN_MV);
}

/**
 * @brief  16bit 折叠校验和 fold16(A+B+C)
 * @note   折叠两遍而不是一遍: 三项 16bit 相加最大 0x2FFFD, 只折一次可能仍 >0xFFFF。
 *         原文只折一次, 极端值会溢出; 这里两遍, 两侧同步, 不影响正常数据。
 */
static inline uint16_t kt_link_fold16(uint32_t v)
{
    v = (v & 0xFFFFU) + (v >> 16);
    v = (v & 0xFFFFU) + (v >> 16);
    return (uint16_t)v;
}

/** @brief 计算 aux[3] 校验和 */
static inline uint16_t kt_link_checksum(uint16_t a, uint16_t b, uint16_t c)
{
    return kt_link_fold16((uint32_t)a + (uint32_t)b + (uint32_t)c);
}

/**
 * @brief  校验一整组 AUX
 * @retval 1 = 数据可信(校验和正确 且 VID 匹配); 0 = 不可信
 */
static inline uint8_t kt_link_aux_verify(const uint16_t aux[4])
{
    if (aux[1] != KT_LINK_VID) {
        return 0U;
    }
    if (kt_link_checksum(aux[0], aux[1], aux[2]) != aux[3]) {
        return 0U;
    }
    /* 频道索引越界说明帧错位(或版本不一致), 判为不可信 */
    if (kt_link_aux_c_idx(aux[2]) >= KT_LINK_CH_NUM) {
        return 0U;
    }
    /* 话筒ID 为 0 是非法值(发射机侧会替换成 1) */
    if (aux[0] == 0U) {
        return 0U;
    }
    return 1U;
}

/* ============================================================================
 * 4. BURST 突发通道帧格式(16bit, 事件触发)
 *
 *      [15:12] 魔术字 0xA   —— 用于把"随机数据"和"合法帧"区分开
 *      [11:8]  操作码       —— 见下方 KT_LINK_OP_*
 *      [7:0]   参数         —— 见各操作码说明
 * ==========================================================================*/
#define KT_LINK_BURST_MAGIC      0x0AU
#define KT_LINK_BURST_MAGIC_POS  12U
#define KT_LINK_BURST_OP_POS     8U

/** @brief 心跳/空操作。参数 = 发送端自增序号, 仅用于让接收机确认链路活着 */
#define KT_LINK_OP_NOP           0x0U
/** @brief 跳频预告。参数 = 目标频道索引。接收机收到后应尽快切过去 */
#define KT_LINK_OP_HOP           0x1U
/** @brief 即将静音(发射机会关 PA)。参数 = 0。接收机收到后**保持在原频道不跳转** */
#define KT_LINK_OP_MUTE_ON       0x2U
/** @brief 已解除静音。参数 = 当前频道索引 */
#define KT_LINK_OP_MUTE_OFF      0x3U
/** @brief 当前频道上报(周期兜底)。参数 = 当前频道索引。
 *         接收机若因误判停在别的频道, 靠这一帧纠正 */
#define KT_LINK_OP_IDX_REPORT    0x4U
/** @brief 即将关机。参数 = 0。接收机收到后直接转"下线", 不必等超时 */
#define KT_LINK_OP_BYE           0x5U
/** @brief 广播换组(预留)。参数 = 新组号。用于将来"基站统一改号"场景 */
#define KT_LINK_OP_GROUP         0x6U
/** @brief 握手问候(预留)。参数 = 协议版本 */
#define KT_LINK_OP_HELLO         0x7U

#define KT_LINK_OP_MAX           0x7U   /* 0x8~0xF 留给自定义扩展 */

/** @brief 组一帧 BURST */
static inline uint16_t kt_link_burst_make(uint8_t op, uint8_t arg)
{
    return (uint16_t)(((uint16_t)KT_LINK_BURST_MAGIC << KT_LINK_BURST_MAGIC_POS)
                      | (((uint16_t)op & 0x0FU) << KT_LINK_BURST_OP_POS)
                      | (uint16_t)arg);
}

/** @brief 判断一帧 BURST 是否合法(魔术字匹配 且 操作码在已知范围) */
static inline uint8_t kt_link_burst_valid(uint16_t f)
{
    if (((f >> KT_LINK_BURST_MAGIC_POS) & 0x0FU) != KT_LINK_BURST_MAGIC) {
        return 0U;
    }
    if (((f >> KT_LINK_BURST_OP_POS) & 0x0FU) > KT_LINK_OP_MAX) {
        return 0U;
    }
    return 1U;
}

/** @brief 取操作码 */
static inline uint8_t kt_link_burst_op(uint16_t f)
{
    return (uint8_t)((f >> KT_LINK_BURST_OP_POS) & 0x0FU);
}

/** @brief 取参数 */
static inline uint8_t kt_link_burst_arg(uint16_t f)
{
    return (uint8_t)(f & 0xFFU);
}

#ifdef __cplusplus
}
#endif

#endif /* __KT_LINK_PROTO_H */
