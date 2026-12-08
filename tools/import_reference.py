"""One-time, checked import of the user's KT0656M reference driver (not a build step)."""
from pathlib import Path

root = Path(__file__).resolve().parents[1]
ref = root.parent / 'kt0656m_dev'
for rel in ['Core/INC/kt_link_proto.h', 'Core/INC/kt0656m_driver.h',
            'Core/SRC/kt0656m_driver.c', 'Core/INC/i2c_driver.h', 'Core/SRC/i2c_driver.c']:
    dst = root / rel
    if dst.exists():
        raise SystemExit(f'Refusing to overwrite {dst}')
    text = (ref / rel).read_text(encoding='utf-8-sig')
    if rel.endswith('kt0656m_driver.h'):
        text = text.replace('0x39U    /* 7bit 地址: KT1 挂 I2C1 */', '0x31U    /* U2 on I2C2 */')
        text = text.replace('#define KT0656M_CFG_DEV2_DISABLED     1U', '#define KT0656M_CFG_DEV2_DISABLED     0U')
        text = text.replace('/* KT1: hi2c1 / 7bit 0x39 */', '/* U2: I2C2 / 0x31 / right */')
        text = text.replace('/* KT2: hi2c2 / 7bit 0x31 */', '/* U3: I2C1 / 0x31 / left */')
        text = text.replace('    I2C_HandleTypeDef *hi2c;', '    uint32_t io_errors;\n    int8_t last_error;\n    I2C_HandleTypeDef *hi2c;')
    if rel.endswith('kt0656m_driver.c'):
        text = text.replace('.hi2c            = &hi2c1,', '.hi2c            = &hi2c2,', 1)
        pos = text.index('KT0656M_Dev g_kt2')
        text = text[:pos] + text[pos:].replace('.hi2c            = &hi2c2,', '.hi2c            = &hi2c1,', 1)
        text = text.replace('    uint8_t val = 0xFFU;', '    uint8_t val = 0U;', 1)
        text = text.replace('        s_kt_err = KT0656M_ERR_IO;\n        return 0xFFU;',
                            '        ((KT0656M_Dev *)dev)->io_errors++;\n        ((KT0656M_Dev *)dev)->last_error = KT0656M_ERR_IO;\n        s_kt_err = KT0656M_ERR_IO;\n        return 0U;')
        text = text.replace('        return KT0656M_ERR_IO;\n    }\n    return KT0656M_OK;\n}',
                            '        ((KT0656M_Dev *)dev)->io_errors++;\n        ((KT0656M_Dev *)dev)->last_error = KT0656M_ERR_IO;\n        return KT0656M_ERR_IO;\n    }\n    return KT0656M_OK;\n}', 1)
        text = text.replace('if (manuf == (uint8_t)(KT0656M_CHIP_ID >> 8)) {',
                            'if ((manuf == 0x4BU) && (KT_Read(dev, KT0656M_REG_MANUFACTURER_ID1) == 0x54U) && (s_kt_err == KT0656M_OK)) {')
        text = text.replace('    uint8_t regx;\n\n    if ((dev == 0) || (dev->online == 0U)) {',
                            '    uint8_t regx;\n    uint32_t errors = dev ? dev->io_errors : 0U;\n\n    if ((dev == 0) || (dev->online == 0U)) {', 1)
        pos = text.index('static uint8_t KT_InitOne')
        before = text[:pos]
        at = before.rfind('    return 1U;')
        before = before[:at] + before[at:].replace('    return 1U;', '    return (dev->io_errors == errors) ? 1U : 0U;', 1)
        text = before + text[pos:]
        # Correct CHAN<3:0> write mask: the field occupies bits 7:4, not 3:0.
        text = text.replace('KT0656M_REG_CHAN_CFG2, 0x0FU,', 'KT0656M_REG_CHAN_CFG2, 0xF0U,')
        text = text.replace('        return 1U;\n    }\n    return ((KT_Read(dev, KT0656M_REG_PLL_FSM_CTRL5)',
                            '        return 0U;\n    }\n    return ((KT_Read(dev, KT0656M_REG_PLL_FSM_CTRL5)')
        # Initialisation stays muted; application owns the audio gate.
        text = text.replace('(void)KT0656M_SetVolume(dev, KT0656M_CFG_VOLUME_DEFAULT);', '(void)KT0656M_SetVolume(dev, 0U);')
        text = text.replace('    /* PLL 重锁后 I2S 时钟已变, 重新配置 SAI */\n    (void)KT0656M_SaiInitDefault(dev);',
                            '    /* SAI is configured centrally after both RF devices initialise. */')
    if rel.endswith('i2c_driver.h'):
        text = text.replace('#define I2C_DRV_TIMEOUT     20U', '#define I2C_DRV_TIMEOUT     3U')
    dst.write_text(text, encoding='utf-8', newline='\n')
print('Imported 5 reference files; protocol unchanged.')
