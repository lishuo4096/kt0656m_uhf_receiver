# kt0656m_uhf_receiver

基于 **PY32F071K1BU6 + 双片 KT0656M** 的 UHF 双通道无线麦克风接收端固件，以及配套的 **Windows 原生实时 RSSI 射频调试上位机**。

- 配套发射端仓库：[lishuo4096/kt0646m_uhf_mic](https://github.com/lishuo4096/kt0646m_uhf_mic)
- 开源协议：[MIT License](LICENSE)
- 空口协议：V2（630~690 MHz，16 频点 UID 伪随机频点表，与发射端 `kt_link_proto.h` 逐字节一致）

---

## 核心特性

### 1. 双通道独立异步接收与极速盲扫（KT0656M B/A 版兼容）
- 两路独立 I²C 总线控制双片 KT0656M（CH1/U2 主机右声道 + CH2/U3 从机左声道），支持 96 kHz / 24-bit 与 48 kHz / 16-bit I²S/SAI 音频输出，ES9601 耳放 `PA4` 支持 `on / off / auto` 门控。
- **两级 `FAST_RSSI` 筛选 + 自适应底噪 + 双通道分半段并行冷扫**：
  - CH1 从 `630.00 MHz` 起扫，CH2 从 `660.00 MHz` 起扫，空频点步进约 `29~30 ms/步`（贴近 KT0656M `FastTune` 硬件极限）；
  - 实测 630~690 MHz 盲搜耗时：双通道最坏约 **`4.7 s`**（平均约 `2.5 s`），单通道最坏约 **`8.0 s`**，已绑定话筒 `RX_RECOVER` 回连约 **`0.69 s`**；
  - 内置晶振谐波杂散抑制、强载波慢导频直入 `PAIR`、`250 ms` `PAIR` 重捕保护窗、`RX_FINE` 双向收敛与旧 BURST 清除机制，全频段零漏搜。
- 2 颗 SK6812MINI-HS（`PA6` TIM3_CH1 + DMA1_CH1）独立指示各通道状态（蓝呼吸扫频、黄闪配对、绿常亮锁定、紫静音、橙闪丢锁回连、红闪故障）。
- 512 B 双页交替掉电安全 Flash 配置区（`0x0801FE00~0x0801FFFF`）。

### 2. UART4 串口 CLI（正常 `Debug` 固件）
- 波特率 **`115200 8N1`**，支持全部状态查询、扫频、定频诊断、音量/静音、I²S 切换、耳放策略、KT 寄存器只读诊断与配置落盘。
- 完整 24 项命令速查表见：[docs/rx_cli_commands.csv](docs/rx_cli_commands.csv)。

### 3. UART4 TX DMA 二进制普通 RSSI 测试模式 + Windows 实时曲线上位机（`RSSI_TEST`）
- 专为无网分环境下的天线与匹配网络调参设计：通过 `python tools/build.py --rssi-test` 编译独立固件（`dist/UHF_MIC_RX_RSSI_TEST.hex/.bin`）。
- 使用 **`DMA1_Channel2`（`DMA_CHANNEL_MAP_USART4_WR`）** 以 **`460800 8N1`** 发送 16 字节带 CRC-8 校验的紧凑二进制帧（见 [Core/INC/rssi_proto.h](Core/INC/rssi_proto.h)），采集 KT0656M **普通 `RSSI (0x020C)`** 与 `SNR (0x020D)`（非 `FAST_RSSI`），无论是否锁定均实时上报（同时保留各通道 `LOCK / SCAN / HOLD / RECOVER` 状态标志）。
- 配套 Windows 原生上位机 [dist/UHF_MIC_RSSI_Monitor.exe](dist/UHF_MIC_RSSI_Monitor.exe)（源码 [host/rssi_monitor.c](host/rssi_monitor.c)，纯 Win32/GDI 单文件 ~99 KB，免安装、零依赖）：
  - 支持 **`2 s / 5 s / 10 s / 30 s / 60 s / 120 s` 时基实时切换**与 **`15~200 ms` 采样周期在线调整**；
  - 支持 **“设基准 Δ”** 实时对比换元件前后的 `±dB` 变化、Y 轴自动/固定量程、暂停、鼠标悬停十字读数、接收机一键重扫与 Excel 兼容 CSV 导出。

---

## 目录说明

| 路径 | 说明 |
|---|---|
| `Core/` | PY32F071 接收机源码（`rx_app.c`、`kt0656m_driver.c`、`console.c`、`status_led.c`、`rx_config.c`、`kt_link_proto.h`、`rssi_proto.h`） |
| `host/` | Windows 原生实时 RSSI 调试上位机源码（`rssi_monitor.c`、`build_host.ps1`） |
| `dist/` | 预编译上位机 `UHF_MIC_RSSI_Monitor.exe` 及 RSSI 遥测测试固件 `UHF_MIC_RX_RSSI_TEST.hex/.bin` |
| `tests/` | 20 项宿主机故障注入与状态机单元测试 |
| `tools/` | `build.py`（支持正常 `Debug`、`--rssi-test`、`--amp-test`）、`test_host.py`、`verify_artifacts.py` |
| `docs/` | 串口 CLI 命令表 `rx_cli_commands.csv` 与实板验证记录 |

---

## 构建与测试

```powershell
# 1. 编译正常串口 CLI 接收机固件（输出 EIDE/build/Debug/UHF_MIC_RX.hex/.bin/.elf）
python tools/build.py

# 2. 编译 UART4 TX DMA 实时普通 RSSI 测试固件（输出 dist/UHF_MIC_RX_RSSI_TEST.hex/.bin）
python tools/build.py --rssi-test

# 3. 编译 Windows 原生 RSSI 曲线上位机（输出 dist/UHF_MIC_RSSI_Monitor.exe）
powershell -ExecutionPolicy Bypass -File host/build_host.ps1

# 4. 运行 20 项宿主机单测与镜像/向量/协议一致性校验
python tools/test_host.py
python tools/verify_artifacts.py
```

---

## 硬件引脚摘要（PY32F071K1BU6）

| 功能 | 引脚 / 外设 |
|---|---|
| CH1 (U2 主机/右声道) | I2C2 `PB6(SCL)/PB7(SDA)` AF13 (0x31)，使能 `PB9`，中断 `PB5` EXTI |
| CH2 (U3 从机/左声道) | I2C1 `PA9(SCL)/PA10(SDA)` AF6 (0x31)，使能 `PA11`，中断 `PA12` EXTI |
| 串口 UART4 | `PA0(TX)` / `PA1(RX)` AF4（正常版 `115200 8N1`，RSSI 测试版 `460800 8N1` + `DMA1_CH2`） |
| 状态灯 (2× SK6812MINI-HS) | `PA6` TIM3_CH1 + `DMA1_CH1` |
| ES9601 耳放使能 / 耳机检测 | `PA4` 推挽使能 / `PA3` 耳机插入检测 |

---

## License

本项目基于 [MIT License](LICENSE) 开源；第三方目录 `Drivers/`（PY32 HAL / CMSIS）遵循其各自原有开源协议。
