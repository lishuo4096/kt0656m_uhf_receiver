/* Native Windows Real-Time RSSI Monitor for UHF_MIC_RX RSSI_TEST Firmware.
 * Built with MinGW64 (no Python/Qt/DLL dependencies). Receives 16-byte binary
 * UART4 TX DMA frames (KT0656M ordinary RSSI 0x020C + SNR 0x020D) when locked. */
#ifndef UNICODE
#define UNICODE
#endif
#ifndef _UNICODE
#define _UNICODE
#endif
#define WIN32_LEAN_AND_MEAN
#define _WIN32_WINNT 0x0601
#include <windows.h>
#include <commctrl.h>
#include <commdlg.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "../Core/INC/rssi_proto.h"

#define MAX_SAMPLES     16384
#define UI_TIMER_ID     1
#define UI_TIMER_MS     33

/* Control IDs */
#define IDC_COMBO_PORT  101
#define IDC_BTN_REFRESH 102
#define IDC_COMBO_BAUD  103
#define IDC_BTN_CONN    104
#define IDC_COMBO_TB    105
#define IDC_COMBO_RATE  106
#define IDC_COMBO_YMAX  107
#define IDC_BTN_PAUSE   108
#define IDC_BTN_REF     109
#define IDC_BTN_CLEAR   110
#define IDC_BTN_RESCAN  111
#define IDC_BTN_EXPORT  112
#define IDC_CHK_CH1     113
#define IDC_CHK_CH2     114

typedef struct {
    double   t_sec;
    uint32_t mcu_tick;
    uint8_t  flags;
    uint8_t  ch1_rssi, ch1_snr, ch1_idx;
    uint8_t  ch2_rssi, ch2_snr, ch2_idx;
} Sample;

typedef struct {
    int valid, locked, pilot, aux, mute;
    uint8_t rssi, snr, idx, state;
    uint8_t min_v, max_v;
    int has_ref;
    uint8_t ref_v;
    double avg_v;
} ChStats;

static CRITICAL_SECTION g_cs;
static HANDLE g_serial = INVALID_HANDLE_VALUE;
static HANDLE g_thread = NULL;
static volatile LONG g_running = 0;
static volatile LONG g_connected = 0;
static LARGE_INTEGER g_qpf, g_t0;

static Sample   g_ring[MAX_SAMPLES];
static int      g_head = 0, g_count = 0;
static uint64_t g_total_frames = 0, g_crc_errors = 0, g_seq_drops = 0;
static int      g_have_seq = 0;
static uint8_t  g_last_seq = 0;
static double   g_hz_ema = 0.0, g_last_rx_t = -1.0;

static ChStats  g_ch[2];
static int      g_paused = 0;
static int      g_show_ch[2] = {1, 1};
static double   g_timebase_s = 10.0;
static int      g_y_mode = 0; /* 0=Auto, 1=120, 2=160, 3=255 */
static uint8_t  g_mcu_period_5ms = 5; /* 25 ms = 40 Hz */
static int      g_hover_x = -1, g_hover_y = -1;
static RECT     g_plot_rc = {0};

static HWND g_hwnd;
static HWND hPort, hRefresh, hBaud, hConn, hTb, hRate, hYmax;
static HWND hPause, hRef, hClear, hRescan, hExport, hChk1, hChk2;
static HFONT fUi, fBold, fBig, fMono, fSmall;
static int g_dpi = 96;

static const double kTimebases[] = {2.0, 5.0, 10.0, 30.0, 60.0, 120.0};
static const wchar_t *kTbLabels[] = {L"2 s", L"5 s", L"10 s", L"30 s", L"60 s", L"120 s"};
static const uint8_t kRates5ms[] = {3, 5, 10, 20, 40};
static const wchar_t *kRateLabels[] = {L"15ms (67Hz)", L"25ms (40Hz)", L"50ms (20Hz)", L"100ms (10Hz)", L"200ms (5Hz)"};
static const DWORD kBauds[] = {460800, 921600, 115200};
static const wchar_t *kBaudLabels[] = {L"460800", L"921600", L"115200"};
static const wchar_t *kYLabels[] = {L"Y: 自动", L"Y: 0-120", L"Y: 0-160", L"Y: 0-255"};

static int sc(int v) { return MulDiv(v, g_dpi, 96); }

static double now_sec(void)
{
    LARGE_INTEGER q;
    QueryPerformanceCounter(&q);
    return (double)(q.QuadPart - g_t0.QuadPart) / (double)g_qpf.QuadPart;
}

static void reset_stats_locked(void)
{
    for (int i = 0; i < 2; ++i) {
        int had_ref = g_ch[i].has_ref;
        uint8_t rv = g_ch[i].ref_v;
        memset(&g_ch[i], 0, sizeof(g_ch[i]));
        g_ch[i].min_v = 255;
        g_ch[i].has_ref = had_ref;
        g_ch[i].ref_v = rv;
    }
}

static void clear_data(void)
{
    EnterCriticalSection(&g_cs);
    g_head = 0; g_count = 0;
    g_total_frames = 0; g_crc_errors = 0; g_seq_drops = 0;
    g_have_seq = 0; g_hz_ema = 0.0; g_last_rx_t = -1.0;
    reset_stats_locked();
    QueryPerformanceCounter(&g_t0);
    LeaveCriticalSection(&g_cs);
}

static void send_rx_cmd(uint8_t cmd, uint8_t arg)
{
    if (!g_connected || g_serial == INVALID_HANDLE_VALUE) return;
    uint8_t pkt[RSSI_CMD_SIZE] = {
        RSSI_CMD_SYNC0, RSSI_CMD_SYNC1, cmd, arg, rssi_cmd_chk(cmd, arg)
    };
    DWORD written = 0;
    WriteFile(g_serial, pkt, sizeof(pkt), &written, NULL);
}

static void push_frame_locked(const uint8_t f[RSSI_FRAME_SIZE])
{
    double t = now_sec();
    if (g_last_rx_t >= 0.0) {
        double dt = t - g_last_rx_t;
        if (dt > 0.001 && dt < 2.0) {
            double hz = 1.0 / dt;
            g_hz_ema = (g_hz_ema <= 0.1) ? hz : (g_hz_ema * 0.85 + hz * 0.15);
        }
    }
    g_last_rx_t = t;

    uint8_t seq = f[14];
    if (g_have_seq) {
        uint8_t diff = (uint8_t)(seq - g_last_seq);
        if (diff > 1U) g_seq_drops += (uint64_t)(diff - 1U);
    }
    g_have_seq = 1; g_last_seq = seq;
    g_total_frames++;

    uint8_t flags = f[3];
    uint32_t tick = (uint32_t)f[4] | ((uint32_t)f[5] << 8) | ((uint32_t)f[6] << 16) | ((uint32_t)f[7] << 24);
    Sample s;
    s.t_sec = t;
    s.mcu_tick = tick;
    s.flags = flags;
    s.ch1_rssi = f[8];  s.ch1_snr = f[9];  s.ch1_idx = (uint8_t)(f[10] & 0x0FU);
    s.ch2_rssi = f[11]; s.ch2_snr = f[12]; s.ch2_idx = (uint8_t)(f[13] & 0x0FU);

    if (!g_paused) {
        g_ring[g_head] = s;
        g_head = (g_head + 1) % MAX_SAMPLES;
        if (g_count < MAX_SAMPLES) g_count++;
    }

    int lock[2]  = { (flags & RSSI_FLAG_CH1_LOCK) != 0,  (flags & RSSI_FLAG_CH2_LOCK) != 0 };
    int pilot[2] = { (flags & RSSI_FLAG_CH1_PILOT) != 0, (flags & RSSI_FLAG_CH2_PILOT) != 0 };
    int aux[2]   = { (flags & RSSI_FLAG_CH1_AUX) != 0,   (flags & RSSI_FLAG_CH2_AUX) != 0 };
    int mute[2]  = { (flags & RSSI_FLAG_CH1_MUTE) != 0,  (flags & RSSI_FLAG_CH2_MUTE) != 0 };
    uint8_t rv[2]  = { s.ch1_rssi, s.ch2_rssi };
    uint8_t sv[2]  = { s.ch1_snr,  s.ch2_snr  };
    uint8_t iv[2]  = { s.ch1_idx,  s.ch2_idx  };
    uint8_t stv[2] = { (uint8_t)(f[10] >> 4), (uint8_t)(f[13] >> 4) };

    for (int i = 0; i < 2; ++i) {
        g_ch[i].locked = lock[i];
        g_ch[i].pilot  = pilot[i];
        g_ch[i].aux    = aux[i];
        g_ch[i].mute   = mute[i];
        g_ch[i].valid  = 1;
        g_ch[i].rssi   = rv[i];
        g_ch[i].snr    = sv[i];
        g_ch[i].idx    = iv[i];
        g_ch[i].state  = stv[i];
        if (rv[i] < g_ch[i].min_v) g_ch[i].min_v = rv[i];
        if (rv[i] > g_ch[i].max_v) g_ch[i].max_v = rv[i];
    }
}

static DWORD WINAPI serial_thread_proc(LPVOID param)
{
    (void)param;
    uint8_t rxbuf[512];
    uint8_t frame[RSSI_FRAME_SIZE];
    int pos = 0;

    while (InterlockedCompareExchange(&g_running, 1, 1) == 1) {
        DWORD n = 0;
        if (!ReadFile(g_serial, rxbuf, sizeof(rxbuf), &n, NULL)) {
            Sleep(10);
            continue;
        }
        if (n == 0) continue;
        for (DWORD i = 0; i < n; ++i) {
            uint8_t b = rxbuf[i];
            if (pos == 0) {
                if (b == RSSI_SYNC0) frame[pos++] = b;
            } else if (pos == 1) {
                if (b == RSSI_SYNC1) frame[pos++] = b;
                else pos = (b == RSSI_SYNC0) ? 1 : 0;
            } else {
                frame[pos++] = b;
                if (pos == RSSI_FRAME_SIZE) {
                    if (frame[2] == RSSI_PROTO_VER && rssi_crc8(&frame[2], 13U) == frame[15]) {
                        EnterCriticalSection(&g_cs);
                        push_frame_locked(frame);
                        LeaveCriticalSection(&g_cs);
                        pos = 0;
                    } else {
                        EnterCriticalSection(&g_cs);
                        g_crc_errors++;
                        LeaveCriticalSection(&g_cs);
                        /* Re-scan inside current buffer for sync bytes */
                        int found = -1;
                        for (int k = 1; k < (int)RSSI_FRAME_SIZE; ++k) {
                            if (frame[k] == RSSI_SYNC0 && (k + 1 == (int)RSSI_FRAME_SIZE || frame[k + 1] == RSSI_SYNC1)) {
                                found = k; break;
                            }
                        }
                        if (found > 0) {
                            memmove(frame, frame + found, (size_t)(RSSI_FRAME_SIZE - found));
                            pos = RSSI_FRAME_SIZE - found;
                        } else {
                            pos = 0;
                        }
                    }
                }
            }
        }
    }
    return 0;
}

static void refresh_ports(void)
{
    wchar_t prev[32] = L"";
    GetWindowTextW(hPort, prev, 32);
    SendMessageW(hPort, CB_RESETCONTENT, 0, 0);
    HKEY hKey;
    int sel = 0, idx = 0;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &hKey) == ERROR_SUCCESS) {
        wchar_t name[128], val[64];
        DWORD nlen, vlen, type;
        for (DWORD i = 0; ; ++i) {
            nlen = 128; vlen = sizeof(val);
            if (RegEnumValueW(hKey, i, name, &nlen, NULL, &type, (LPBYTE)val, &vlen) != ERROR_SUCCESS) break;
            if (type == REG_SZ) {
                SendMessageW(hPort, CB_ADDSTRING, 0, (LPARAM)val);
                if (prev[0] && wcscmp(prev, val) == 0) sel = idx;
                idx++;
            }
        }
        RegCloseKey(hKey);
    }
    if (idx > 0) SendMessageW(hPort, CB_SETCURSEL, sel, 0);
}

static void disconnect_serial(void)
{
    InterlockedExchange(&g_running, 0);
    if (g_serial != INVALID_HANDLE_VALUE) {
        CancelIoEx(g_serial, NULL);
    }
    if (g_thread) {
        WaitForSingleObject(g_thread, 1000);
        CloseHandle(g_thread);
        g_thread = NULL;
    }
    if (g_serial != INVALID_HANDLE_VALUE) {
        CloseHandle(g_serial);
        g_serial = INVALID_HANDLE_VALUE;
    }
    InterlockedExchange(&g_connected, 0);
    SetWindowTextW(hConn, L"连接串口");
    EnableWindow(hPort, TRUE);
    EnableWindow(hBaud, TRUE);
}

static void connect_serial(void)
{
    wchar_t portName[32] = L"";
    GetWindowTextW(hPort, portName, 32);
    if (!portName[0]) {
        MessageBoxW(g_hwnd, L"未找到可用串口，请先插入接收机并点击“刷新”。", L"提示", MB_OK | MB_ICONWARNING);
        return;
    }
    int bIdx = (int)SendMessageW(hBaud, CB_GETCURSEL, 0, 0);
    DWORD baud = (bIdx >= 0 && bIdx < 3) ? kBauds[bIdx] : 460800;

    wchar_t fullPath[64];
    swprintf(fullPath, 64, L"\\\\.\\%ls", portName);
    HANDLE h = CreateFileW(fullPath, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        wchar_t msg[160];
        swprintf(msg, 160, L"无法打开 %ls（错误码 %lu），请确认串口未被其他软件占用。", portName, GetLastError());
        MessageBoxW(g_hwnd, msg, L"连接失败", MB_OK | MB_ICONERROR);
        return;
    }
    SetupComm(h, 16384, 2048);
    DCB dcb = {0};
    dcb.DCBlength = sizeof(dcb);
    GetCommState(h, &dcb);
    dcb.BaudRate = baud;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;
    if (!SetCommState(h, &dcb)) {
        CloseHandle(h);
        MessageBoxW(g_hwnd, L"串口参数配置失败。", L"错误", MB_OK | MB_ICONERROR);
        return;
    }
    COMMTIMEOUTS to = {0};
    to.ReadIntervalTimeout = 5;
    to.ReadTotalTimeoutMultiplier = 0;
    to.ReadTotalTimeoutConstant = 25;
    to.WriteTotalTimeoutConstant = 100;
    SetCommTimeouts(h, &to);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);

    g_serial = h;
    InterlockedExchange(&g_connected, 1);
    InterlockedExchange(&g_running, 1);
    g_thread = CreateThread(NULL, 0, serial_thread_proc, NULL, 0, NULL);
    SetWindowTextW(hConn, L"断开串口");
    EnableWindow(hPort, FALSE);
    EnableWindow(hBaud, FALSE);
    /* Sync current MCU sample period on connect */
    send_rx_cmd(RSSI_CMD_SET_PERIOD_5MS, g_mcu_period_5ms);
}

static void export_csv(void)
{
    wchar_t path[MAX_PATH] = L"rssi_capture.csv";
    OPENFILENAMEW ofn = {0};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = g_hwnd;
    ofn.lpstrFilter = L"CSV Files (*.csv)\0*.csv\0All Files (*.*)\0*.*\0";
    ofn.lpstrFile = path;
    ofn.nMaxFile = MAX_PATH;
    ofn.lpstrDefExt = L"csv";
    ofn.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST;
    if (!GetSaveFileNameW(&ofn)) return;

    FILE *fp = _wfopen(path, L"wb");
    if (!fp) {
        MessageBoxW(g_hwnd, L"无法创建 CSV 文件。", L"导出失败", MB_OK | MB_ICONERROR);
        return;
    }
    /* UTF-8 BOM for Excel */
    const uint8_t bom[3] = {0xEF, 0xBB, 0xBF};
    fwrite(bom, 1, 3, fp);
    fprintf(fp, "time_s,mcu_tick_ms,ch1_lock,ch1_idx,ch1_rssi,ch1_dbm_est,ch1_snr,ch2_lock,ch2_idx,ch2_rssi,ch2_dbm_est,ch2_snr\r\n");

    EnterCriticalSection(&g_cs);
    int start = (g_head - g_count + MAX_SAMPLES) % MAX_SAMPLES;
    for (int i = 0; i < g_count; ++i) {
        const Sample *s = &g_ring[(start + i) % MAX_SAMPLES];
        int l1 = (s->flags & RSSI_FLAG_CH1_LOCK) ? 1 : 0;
        int l2 = (s->flags & RSSI_FLAG_CH2_LOCK) ? 1 : 0;
        fprintf(fp, "%.3f,%lu,%d,%u,%u,%d,%u,%d,%u,%u,%d,%u\r\n",
            s->t_sec, (unsigned long)s->mcu_tick,
            l1, s->ch1_idx, s->ch1_rssi, (int)s->ch1_rssi - 110, s->ch1_snr,
            l2, s->ch2_idx, s->ch2_rssi, (int)s->ch2_rssi - 110, s->ch2_snr);
    }
    LeaveCriticalSection(&g_cs);
    fclose(fp);
    MessageBoxW(g_hwnd, L"CSV 数据导出完成！", L"导出成功", MB_OK | MB_ICONINFORMATION);
}

static void fill_round_rect(HDC dc, RECT r, COLORREF fill, COLORREF border, int rad)
{
    HBRUSH br = CreateSolidBrush(fill);
    HPEN pen = CreatePen(PS_SOLID, 1, border);
    HGDIOBJ ob = SelectObject(dc, br), op = SelectObject(dc, pen);
    RoundRect(dc, r.left, r.top, r.right, r.bottom, rad, rad);
    SelectObject(dc, ob); SelectObject(dc, op);
    DeleteObject(br); DeleteObject(pen);
}

static const wchar_t *rx_state_wstr(uint8_t st)
{
    static const wchar_t *const kNames[] = {
        L"PARK", L"BOOT", L"SCAN", L"FINE", L"PAIR", L"VERIFY",
        L"LOCK", L"HOLD", L"RECOVER", L"FIXED", L"OFF"
    };
    return (st <= 10U) ? kNames[st] : L"---";
}

static void draw_card(HDC dc, RECT r, int chIdx, const ChStats *st, COLORREF accent)
{
    fill_round_rect(dc, r, RGB(24, 33, 48), RGB(51, 65, 85), sc(10));
    SetBkMode(dc, TRANSPARENT);

    /* Accent left bar */
    RECT bar = {r.left + sc(2), r.top + sc(10), r.left + sc(6), r.bottom - sc(10)};
    HBRUSH ab = CreateSolidBrush(st->valid ? (st->locked ? accent : RGB(245, 158, 11)) : RGB(71, 85, 105));
    FillRect(dc, &bar, ab);
    DeleteObject(ab);

    wchar_t buf[160];
    int x = r.left + sc(16);
    int y = r.top + sc(8);

    /* Title + Live RX state badge */
    SelectObject(dc, fBold);
    SetTextColor(dc, st->locked ? accent : (st->valid ? RGB(251, 191, 36) : accent));
    if (st->valid) {
        swprintf(buf, 160, L"CH%d  %ls (%ls)", chIdx + 1,
            st->locked ? L"● 已锁定" : L"○ 未锁定", rx_state_wstr(st->state));
    } else {
        swprintf(buf, 160, L"CH%d  ○ 等待数据", chIdx + 1);
    }
    TextOutW(dc, x, y, buf, (int)wcslen(buf));

    if (st->valid) {
        SelectObject(dc, fSmall);
        SetTextColor(dc, RGB(148, 163, 184));
        swprintf(buf, 160, L"IDX:%u   SNR:%u   PILOT:%d   AUX:%d%ls",
            st->idx, st->snr, st->pilot, st->aux, st->mute ? L"  [MUTE]" : L"");
        RECT tr = {r.left + sc(175), y + sc(2), r.right - sc(12), y + sc(22)};
        DrawTextW(dc, buf, -1, &tr, DT_RIGHT | DT_SINGLELINE);
    }

    /* Big RSSI readout (always bright whenever frames arrive, locked or unlocked) */
    SelectObject(dc, fBig);
    SetTextColor(dc, st->valid ? RGB(248, 250, 252) : RGB(100, 116, 139));
    if (st->valid) {
        swprintf(buf, 160, L"RSSI %u", st->rssi);
    } else {
        wcscpy(buf, L"RSSI --");
    }
    TextOutW(dc, x, y + sc(24), buf, (int)wcslen(buf));

    /* Estimated dBm + Delta from Ref */
    SelectObject(dc, fBold);
    if (st->valid) {
        int dbm = (int)st->rssi - 110;
        SetTextColor(dc, RGB(203, 213, 225));
        swprintf(buf, 160, L"约 %d dBm", dbm);
        TextOutW(dc, x + sc(165), y + sc(32), buf, (int)wcslen(buf));

        if (st->has_ref) {
            int delta = (int)st->rssi - (int)st->ref_v;
            SetTextColor(dc, delta > 0 ? RGB(74, 222, 128) : (delta < 0 ? RGB(248, 113, 113) : RGB(250, 204, 21)));
            swprintf(buf, 160, L"Δ %+d dB (基准 %u)", delta, st->ref_v);
            TextOutW(dc, x + sc(265), y + sc(32), buf, (int)wcslen(buf));
        }
    }

    /* Bottom stats row: Max / Min / Avg */
    SelectObject(dc, fMono);
    SetTextColor(dc, RGB(148, 163, 184));
    if (st->valid && st->min_v <= st->max_v) {
        swprintf(buf, 160, L"峰值 Max: %u (%d dBm)   谷值 Min: %u   窗口均值 Avg: %.1f",
            st->max_v, (int)st->max_v - 110, st->min_v, st->avg_v);
    } else {
        wcscpy(buf, L"峰值 Max: --   谷值 Min: --   窗口均值 Avg: --");
    }
    TextOutW(dc, x, r.bottom - sc(24), buf, (int)wcslen(buf));
}

static void render_scene(HDC dc, int w, int h)
{
    /* Background */
    RECT full = {0, 0, w, h};
    HBRUSH bg = CreateSolidBrush(RGB(15, 23, 42));
    FillRect(dc, &full, bg);
    DeleteObject(bg);

    /* Toolbar strip background */
    RECT tb = {0, 0, w, sc(74)};
    HBRUSH tbr = CreateSolidBrush(RGB(22, 31, 48));
    FillRect(dc, &tb, tbr);
    DeleteObject(tbr);
    HPEN sep = CreatePen(PS_SOLID, 1, RGB(51, 65, 85));
    HGDIOBJ op = SelectObject(dc, sep);
    MoveToEx(dc, 0, sc(74), NULL); LineTo(dc, w, sc(74));
    SelectObject(dc, op); DeleteObject(sep);

    /* Snapshot samples & stats under lock */
    static Sample snap[MAX_SAMPLES];
    int n_snap = 0;
    ChStats ch_snap[2];
    uint64_t frames, crc_err, drops;
    double hz, t_now;

    EnterCriticalSection(&g_cs);
    ch_snap[0] = g_ch[0]; ch_snap[1] = g_ch[1];
    frames = g_total_frames; crc_err = g_crc_errors; drops = g_seq_drops;
    hz = g_hz_ema;
    if (g_count > 0) {
        int lastIdx = (g_head - 1 + MAX_SAMPLES) % MAX_SAMPLES;
        double t_end = g_ring[lastIdx].t_sec;
        t_now = g_paused ? t_end : now_sec();
        if (t_now - t_end > g_timebase_s * 0.25 && !g_paused) {
            /* Keep live clock scrolling smoothly when unlocked */
        }
        double t_min = t_now - g_timebase_s;
        int start = (g_head - g_count + MAX_SAMPLES) % MAX_SAMPLES;
        double sum[2] = {0, 0}; int cnt[2] = {0, 0};
        for (int i = 0; i < g_count; ++i) {
            const Sample *s = &g_ring[(start + i) % MAX_SAMPLES];
            if (s->t_sec >= t_min - 0.5) {
                snap[n_snap++] = *s;
                if (s->t_sec >= t_min) {
                    sum[0] += s->ch1_rssi; cnt[0]++;
                    sum[1] += s->ch2_rssi; cnt[1]++;
                }
            }
        }
        for (int c = 0; c < 2; ++c) ch_snap[c].avg_v = cnt[c] ? (sum[c] / cnt[c]) : ch_snap[c].rssi;
    } else {
        t_now = now_sec();
    }
    LeaveCriticalSection(&g_cs);

    /* Cards */
    int pad = sc(12);
    int card_top = sc(84);
    int card_h = sc(92);
    int card_w = (w - pad * 3) / 2;
    RECT c1 = {pad, card_top, pad + card_w, card_top + card_h};
    RECT c2 = {pad * 2 + card_w, card_top, w - pad, card_top + card_h};
    draw_card(dc, c1, 0, &ch_snap[0], RGB(34, 197, 94));
    draw_card(dc, c2, 1, &ch_snap[1], RGB(56, 189, 248));

    /* Oscilloscope plot area */
    int status_h = sc(28);
    RECT box = {pad, card_top + card_h + sc(10), w - pad, h - status_h - sc(6)};
    fill_round_rect(dc, box, RGB(11, 18, 32), RGB(51, 65, 85), sc(8));

    int ml = sc(62), mr = sc(64), mt = sc(16), mb = sc(28);
    RECT pr = {box.left + ml, box.top + mt, box.right - mr, box.bottom - mb};
    g_plot_rc = pr;
    int pw = pr.right - pr.left;
    int ph = pr.bottom - pr.top;

    if (pw > 40 && ph > 40) {
        /* Determine Y scale */
        int y_min = 0, y_max = 120;
        if (g_y_mode == 1) { y_min = 0; y_max = 120; }
        else if (g_y_mode == 2) { y_min = 0; y_max = 160; }
        else if (g_y_mode == 3) { y_min = 0; y_max = 255; }
        else {
            int lo = 255, hi = 0;
            for (int i = 0; i < n_snap; ++i) {
                if (g_show_ch[0]) {
                    if (snap[i].ch1_rssi < lo) lo = snap[i].ch1_rssi;
                    if (snap[i].ch1_rssi > hi) hi = snap[i].ch1_rssi;
                }
                if (g_show_ch[1]) {
                    if (snap[i].ch2_rssi < lo) lo = snap[i].ch2_rssi;
                    if (snap[i].ch2_rssi > hi) hi = snap[i].ch2_rssi;
                }
            }
            if (hi >= lo) {
                y_min = ((lo - 10) / 10) * 10; if (y_min < 0) y_min = 0;
                y_max = ((hi + 15) / 10) * 10; if (y_max > 255) y_max = 255;
                if (y_max - y_min < 30) { y_max = y_min + 30; if (y_max > 255) { y_max = 255; y_min = 225; } }
            }
        }

        /* Grid lines */
        SetBkMode(dc, TRANSPARENT);
        SelectObject(dc, fMono);
        HPEN gpen = CreatePen(PS_DOT, 1, RGB(30, 41, 59));
        HPEN apen = CreatePen(PS_SOLID, 1, RGB(71, 85, 105));
        SelectObject(dc, gpen);

        int y_divs = 6;
        for (int i = 0; i <= y_divs; ++i) {
            int y = pr.bottom - (ph * i) / y_divs;
            MoveToEx(dc, pr.left, y, NULL); LineTo(dc, pr.right, y);
            int val = y_min + ((y_max - y_min) * i) / y_divs;
            wchar_t lb[24];
            SetTextColor(dc, RGB(148, 163, 184));
            swprintf(lb, 24, L"%d", val);
            RECT lr = {box.left + sc(4), y - sc(8), pr.left - sc(6), y + sc(8)};
            DrawTextW(dc, lb, -1, &lr, DT_RIGHT | DT_SINGLELINE);
            swprintf(lb, 24, L"%ddBm", val - 110);
            RECT rr = {pr.right + sc(6), y - sc(8), box.right - sc(4), y + sc(8)};
            DrawTextW(dc, lb, -1, &rr, DT_LEFT | DT_SINGLELINE);
        }

        int x_divs = 10;
        for (int i = 0; i <= x_divs; ++i) {
            int x = pr.left + (pw * i) / x_divs;
            MoveToEx(dc, x, pr.top, NULL); LineTo(dc, x, pr.bottom);
            if (i % 2 == 0) {
                double rel = -g_timebase_s * (double)(x_divs - i) / (double)x_divs;
                wchar_t tb_lbl[24];
                if (i == x_divs) wcscpy(tb_lbl, L"0s");
                else swprintf(tb_lbl, 24, g_timebase_s < 10.0 ? L"%.1fs" : L"%.0fs", rel);
                SetTextColor(dc, RGB(148, 163, 184));
                RECT xr = {x - sc(28), pr.bottom + sc(4), x + sc(28), box.bottom - sc(2)};
                DrawTextW(dc, tb_lbl, -1, &xr, DT_CENTER | DT_SINGLELINE);
            }
        }
        SelectObject(dc, apen);
        MoveToEx(dc, pr.left, pr.top, NULL); LineTo(dc, pr.left, pr.bottom); LineTo(dc, pr.right, pr.bottom);
        DeleteObject(gpen); DeleteObject(apen);

        /* Clip to plot rect */
        HRGN clip = CreateRectRgn(pr.left, pr.top, pr.right + 1, pr.bottom + 1);
        SelectClipRgn(dc, clip);

        /* Reference dashed baselines */
        const COLORREF ref_cols[2] = {RGB(217, 119, 6), RGB(234, 179, 8)};
        for (int c = 0; c < 2; ++c) {
            if (g_show_ch[c] && ch_snap[c].has_ref) {
                int ry = pr.bottom - (int)(((double)(ch_snap[c].ref_v - y_min) / (double)(y_max - y_min)) * ph);
                HPEN rpen = CreatePen(PS_DASH, 1, ref_cols[c]);
                SelectObject(dc, rpen);
                MoveToEx(dc, pr.left, ry, NULL); LineTo(dc, pr.right, ry);
                DeleteObject(rpen);
            }
        }

        /* Curves for CH1 and CH2 */
        const COLORREF cols[2] = {RGB(34, 197, 94), RGB(56, 189, 248)};
        double t_left = t_now - g_timebase_s;
        for (int c = 0; c < 2; ++c) {
            if (!g_show_ch[c]) continue;
            HPEN cpen = CreatePen(PS_SOLID, sc(2), cols[c]);
            SelectObject(dc, cpen);
            int drawing = 0;
            double prev_t = -1e9;
            for (int i = 0; i < n_snap; ++i) {
                uint8_t val = (c == 0) ? snap[i].ch1_rssi : snap[i].ch2_rssi;
                int x = pr.left + (int)(((snap[i].t_sec - t_left) / g_timebase_s) * pw);
                int y = pr.bottom - (int)(((double)(val - y_min) / (double)(y_max - y_min)) * ph);
                if (!drawing || (snap[i].t_sec - prev_t) > 0.6) {
                    MoveToEx(dc, x, y, NULL);
                    drawing = 1;
                } else {
                    LineTo(dc, x, y);
                }
                prev_t = snap[i].t_sec;
            }
            DeleteObject(cpen);
        }

        /* Hover crosshair & exact tooltip */
        if (g_hover_x >= pr.left && g_hover_x <= pr.right && g_hover_y >= pr.top && g_hover_y <= pr.bottom && n_snap > 0) {
            double target_t = t_left + ((double)(g_hover_x - pr.left) / (double)pw) * g_timebase_s;
            int best = -1; double best_d = 1e9;
            for (int i = 0; i < n_snap; ++i) {
                double d = fabs(snap[i].t_sec - target_t);
                if (d < best_d) { best_d = d; best = i; }
            }
            if (best >= 0 && best_d < g_timebase_s * 0.05) {
                int hx = pr.left + (int)(((snap[best].t_sec - t_left) / g_timebase_s) * pw);
                HPEN hpen = CreatePen(PS_SOLID, 1, RGB(148, 163, 184));
                SelectObject(dc, hpen);
                MoveToEx(dc, hx, pr.top, NULL); LineTo(dc, hx, pr.bottom);
                DeleteObject(hpen);

                wchar_t tip[160];
                swprintf(tip, 160, L"t=%.2fs  |  CH1:%u (%ddBm, SNR %u)  |  CH2:%u (%ddBm, SNR %u)",
                    snap[best].t_sec - t_now,
                    snap[best].ch1_rssi, (int)snap[best].ch1_rssi - 110, snap[best].ch1_snr,
                    snap[best].ch2_rssi, (int)snap[best].ch2_rssi - 110, snap[best].ch2_snr);
                RECT tr = {pr.left + sc(8), pr.top + sc(6), pr.left + sc(520), pr.top + sc(28)};
                fill_round_rect(dc, tr, RGB(30, 41, 59), RGB(100, 116, 139), sc(4));
                SetTextColor(dc, RGB(248, 250, 252));
                SelectObject(dc, fMono);
                RECT tr_in = {tr.left + sc(8), tr.top + sc(3), tr.right - sc(4), tr.bottom - sc(2)};
                DrawTextW(dc, tip, -1, &tr_in, DT_LEFT | DT_SINGLELINE);
            }
        }

        SelectClipRgn(dc, NULL);
        DeleteObject(clip);

        /* Placeholder hint when idle */
        if (n_snap == 0) {
            SelectObject(dc, fBold);
            SetTextColor(dc, RGB(100, 116, 139));
            const wchar_t *hint = g_connected
                ? L"已连接串口 — 等待接收机普通 RSSI (0x020C) 二进制数据帧..."
                : L"请选择接收机串口 (460800 8N1) 并点击“连接串口”";
            DrawTextW(dc, hint, -1, &pr, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        }
    }

    /* Bottom status bar */
    RECT sb = {0, h - status_h, w, h};
    HBRUSH sbr = CreateSolidBrush(RGB(22, 31, 48));
    FillRect(dc, &sb, sbr); DeleteObject(sbr);
    SetBkMode(dc, TRANSPARENT);
    SelectObject(dc, fMono);
    SetTextColor(dc, RGB(148, 163, 184));
    wchar_t sline[256];
    swprintf(sline, 256,
        L"  状态: %ls  |  帧率: %.1f Hz  |  总帧数: %llu  |  CRC错: %llu  |  丢帧: %llu  |  时基: %.0fs  |  寄存器: 普通RSSI(0x020C) UART4 TX DMA",
        g_connected ? (g_paused ? L"已连接 [暂停]" : L"已连接 [采集中]") : L"未连接",
        g_connected ? hz : 0.0,
        (unsigned long long)frames, (unsigned long long)crc_err, (unsigned long long)drops,
        g_timebase_s);
    RECT sbi = {sc(6), h - status_h + sc(6), w - sc(6), h - sc(4)};
    DrawTextW(dc, sline, -1, &sbi, DT_LEFT | DT_SINGLELINE);
}

static void layout_controls(int w)
{
    (void)w;
    int y1 = sc(8), h1 = sc(26);
    int y2 = sc(40), h2 = sc(26);
    int x = sc(12);

    MoveWindow(hPort,    x, y1, sc(92),  sc(200), TRUE); x += sc(98);
    MoveWindow(hRefresh, x, y1, sc(54),  h1,      TRUE); x += sc(60);
    MoveWindow(hBaud,    x, y1, sc(82),  sc(140), TRUE); x += sc(88);
    MoveWindow(hConn,    x, y1, sc(88),  h1,      TRUE); x += sc(98);
    MoveWindow(hTb,      x, y1, sc(76),  sc(180), TRUE); x += sc(82);
    MoveWindow(hRate,    x, y1, sc(114), sc(180), TRUE); x += sc(120);
    MoveWindow(hYmax,    x, y1, sc(92),  sc(160), TRUE);

    x = sc(12);
    MoveWindow(hPause,   x, y2, sc(72),  h2, TRUE); x += sc(78);
    MoveWindow(hRef,     x, y2, sc(86),  h2, TRUE); x += sc(92);
    MoveWindow(hClear,   x, y2, sc(80),  h2, TRUE); x += sc(86);
    MoveWindow(hRescan,  x, y2, sc(88),  h2, TRUE); x += sc(94);
    MoveWindow(hExport,  x, y2, sc(84),  h2, TRUE); x += sc(98);
    MoveWindow(hChk1,    x, y2, sc(74),  h2, TRUE); x += sc(80);
    MoveWindow(hChk2,    x, y2, sc(74),  h2, TRUE);
}

static LRESULT CALLBACK wnd_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp)
{
    switch (msg) {
    case WM_CREATE: {
        hPort    = CreateWindowW(L"COMBOBOX", NULL, WS_CHILD|WS_VISIBLE|CBS_DROPDOWNLIST|WS_VSCROLL, 0,0,0,0, hwnd, (HMENU)IDC_COMBO_PORT, NULL, NULL);
        hRefresh = CreateWindowW(L"BUTTON", L"刷新", WS_CHILD|WS_VISIBLE|BS_PUSHBUTTON, 0,0,0,0, hwnd, (HMENU)IDC_BTN_REFRESH, NULL, NULL);
        hBaud    = CreateWindowW(L"COMBOBOX", NULL, WS_CHILD|WS_VISIBLE|CBS_DROPDOWNLIST, 0,0,0,0, hwnd, (HMENU)IDC_COMBO_BAUD, NULL, NULL);
        hConn    = CreateWindowW(L"BUTTON", L"连接串口", WS_CHILD|WS_VISIBLE|BS_PUSHBUTTON, 0,0,0,0, hwnd, (HMENU)IDC_BTN_CONN, NULL, NULL);
        hTb      = CreateWindowW(L"COMBOBOX", NULL, WS_CHILD|WS_VISIBLE|CBS_DROPDOWNLIST, 0,0,0,0, hwnd, (HMENU)IDC_COMBO_TB, NULL, NULL);
        hRate    = CreateWindowW(L"COMBOBOX", NULL, WS_CHILD|WS_VISIBLE|CBS_DROPDOWNLIST, 0,0,0,0, hwnd, (HMENU)IDC_COMBO_RATE, NULL, NULL);
        hYmax    = CreateWindowW(L"COMBOBOX", NULL, WS_CHILD|WS_VISIBLE|CBS_DROPDOWNLIST, 0,0,0,0, hwnd, (HMENU)IDC_COMBO_YMAX, NULL, NULL);

        hPause   = CreateWindowW(L"BUTTON", L"暂停", WS_CHILD|WS_VISIBLE|BS_PUSHBUTTON, 0,0,0,0, hwnd, (HMENU)IDC_BTN_PAUSE, NULL, NULL);
        hRef     = CreateWindowW(L"BUTTON", L"设基准 Δ", WS_CHILD|WS_VISIBLE|BS_PUSHBUTTON, 0,0,0,0, hwnd, (HMENU)IDC_BTN_REF, NULL, NULL);
        hClear   = CreateWindowW(L"BUTTON", L"清空曲线", WS_CHILD|WS_VISIBLE|BS_PUSHBUTTON, 0,0,0,0, hwnd, (HMENU)IDC_BTN_CLEAR, NULL, NULL);
        hRescan  = CreateWindowW(L"BUTTON", L"接收机重扫", WS_CHILD|WS_VISIBLE|BS_PUSHBUTTON, 0,0,0,0, hwnd, (HMENU)IDC_BTN_RESCAN, NULL, NULL);
        hExport  = CreateWindowW(L"BUTTON", L"导出 CSV", WS_CHILD|WS_VISIBLE|BS_PUSHBUTTON, 0,0,0,0, hwnd, (HMENU)IDC_BTN_EXPORT, NULL, NULL);
        hChk1    = CreateWindowW(L"BUTTON", L"显示CH1", WS_CHILD|WS_VISIBLE|BS_AUTOCHECKBOX, 0,0,0,0, hwnd, (HMENU)IDC_CHK_CH1, NULL, NULL);
        hChk2    = CreateWindowW(L"BUTTON", L"显示CH2", WS_CHILD|WS_VISIBLE|BS_AUTOCHECKBOX, 0,0,0,0, hwnd, (HMENU)IDC_CHK_CH2, NULL, NULL);

        HWND ctrls[] = {hPort, hRefresh, hBaud, hConn, hTb, hRate, hYmax, hPause, hRef, hClear, hRescan, hExport, hChk1, hChk2};
        for (unsigned i = 0; i < sizeof(ctrls)/sizeof(ctrls[0]); ++i)
            SendMessageW(ctrls[i], WM_SETFONT, (WPARAM)fUi, TRUE);

        for (int i = 0; i < 3; ++i) SendMessageW(hBaud, CB_ADDSTRING, 0, (LPARAM)kBaudLabels[i]);
        SendMessageW(hBaud, CB_SETCURSEL, 0, 0);
        for (int i = 0; i < 6; ++i) SendMessageW(hTb, CB_ADDSTRING, 0, (LPARAM)kTbLabels[i]);
        SendMessageW(hTb, CB_SETCURSEL, 2, 0); /* 10s default */
        for (int i = 0; i < 5; ++i) SendMessageW(hRate, CB_ADDSTRING, 0, (LPARAM)kRateLabels[i]);
        SendMessageW(hRate, CB_SETCURSEL, 1, 0); /* 25ms default */
        for (int i = 0; i < 4; ++i) SendMessageW(hYmax, CB_ADDSTRING, 0, (LPARAM)kYLabels[i]);
        SendMessageW(hYmax, CB_SETCURSEL, 0, 0);

        SendMessageW(hChk1, BM_SETCHECK, BST_CHECKED, 0);
        SendMessageW(hChk2, BM_SETCHECK, BST_CHECKED, 0);
        refresh_ports();
        SetTimer(hwnd, UI_TIMER_ID, UI_TIMER_MS, NULL);
        return 0;
    }
    case WM_SIZE:
        layout_controls(LOWORD(lp));
        InvalidateRect(hwnd, NULL, FALSE);
        return 0;
    case WM_CTLCOLORSTATIC: {
        HDC hdc = (HDC)wp;
        SetTextColor(hdc, RGB(226, 232, 240));
        SetBkColor(hdc, RGB(22, 31, 48));
        static HBRUSH sbr = NULL;
        if (!sbr) sbr = CreateSolidBrush(RGB(22, 31, 48));
        return (LRESULT)sbr;
    }
    case WM_COMMAND: {
        int id = LOWORD(wp), code = HIWORD(wp);
        if (id == IDC_BTN_REFRESH && code == BN_CLICKED) refresh_ports();
        else if (id == IDC_BTN_CONN && code == BN_CLICKED) {
            if (g_connected) disconnect_serial(); else connect_serial();
        } else if (id == IDC_COMBO_TB && code == CBN_SELCHANGE) {
            int idx = (int)SendMessageW(hTb, CB_GETCURSEL, 0, 0);
            if (idx >= 0 && idx < 6) g_timebase_s = kTimebases[idx];
        } else if (id == IDC_COMBO_RATE && code == CBN_SELCHANGE) {
            int idx = (int)SendMessageW(hRate, CB_GETCURSEL, 0, 0);
            if (idx >= 0 && idx < 5) {
                g_mcu_period_5ms = kRates5ms[idx];
                send_rx_cmd(RSSI_CMD_SET_PERIOD_5MS, g_mcu_period_5ms);
            }
        } else if (id == IDC_COMBO_YMAX && code == CBN_SELCHANGE) {
            int idx = (int)SendMessageW(hYmax, CB_GETCURSEL, 0, 0);
            if (idx >= 0 && idx < 4) g_y_mode = idx;
        } else if (id == IDC_BTN_PAUSE && code == BN_CLICKED) {
            g_paused = !g_paused;
            SetWindowTextW(hPause, g_paused ? L"继续" : L"暂停");
        } else if (id == IDC_BTN_REF && code == BN_CLICKED) {
            EnterCriticalSection(&g_cs);
            for (int c = 0; c < 2; ++c) {
                if (g_ch[c].valid) { g_ch[c].has_ref = 1; g_ch[c].ref_v = g_ch[c].rssi; }
            }
            LeaveCriticalSection(&g_cs);
        } else if (id == IDC_BTN_CLEAR && code == BN_CLICKED) {
            clear_data();
        } else if (id == IDC_BTN_RESCAN && code == BN_CLICKED) {
            send_rx_cmd(RSSI_CMD_RESCAN, 0);
        } else if (id == IDC_BTN_EXPORT && code == BN_CLICKED) {
            export_csv();
        } else if (id == IDC_CHK_CH1 && code == BN_CLICKED) {
            g_show_ch[0] = (SendMessageW(hChk1, BM_GETCHECK, 0, 0) == BST_CHECKED);
        } else if (id == IDC_CHK_CH2 && code == BN_CLICKED) {
            g_show_ch[1] = (SendMessageW(hChk2, BM_GETCHECK, 0, 0) == BST_CHECKED);
        }
        InvalidateRect(hwnd, NULL, FALSE);
        return 0;
    }
    case WM_MOUSEMOVE:
        g_hover_x = (int)(short)LOWORD(lp);
        g_hover_y = (int)(short)HIWORD(lp);
        return 0;
    case WM_TIMER:
        if (wp == UI_TIMER_ID) InvalidateRect(hwnd, NULL, FALSE);
        return 0;
    case WM_ERASEBKGND:
        return 1;
    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC dc = BeginPaint(hwnd, &ps);
        RECT rc; GetClientRect(hwnd, &rc);
        int w = rc.right - rc.left, h = rc.bottom - rc.top;
        if (w > 0 && h > 0) {
            HDC mem = CreateCompatibleDC(dc);
            HBITMAP bmp = CreateCompatibleBitmap(dc, w, h);
            HGDIOBJ old = SelectObject(mem, bmp);
            render_scene(mem, w, h);
            BitBlt(dc, 0, 0, w, h, mem, 0, 0, SRCCOPY);
            SelectObject(mem, old);
            DeleteObject(bmp);
            DeleteDC(mem);
        }
        EndPaint(hwnd, &ps);
        return 0;
    }
    case WM_DESTROY:
        KillTimer(hwnd, UI_TIMER_ID);
        disconnect_serial();
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

int WINAPI wWinMain(HINSTANCE hInst, HINSTANCE hPrev, LPWSTR lpCmd, int nShow)
{
    (void)hPrev; (void)lpCmd;
    SetProcessDPIAware();
    InitializeCriticalSection(&g_cs);
    QueryPerformanceFrequency(&g_qpf);
    QueryPerformanceCounter(&g_t0);
    reset_stats_locked();

    HDC sdc = GetDC(NULL);
    g_dpi = GetDeviceCaps(sdc, LOGPIXELSX);
    ReleaseDC(NULL, sdc);

    fUi    = CreateFontW(-sc(13), 0,0,0, FW_NORMAL,   0,0,0, DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0, L"Microsoft YaHei UI");
    fBold  = CreateFontW(-sc(14), 0,0,0, FW_SEMIBOLD, 0,0,0, DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0, L"Microsoft YaHei UI");
    fBig   = CreateFontW(-sc(26), 0,0,0, FW_BOLD,     0,0,0, DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0, L"Segoe UI");
    fMono  = CreateFontW(-sc(12), 0,0,0, FW_NORMAL,   0,0,0, DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0, L"Consolas");
    fSmall = CreateFontW(-sc(12), 0,0,0, FW_NORMAL,   0,0,0, DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0, L"Microsoft YaHei UI");

    INITCOMMONCONTROLSEX icc = {sizeof(icc), ICC_STANDARD_CLASSES};
    InitCommonControlsEx(&icc);

    WNDCLASSW wc = {0};
    wc.lpfnWndProc = wnd_proc;
    wc.hInstance = hInst;
    wc.hCursor = LoadCursorW(NULL, IDC_ARROW);
    wc.lpszClassName = L"UHF_MIC_RSSI_Monitor";
    RegisterClassW(&wc);

    g_hwnd = CreateWindowW(wc.lpszClassName, L"UHF MIC · 接收机实时 RSSI 射频调试仪 (UART4 DMA)",
        WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
        CW_USEDEFAULT, CW_USEDEFAULT, sc(1020), sc(640),
        NULL, NULL, hInst, NULL);
    ShowWindow(g_hwnd, nShow);
    UpdateWindow(g_hwnd);

    MSG msg;
    while (GetMessageW(&msg, NULL, 0, 0) > 0) {
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
    DeleteCriticalSection(&g_cs);
    return 0;
}
