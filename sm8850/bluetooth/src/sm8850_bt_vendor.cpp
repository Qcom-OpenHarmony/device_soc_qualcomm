/*
 * Copyright (c) 2026 OnePlus Pad 3 Pro OpenHarmony Port
 * SPDX-License-Identifier: Apache-2.0
 *
 * OpenHarmony 7.0 Bluetooth HCI Vendor Library (libbt_vendor.z.so)
 * for Qualcomm SM8850 / WCN786x (Brahma) Bluetooth 6.0 over GENI HS-UART (/dev/ttyHS0).
 */

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "hdf_log.h"

#ifdef LOG_DOMAIN
#undef LOG_DOMAIN
#endif
#define LOG_DOMAIN 0xD000105

#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "sm8850_bt_vendor"

extern "C" {

typedef enum {
    HCI_CMD,
    HCI_EVT,
    HCI_ACL_OUT,
    HCI_ACL_IN,
    HCI_MAX_CHANNEL
} hci_channels_t;

typedef enum {
    BTC_OP_RESULT_SUCCESS,
    BTC_OP_RESULT_FAIL,
} BtOpResultT;

typedef enum {
    BT_OP_POWER_ON,
    BT_OP_POWER_OFF,
    BT_OP_HCI_CHANNEL_OPEN,
    BT_OP_HCI_CHANNEL_CLOSE,
    BT_OP_INIT,
    BT_OP_GET_LPM_TIMER,
    BT_OP_LPM_ENABLE,
    BT_OP_LPM_DISABLE,
    BT_OP_WAKEUP_LOCK,
    BT_OP_WAKEUP_UNLOCK,
    BT_OP_EVENT_CALLBACK
} BtOpcodeT;

typedef void (*InitCallback)(BtOpResultT result);
typedef void *(*MallocCallback)(int size);
typedef void (*FreeCallback)(void *buf);
typedef size_t (*CmdXmitCallback)(uint16_t opcode, void *pBuf);

typedef struct {
    size_t size;
    InitCallback initCb;
    MallocCallback alloc;
    FreeCallback dealloc;
    CmdXmitCallback xmitCb;
} BtVendorCallbacksT;

typedef struct {
    size_t size;
    int (*init)(const BtVendorCallbacksT *pCb, unsigned char *localBdaddr);
    int (*op)(BtOpcodeT opcode, void *param);
    void (*close)(void);
} BtVendorInterfaceT;

} // extern "C"

namespace {

constexpr unsigned int kBtCmdPwrCtrl       = 0xbfad;
constexpr unsigned int kGeniTiocPmGet      = 0x54ED;
constexpr unsigned int kGeniTiocPmPut      = 0x54EE;
constexpr unsigned int kTiocGets2          = 0x802c542aU;
constexpr unsigned int kTiocSets2          = 0x402c542bU;
constexpr uint32_t     kBother             = 0010000U;
constexpr uint32_t     kCbaud              = 0010017U;
constexpr uint32_t     kHighBaud           = 3200000U;
constexpr uint8_t      kQcaBaudHigh        = 0x11;
constexpr size_t       kMaxTlvSeg          = 243;
constexpr const char  *kBtPowerDev         = "/dev/btpower";
constexpr const char  *kBtUartDev          = "/dev/ttyHS0";

struct KernelTermios2 {
    uint32_t c_iflag;
    uint32_t c_oflag;
    uint32_t c_cflag;
    uint32_t c_lflag;
    uint8_t  c_line;
    uint8_t  c_cc[19];
    uint32_t c_ispeed;
    uint32_t c_ospeed;
};

const BtVendorCallbacksT *g_cb = nullptr;
uint8_t g_bdaddr[6] = { 0x35, 0xd4, 0x74, 0x4c, 0x1a, 0x02 };
int g_pwrFd = -1;
int g_uartFd = -1;
bool g_fwLoaded = false;
bool g_justPoweredOn = false;

int SetUartBaud(int fd, unsigned int baud, bool flowCtrl)
{
    KernelTermios2 t2 {};
    if (ioctl(fd, kTiocGets2, &t2) < 0) {
        return -1;
    }
    t2.c_cflag &= ~kCbaud;
    t2.c_cflag |= (kBother | CS8 | CLOCAL | CREAD);
    t2.c_cflag &= ~(PARENB | CSTOPB);
    if (flowCtrl) {
        t2.c_cflag |= CRTSCTS;
    } else {
        t2.c_cflag &= ~CRTSCTS;
    }
    t2.c_iflag = 0;
    t2.c_oflag = 0;
    t2.c_lflag = 0;
    t2.c_cc[VMIN] = 1;
    t2.c_cc[VTIME] = 0;
    t2.c_ispeed = baud;
    t2.c_ospeed = baud;
    return ioctl(fd, kTiocSets2, &t2);
}

int WriteExact(int fd, const uint8_t *buf, size_t len)
{
    size_t sent = 0;
    int retries = 0;
    while (sent < len) {
        ssize_t w = write(fd, buf + sent, len - sent);
        if (w < 0) {
            if (errno == EAGAIN || errno == EINTR) {
                if (++retries > 2000) {
                    return -1;
                }
                usleep(1000);
                continue;
            }
            return -1;
        }
        retries = 0;
        sent += static_cast<size_t>(w);
    }
    return 0;
}

void FlushAndCloseUart(int &fd, bool dropFlow = true)
{
    if (fd < 0) {
        return;
    }
    // Discard any unsent TX bytes and drop CRTSCTS before close() when the
    // controller may be powered off (CTS deasserted), so Linux serial_core
    // tty_wait_until_sent() cannot stall 30s (closing_wait).
    tcflush(fd, TCIOFLUSH);
    if (dropFlow) {
        SetUartBaud(fd, 115200, false);
        tcflush(fd, TCIOFLUSH);
    }
    ioctl(fd, kGeniTiocPmPut);
    close(fd);
    fd = -1;
}

int ReadExact(int fd, uint8_t *buf, size_t len, int timeoutMs)
{
    size_t got = 0;
    while (got < len) {
        struct pollfd pfd { fd, POLLIN, 0 };
        int pr = poll(&pfd, 1, timeoutMs);
        if (pr <= 0) {
            return -1;
        }
        ssize_t r = read(fd, buf + got, len - got);
        if (r <= 0) {
            if (errno == EAGAIN || errno == EINTR) {
                continue;
            }
            return -1;
        }
        got += static_cast<size_t>(r);
    }
    return 0;
}

int ReadH4Event(int fd, uint8_t *out, size_t maxLen, int timeoutMs)
{
    uint8_t b = 0;
    for (int tries = 0; tries < 64; tries++) {
        if (ReadExact(fd, &b, 1, timeoutMs) < 0) {
            return -1;
        }
        if (b == 0x04) {
            break;
        }
    }
    if (b != 0x04) {
        return -1;
    }
    out[0] = 0x04;
    if (ReadExact(fd, out + 1, 2, timeoutMs) < 0) {
        return -1;
    }
    uint8_t plen = out[2];
    if (static_cast<size_t>(plen) + 3 > maxLen) {
        return -1;
    }
    if (plen > 0 && ReadExact(fd, out + 3, plen, timeoutMs) < 0) {
        return -1;
    }
    return 3 + plen;
}

bool LoadFile(const char *path, std::vector<uint8_t> &out)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        return false;
    }
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz <= 0) {
        fclose(fp);
        return false;
    }
    out.resize(static_cast<size_t>(sz));
    size_t rd = fread(out.data(), 1, static_cast<size_t>(sz), fp);
    fclose(fp);
    return rd == static_cast<size_t>(sz);
}

bool DownloadTlv(int fd, const char *primaryPath, const char *fallbackPath, bool isNvm)
{
    std::vector<uint8_t> data;
    const char *usedPath = primaryPath;
    if (!LoadFile(primaryPath, data)) {
        usedPath = fallbackPath;
        if (!fallbackPath || !LoadFile(fallbackPath, data)) {
            HDF_LOGE("SM8850 BT failed to open firmware %{public}s", primaryPath);
            return false;
        }
    }

    uint8_t dnldMode = 0;
    if (!isNvm && data.size() >= 32) {
        dnldMode = data[4 + 10];
    } else if (isNvm && data.size() >= 8) {
        uint32_t tl = data[0] | (data[1] << 8) | (data[2] << 16) | (data[3] << 24);
        uint8_t type = tl & 0xff;
        uint32_t length = tl >> 8;
        uint8_t *p = data.data() + 4;
        if (type == 4 && data.size() >= 8) {
            tl = p[0] | (p[1] << 8) | (p[2] << 16) | (p[3] << 24);
            type = tl & 0xff;
            length = tl >> 8;
            p += 4;
        }
        if (type == 2) {
            uint32_t idx = 0;
            while (idx + 12 <= length) {
                uint16_t tagId = p[idx] | (p[idx + 1] << 8);
                uint16_t tagLen = p[idx + 2] | (p[idx + 3] << 8);
                uint8_t *td = p + idx + 12;
                if (idx + 12 + tagLen > length) {
                    break;
                }
                if (tagId == 17 && tagLen >= 3) {
                    td[0] &= ~0x80; // Disable software IBS (standard H4)
                    td[1] = kQcaBaudHigh; // High-speed UART for stutter-free A2DP
                } else if (tagId == 27 && tagLen >= 1) {
                    td[0] &= ~0x01; // Disable deep sleep
                } else if (tagId == 2 && tagLen == 6) {
                    memcpy(td, g_bdaddr, 6);
                }
                idx += 12 + tagLen;
            }
        }
    }

    uint8_t pkt[4 + 2 + kMaxTlvSeg];
    uint8_t evt[260];
    size_t off = 0;
    int segs = 0;
    while (off < data.size()) {
        size_t rem = data.size() - off;
        size_t seg = rem > kMaxTlvSeg ? kMaxTlvSeg : rem;
        bool isLast = (off + seg >= data.size());

        pkt[0] = 0x01;
        pkt[1] = 0x00;
        pkt[2] = 0xFC;
        pkt[3] = static_cast<uint8_t>(seg + 2);
        pkt[4] = 0x1E;
        pkt[5] = static_cast<uint8_t>(seg);
        memcpy(pkt + 6, data.data() + off, seg);

        if (WriteExact(fd, pkt, 6 + seg) < 0) {
            HDF_LOGE("SM8850 BT write seg %{public}d failed", segs);
            return false;
        }
        if (isLast || dnldMode == 0) {
            tcdrain(fd);
            int elen = ReadH4Event(fd, evt, sizeof(evt), 5000);
            if (elen < 0) {
                HDF_LOGE("SM8850 BT ACK timeout on seg %{public}d (last=%{public}d)", segs, isLast);
                return false;
            }
        }
        off += seg;
        segs++;
    }
    HDF_LOGI("SM8850 BT downloaded %{public}s (%{public}d segments)", usedPath, segs);
    return true;
}

bool CheckControllerAlreadyBooted(int fd)
{
    uint8_t evt[260];
    tcflush(fd, TCIOFLUSH);
    const uint8_t lverCmd[] = { 0x01, 0x01, 0x10, 0x00 };
    if (WriteExact(fd, lverCmd, sizeof(lverCmd)) < 0) {
        return false;
    }
    int n = ReadH4Event(fd, evt, sizeof(evt), 150);
    // HCI_READ_LOCAL_VERSION CC: 04 0e 0c 01 01 10 00 <hci_ver=0x0e> ...
    if (n >= 14 && evt[1] == 0x0E && evt[4] == 0x01 && evt[5] == 0x10 && evt[6] == 0x00 && evt[7] >= 0x0C) {
        // Verify controller BD_ADDR matches g_bdaddr from VendorInit; if not (e.g. prewarmed
        // with default MAC), force a 2.4s 3.2 Mbps reload so bonded devices' link keys match!
        const uint8_t bdCmd[] = { 0x01, 0x09, 0x10, 0x00 };
        if (WriteExact(fd, bdCmd, sizeof(bdCmd)) == 0) {
            int bn = ReadH4Event(fd, evt, sizeof(evt), 300);
            if (bn >= 13 && evt[1] == 0x0E && evt[4] == 0x09 && evt[5] == 0x10 && evt[6] == 0x00) {
                if (memcmp(evt + 7, g_bdaddr, 6) != 0) {
                    HDF_LOGI("SM8850 BT BD_ADDR mismatch on warm controller, reloading FW at 3.2M");
                    tcflush(fd, TCIOFLUSH);
                    return false;
                }
            }
        }
        HDF_LOGI("SM8850 BT Brahma already booted (HCI ver=0x%{public}02x), fast reset!", evt[7]);
        const uint8_t rstCmd[] = { 0x01, 0x03, 0x0C, 0x00 };
        WriteExact(fd, rstCmd, sizeof(rstCmd));
        ReadH4Event(fd, evt, sizeof(evt), 1000);
        tcflush(fd, TCIOFLUSH);
        return true;
    }
    tcflush(fd, TCIOFLUSH);
    return false;
}

void SetUartFlow(int fd, bool enable)
{
    int flags = 0;
    if (ioctl(fd, TIOCMGET, &flags) < 0) {
        return;
    }
    if (enable) {
        flags |= TIOCM_RTS;
    } else {
        flags &= ~TIOCM_RTS;
    }
    ioctl(fd, TIOCMSET, &flags);
}

bool SetPeriBaudRate(int fd, uint32_t baud, uint8_t qcaCode)
{
    // WCN7880 / Brahma 2.0 / Ganges 2.0 PERI core owns the HS-UART.
    // QTI PeriPatchDLManager::SetPeriBaudRateReq uses 7-byte PERI packet:
    //   31 00 F1 FF 02 02 <baud_code>
    // with RTS deasserted (TIOCM_RTS off) during switch, then reasserted.
    const uint8_t periBaudCmd[] = { 0x31, 0x00, 0xF1, 0xFF, 0x02, 0x02, qcaCode };
    SetUartFlow(fd, false);
    if (WriteExact(fd, periBaudCmd, sizeof(periBaudCmd)) < 0) {
        SetUartFlow(fd, true);
        return false;
    }
    usleep(20000);
    tcdrain(fd);
    if (SetUartBaud(fd, baud, true) < 0) {
        SetUartFlow(fd, true);
        return false;
    }
    SetUartFlow(fd, true);

    // Drain 11-byte PERI response (34 00 ff 07 f0 01 01 f1 ff 01 02)
    uint8_t rsp[32];
    int got = 0;
    while (got < static_cast<int>(sizeof(rsp))) {
        struct pollfd pfd { fd, POLLIN, 0 };
        if (poll(&pfd, 1, got == 0 ? 300 : 20) <= 0) {
            break;
        }
        ssize_t r = read(fd, rsp + got, sizeof(rsp) - got);
        if (r <= 0) {
            break;
        }
        got += static_cast<int>(r);
    }
    if (got < 4 || rsp[0] != 0x34) {
        HDF_LOGE("SM8850 BT PERI baud switch to %{public}u failed (got=%{public}d)", baud, got);
        return false;
    }
    HDF_LOGI("SM8850 BT PERI UART switched to %{public}u bps (rsp=%{public}dB)", baud, got);
    return true;
}

bool BootBrahmaFirmware(int fd)
{
    uint8_t evt[260];
    SetUartBaud(fd, 115200, true);
    SetUartFlow(fd, true);
    tcflush(fd, TCIOFLUSH);

    // 1. GET_SOC_VERSION at 115200
    const uint8_t verCmd[] = { 0x01, 0x00, 0xFC, 0x01, 0x19 };
    if (WriteExact(fd, verCmd, sizeof(verCmd)) < 0 || ReadH4Event(fd, evt, sizeof(evt), 1500) < 0) {
        HDF_LOGE("SM8850 BT GET_SOC_VERSION failed");
        return false;
    }

    // 2. Switch WCN7880 PERI UART to high speed before TLV download
    if (!SetPeriBaudRate(fd, kHighBaud, kQcaBaudHigh)) {
        return false;
    }

    // 3. EDL_PATCH_CONFIG_CMD at 3.2 Mbps
    const uint8_t cfgCmd[] = { 0x01, 0x00, 0xFC, 0x05, 0x28, 0x01, 0x00, 0x00, 0x00 };
    if (WriteExact(fd, cfgCmd, sizeof(cfgCmd)) < 0 || ReadH4Event(fd, evt, sizeof(evt), 1500) < 0) {
        HDF_LOGE("SM8850 BT PATCH_CONFIG failed");
        return false;
    }

    // 4. Download Brahma 2.0 TLV firmware & NVM at 3.2 Mbps (TAG 17 = 0x11 keeps 3.2 Mbps)
    if (!DownloadTlv(fd, "/vendor/bt_firmware/image/brhbtfw20.tlv",
                     "/data/local/tmp/btfw/image/brhbtfw20.tlv", false)) {
        return false;
    }
    if (!DownloadTlv(fd, "/vendor/bt_firmware/image/brhbtnv20.bin",
                     "/vendor/bt_firmware/image/brhbtnv20.b2e", true)) {
        return false;
    }

    // Wait for Brahma RAM firmware to boot at 3.2 Mbps
    usleep(220000);
    tcflush(fd, TCIOFLUSH);

    const uint8_t rstCmd[] = { 0x01, 0x03, 0x0C, 0x00 };
    if (WriteExact(fd, rstCmd, sizeof(rstCmd)) < 0) {
        return false;
    }
    for (int i = 0; i < 4; i++) {
        int n = ReadH4Event(fd, evt, sizeof(evt), 1500);
        if (n >= 7 && evt[1] == 0x0E && evt[4] == 0x03 && evt[5] == 0x0C && evt[6] == 0x00) {
            HDF_LOGI("SM8850 BT Brahma HCI_RESET OK at %{public}u bps!", kHighBaud);
            tcflush(fd, TCIOFLUSH);
            g_fwLoaded = true;
            return true;
        }
    }
    HDF_LOGE("SM8850 BT HCI_RESET failed");
    return false;
}

int VendorInit(const BtVendorCallbacksT *pCb, unsigned char *localBdaddr)
{
    g_cb = pCb;
    if (localBdaddr != nullptr) {
        bool nonZero = false;
        for (int i = 0; i < 6; i++) {
            if (localBdaddr[i] != 0) nonZero = true;
        }
        if (nonZero) {
            memcpy(g_bdaddr, localBdaddr, 6);
        }
    }
    HDF_LOGI("SM8850 BT vendor init OK");
    return 0;
}

int VendorOp(BtOpcodeT opcode, void *param)
{
    switch (opcode) {
        case BT_OP_POWER_ON: {
            g_justPoweredOn = false;
            if (g_pwrFd < 0) {
                g_pwrFd = open(kBtPowerDev, O_RDWR);
            }
            if (g_pwrFd < 0) {
                HDF_LOGE("SM8850 BT open %{public}s failed errno=%{public}d", kBtPowerDev, errno);
                return -1;
            }
            if (!g_fwLoaded) {
                // Only hard power-cycle if not already pre-warmed.
                // Open O_NONBLOCK and FlushAndCloseUart() so a powered-off controller
                // (CTS deasserted) can never stall close() for 30s in tty_wait_until_sent().
                int u = open(kBtUartDev, O_RDWR | O_NOCTTY | O_NONBLOCK);
                bool alive = false;
                if (u >= 0) {
                    ioctl(u, kGeniTiocPmGet);
                    SetUartBaud(u, kHighBaud, true);
                    alive = CheckControllerAlreadyBooted(u);
                    FlushAndCloseUart(u, !alive);
                }
                if (alive) {
                    g_fwLoaded = true;
                } else {
                    ioctl(g_pwrFd, kBtCmdPwrCtrl, 0);
                    usleep(60000);
                    ioctl(g_pwrFd, kBtCmdPwrCtrl, 1);
                    usleep(160000);
                    g_justPoweredOn = true;
                }
            }
            return 0;
        }
        case BT_OP_POWER_OFF: {
            // Keep Brahma powered & warmed in idle so subsequent OH7 Bluetooth toggles are instant (<100ms)
            return 0;
        }
        case BT_OP_HCI_CHANNEL_OPEN: {
            auto *fdArray = static_cast<int *>(param);
            if (!fdArray) {
                return -1;
            }
            FlushAndCloseUart(g_uartFd);
            g_uartFd = open(kBtUartDev, O_RDWR | O_NOCTTY | O_NONBLOCK);
            if (g_uartFd < 0) {
                HDF_LOGE("SM8850 BT open %{public}s failed errno=%{public}d", kBtUartDev, errno);
                return -1;
            }
            ioctl(g_uartFd, kGeniTiocPmGet);
            SetUartBaud(g_uartFd, kHighBaud, true);
            bool needBoot = g_justPoweredOn;
            g_justPoweredOn = false;
            if (!needBoot && !CheckControllerAlreadyBooted(g_uartFd)) {
                if (g_pwrFd >= 0) {
                    ioctl(g_pwrFd, kBtCmdPwrCtrl, 0);
                    usleep(60000);
                    ioctl(g_pwrFd, kBtCmdPwrCtrl, 1);
                    usleep(160000);
                }
                needBoot = true;
            }
            if (needBoot) {
                if (!BootBrahmaFirmware(g_uartFd)) {
                    FlushAndCloseUart(g_uartFd);
                    return -1;
                }
            }
            int fl = fcntl(g_uartFd, F_GETFL, 0);
            if (fl >= 0 && (fl & O_NONBLOCK)) {
                fcntl(g_uartFd, F_SETFL, fl & ~O_NONBLOCK);
            }
            fdArray[0] = g_uartFd;
            return 1;
        }
        case BT_OP_HCI_CHANNEL_CLOSE: {
            if (g_uartFd >= 0) {
                const uint8_t rstCmd[] = { 0x01, 0x03, 0x0C, 0x00 };
                WriteExact(g_uartFd, rstCmd, sizeof(rstCmd));
                usleep(50000);
                FlushAndCloseUart(g_uartFd, false);
            }
            return 0;
        }
        case BT_OP_INIT: {
            // Invoke initCb asynchronously after BT_OP_INIT returns so OH7 HciInitHal()
            // creates g_waitHdiInitAlarm before OnInited cancels it (avoids 5s SIGTERM race).
            const BtVendorCallbacksT *cb = g_cb;
            if (cb && cb->initCb) {
                std::thread([cb]() {
                    usleep(50000);
                    if (cb->initCb) {
                        cb->initCb(BTC_OP_RESULT_SUCCESS);
                    }
                }).detach();
            }
            return 0;
        }
        case BT_OP_GET_LPM_TIMER: {
            if (param) {
                *static_cast<uint32_t *>(param) = 3000;
            }
            return 0;
        }
        case BT_OP_LPM_ENABLE:
        case BT_OP_LPM_DISABLE:
        case BT_OP_WAKEUP_LOCK:
        case BT_OP_WAKEUP_UNLOCK:
        case BT_OP_EVENT_CALLBACK:
            return 0;
        default:
            return 0;
    }
}

void VendorClose(void)
{
    FlushAndCloseUart(g_uartFd);
    if (g_pwrFd >= 0) {
        close(g_pwrFd);
        g_pwrFd = -1;
    }
    g_cb = nullptr;
    g_justPoweredOn = false;
}

} // namespace

extern "C" __attribute__((visibility("default")))
const BtVendorInterfaceT BLUETOOTH_VENDOR_LIB_INTERFACE = {
    .size = sizeof(BtVendorInterfaceT),
    .init = VendorInit,
    .op = VendorOp,
    .close = VendorClose,
};
