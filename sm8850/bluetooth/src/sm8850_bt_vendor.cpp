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
constexpr size_t       kMaxTlvSeg          = 243;
constexpr const char  *kBtPowerDev         = "/dev/btpower";
constexpr const char  *kBtUartDev          = "/dev/ttyHS0";

const BtVendorCallbacksT *g_cb = nullptr;
uint8_t g_bdaddr[6] = { 0x35, 0xd4, 0x74, 0x4c, 0x1a, 0x02 };
int g_pwrFd = -1;
int g_uartFd = -1;
bool g_fwLoaded = false;

int SetUartBaud(int fd, unsigned int baud, bool flowCtrl)
{
    (void)baud;
    struct termios tio {};
    if (tcgetattr(fd, &tio) < 0) {
        return -1;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= (CS8 | CLOCAL | CREAD);
    tio.c_cflag &= ~(PARENB | CSTOPB);
    if (flowCtrl) {
        tio.c_cflag |= CRTSCTS;
    } else {
        tio.c_cflag &= ~CRTSCTS;
    }
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    tio.c_cc[VMIN] = 1;
    tio.c_cc[VTIME] = 0;
    return tcsetattr(fd, TCSANOW, &tio);
}

int WriteExact(int fd, const uint8_t *buf, size_t len)
{
    size_t sent = 0;
    while (sent < len) {
        ssize_t w = write(fd, buf + sent, len - sent);
        if (w < 0) {
            if (errno == EAGAIN || errno == EINTR) {
                usleep(1000);
                continue;
            }
            return -1;
        }
        sent += static_cast<size_t>(w);
    }
    return 0;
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
                    td[1] = 0x00;   // 115200 bps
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
    int n = ReadH4Event(fd, evt, sizeof(evt), 250);
    // HCI_READ_LOCAL_VERSION CC: 04 0e 0c 01 01 10 00 <hci_ver=0x0e> ...
    if (n >= 14 && evt[1] == 0x0E && evt[4] == 0x01 && evt[5] == 0x10 && evt[6] == 0x00 && evt[7] >= 0x0C) {
        HDF_LOGI("SM8850 BT Brahma already booted (HCI ver=0x%{public}02x), fast reset!", evt[7]);
        const uint8_t rstCmd[] = { 0x01, 0x03, 0x0C, 0x00 };
        WriteExact(fd, rstCmd, sizeof(rstCmd));
        ReadH4Event(fd, evt, sizeof(evt), 1000);
        tcflush(fd, TCIOFLUSH);
        return true;
    }
    return false;
}

bool BootBrahmaFirmware(int fd)
{
    uint8_t evt[260];
    tcflush(fd, TCIOFLUSH);

    // 1. GET_SOC_VERSION
    const uint8_t verCmd[] = { 0x01, 0x00, 0xFC, 0x01, 0x19 };
    if (WriteExact(fd, verCmd, sizeof(verCmd)) < 0 || ReadH4Event(fd, evt, sizeof(evt), 1500) < 0) {
        HDF_LOGE("SM8850 BT GET_SOC_VERSION failed");
        return false;
    }

    // 2. EDL_PATCH_CONFIG_CMD
    const uint8_t cfgCmd[] = { 0x01, 0x00, 0xFC, 0x05, 0x28, 0x01, 0x00, 0x00, 0x00 };
    if (WriteExact(fd, cfgCmd, sizeof(cfgCmd)) < 0 || ReadH4Event(fd, evt, sizeof(evt), 1500) < 0) {
        HDF_LOGE("SM8850 BT PATCH_CONFIG failed");
        return false;
    }

    // 3. Download Brahma 2.0 TLV firmware & NVM
    if (!DownloadTlv(fd, "/vendor/bt_firmware/image/brhbtfw20.tlv",
                     "/data/local/tmp/btfw/image/brhbtfw20.tlv", false)) {
        return false;
    }
    if (!DownloadTlv(fd, "/vendor/bt_firmware/image/brhbtnv20.bin",
                     "/data/local/tmp/btfw/image/brhbtnv20.bin", true)) {
        return false;
    }

    // Wait for controller startup event and flush it before HCI_RESET
    usleep(180000);
    tcflush(fd, TCIOFLUSH);

    const uint8_t rstCmd[] = { 0x01, 0x03, 0x0C, 0x00 };
    if (WriteExact(fd, rstCmd, sizeof(rstCmd)) < 0) {
        return false;
    }
    for (int i = 0; i < 4; i++) {
        int n = ReadH4Event(fd, evt, sizeof(evt), 1500);
        if (n >= 7 && evt[1] == 0x0E && evt[4] == 0x03 && evt[5] == 0x0C && evt[6] == 0x00) {
            HDF_LOGI("SM8850 BT Brahma HCI_RESET OK!");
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
            if (g_pwrFd < 0) {
                g_pwrFd = open(kBtPowerDev, O_RDWR);
            }
            if (g_pwrFd < 0) {
                HDF_LOGE("SM8850 BT open %{public}s failed errno=%{public}d", kBtPowerDev, errno);
                return -1;
            }
            if (!g_fwLoaded) {
                // Only hard power-cycle if not already pre-warmed
                int u = open(kBtUartDev, O_RDWR | O_NOCTTY);
                bool alive = false;
                if (u >= 0) {
                    ioctl(u, kGeniTiocPmGet);
                    SetUartBaud(u, 115200, true);
                    alive = CheckControllerAlreadyBooted(u);
                    ioctl(u, kGeniTiocPmPut);
                    close(u);
                }
                if (alive) {
                    g_fwLoaded = true;
                } else {
                    ioctl(g_pwrFd, kBtCmdPwrCtrl, 0);
                    usleep(60000);
                    ioctl(g_pwrFd, kBtCmdPwrCtrl, 1);
                    usleep(160000);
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
            if (g_uartFd >= 0) {
                ioctl(g_uartFd, kGeniTiocPmPut);
                close(g_uartFd);
                g_uartFd = -1;
            }
            g_uartFd = open(kBtUartDev, O_RDWR | O_NOCTTY);
            if (g_uartFd < 0) {
                HDF_LOGE("SM8850 BT open %{public}s failed errno=%{public}d", kBtUartDev, errno);
                return -1;
            }
            ioctl(g_uartFd, kGeniTiocPmGet);
            SetUartBaud(g_uartFd, 115200, true);
            if (!CheckControllerAlreadyBooted(g_uartFd)) {
                if (g_pwrFd >= 0) {
                    ioctl(g_pwrFd, kBtCmdPwrCtrl, 0);
                    usleep(60000);
                    ioctl(g_pwrFd, kBtCmdPwrCtrl, 1);
                    usleep(160000);
                }
                if (!BootBrahmaFirmware(g_uartFd)) {
                    ioctl(g_uartFd, kGeniTiocPmPut);
                    close(g_uartFd);
                    g_uartFd = -1;
                    return -1;
                }
            }
            fdArray[0] = g_uartFd;
            return 1;
        }
        case BT_OP_HCI_CHANNEL_CLOSE: {
            if (g_uartFd >= 0) {
                const uint8_t rstCmd[] = { 0x01, 0x03, 0x0C, 0x00 };
                WriteExact(g_uartFd, rstCmd, sizeof(rstCmd));
                usleep(50000);
                ioctl(g_uartFd, kGeniTiocPmPut);
                close(g_uartFd);
                g_uartFd = -1;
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
    if (g_uartFd >= 0) {
        ioctl(g_uartFd, kGeniTiocPmPut);
        close(g_uartFd);
        g_uartFd = -1;
    }
    if (g_pwrFd >= 0) {
        close(g_pwrFd);
        g_pwrFd = -1;
    }
    g_cb = nullptr;
}

} // namespace

extern "C" __attribute__((visibility("default")))
const BtVendorInterfaceT BLUETOOTH_VENDOR_LIB_INTERFACE = {
    .size = sizeof(BtVendorInterfaceT),
    .init = VendorInit,
    .op = VendorOp,
    .close = VendorClose,
};
