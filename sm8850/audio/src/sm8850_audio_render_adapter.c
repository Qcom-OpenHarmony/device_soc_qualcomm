/*
 * Copyright (c) 2026 OnePlus Pad 3 Pro OpenHarmony Port
 * SPDX-License-Identifier: Apache-2.0
 *
 * OpenHarmony 7.0 Primary Audio Render Adapter (libaudio_render_adapter.z.so)
 * for Qualcomm SM8850 (AudioReach SPF over /dev/aud_pasthru_adsp + /dev/msm_audio_ion)
 * driving 6x NXP TFA9866 Smart Speaker Amplifiers over Primary LPAIF I2S/TDM.
 */

#include <errno.h>
#include <fcntl.h>
#include <linux/dma-heap.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "audio_if_lib_render.h"
#include "audio_uhdf_log.h"
#include "osal_mem.h"

#ifdef HDF_LOG_TAG
#undef HDF_LOG_TAG
#endif
#define HDF_LOG_TAG SM8850_AUDIO_RENDER

#define AUDIO_IOCTL_MAGIC       'a'
#define IOCTL_MAP_PHYS_ADDR     _IOW(AUDIO_IOCTL_MAGIC, 97, int)
#define IOCTL_UNMAP_PHYS_ADDR   _IOW(AUDIO_IOCTL_MAGIC, 98, int)

#define GPR_DOMAIN_ADSP         2
#define GPR_DOMAIN_APPS         3
#define SRC_PORT                0x20001001u
#define APM_IID                 0x00000001u
#define PRM_IID                 0x00000002u

#define SG1_ID                  0x00004001u
#define SG2_ID                  0x00004002u
#define CONT1_ID                0x00005001u
#define CONT2_ID                0x00005002u
#define SHMEM_IID               0x00006001u
#define I2S_IID                 0x00006002u

#define MOD_WR_SHMEM_EP         0x07001000u
#define MOD_I2S_SINK            0x0700100Au
#define CONT_CAP_GC             0x0B001001u

#define APM_CMD_GRAPH_OPEN      0x01001000u
#define APM_CMD_GRAPH_PREPARE   0x01001001u
#define APM_CMD_GRAPH_START     0x01001002u
#define APM_CMD_GRAPH_STOP      0x01001003u
#define APM_CMD_GRAPH_CLOSE     0x01001004u
#define APM_CMD_SET_CFG         0x01001006u
#define APM_CMD_MEM_MAP         0x0100100Cu
#define APM_CMD_MEM_UNMAP       0x0100100Du
#define APM_CMD_CLOSE_ALL       0x01001013u
#define APM_RSP_MEM_MAP         0x02001001u
#define GPR_BASIC_RSP           0x02001005u
#define PRM_CMD_REQ_HW_RSC      0x0100100Fu
#define PRM_CMD_REL_HW_RSC      0x01001010u
#define PRM_RSP_REQ_HW_RSC      0x02001002u
#define PRM_RSP_REL_HW_RSC      0x02001003u
#define DATA_CMD_WR_BUF_V2      0x0400100Au
#define DATA_RSP_WR_BUF_DONE_V2 0x05001004u

#define NUM_PERIODS             8u
#define PERIOD_BYTES            16384u
#define RING_BYTES              (NUM_PERIODS * PERIOD_BYTES)
#define MAX_IN_FLIGHT           3u
#define ALIGN8(x)               (((x) + 7u) & ~7u)

static const char *const g_leftAmps[3]  = { "0-0034",  "0-0036",  "0-0037" };
static const char *const g_rightAmps[3] = { "22-0034", "22-0036", "22-0037" };

struct __attribute__((packed)) GprHdr {
    uint32_t header;
    uint8_t  dstDomainId;
    uint8_t  srcDomainId;
    uint8_t  clientData;
    uint8_t  reserved;
    uint32_t srcPort;
    uint32_t dstPort;
    uint32_t token;
    uint32_t opcode;
};

struct __attribute__((packed)) ApmCmdHdr {
    uint32_t payloadAddrLsw;
    uint32_t payloadAddrMsw;
    uint32_t memMapHandle;
    uint32_t payloadSize;
};

struct Sm8850AudioState {
    pthread_mutex_t mtx;
    int afd;
    int ifd;
    int hfd;
    int pfdTdm;
    int dmaBufFd;
    uint8_t *ringVirt;
    uint32_t memHandle;
    uint32_t nextTok;
    uint32_t curSlot;
    uint32_t inFlight;
    uint32_t silentBufs;
    bool opened;
    bool started;
    bool ampsAwake;
    bool muted;
    bool paused;
    float volume;
    float gain;
    uint32_t sampleRate;
    uint32_t channels;
    enum AudioFormat format;
    enum AudioChannelMode chMode;
    uint64_t totalFrames;
};

static struct Sm8850AudioState g_st = {
    .mtx = PTHREAD_MUTEX_INITIALIZER,
    .afd = -1,
    .ifd = -1,
    .hfd = -1,
    .pfdTdm = -1,
    .dmaBufFd = -1,
    .ringVirt = NULL,
    .memHandle = 0,
    .nextTok = 1,
    .curSlot = 0,
    .inFlight = 0,
    .silentBufs = 0,
    .opened = false,
    .started = false,
    .ampsAwake = false,
    .muted = false,
    .paused = false,
    .volume = 70.0f,
    .gain = 1.0f,
    .sampleRate = 48000,
    .channels = 2,
    .format = AUDIO_FORMAT_TYPE_PCM_16_BIT,
    .chMode = AUDIO_CHANNEL_NORMAL,
    .totalFrames = 0,
};

static inline void Put32(uint8_t **p, uint32_t v)
{
    memcpy(*p, &v, 4);
    *p += 4;
}

static inline void Put16(uint8_t **p, uint16_t v)
{
    memcpy(*p, &v, 2);
    *p += 2;
}

static int TfaWriteReg(const char *dev, uint8_t reg, uint16_t val)
{
    char p1[128], p2[128];
    snprintf(p1, sizeof(p1), "/sys/bus/i2c/devices/%s/reg", dev);
    snprintf(p2, sizeof(p2), "/sys/bus/i2c/devices/%s/rw", dev);
    int f1 = open(p1, O_WRONLY);
    if (f1 < 0) return -1;
    ssize_t w = write(f1, &reg, 1);
    close(f1);
    if (w != 1) return -1;
    int f2 = open(p2, O_WRONLY);
    if (f2 < 0) return -1;
    uint8_t b[2] = { (uint8_t)(val >> 8), (uint8_t)(val & 0xff) };
    w = write(f2, b, 2);
    close(f2);
    return (w == 2) ? 0 : -1;
}

static void WakeAllAmps(void)
{
    if (g_st.ampsAwake) return;
    for (int i = 0; i < 3; i++) {
        TfaWriteReg(g_leftAmps[i],  0x04, 0x0300);
        TfaWriteReg(g_leftAmps[i],  0x01, 0x0084);
        TfaWriteReg(g_leftAmps[i],  0x21, 0x1007);
        TfaWriteReg(g_leftAmps[i],  0x5f, 0x00a0);
        TfaWriteReg(g_leftAmps[i],  0x00, 0xf240);

        TfaWriteReg(g_rightAmps[i], 0x04, 0x0300);
        TfaWriteReg(g_rightAmps[i], 0x01, 0x0084);
        TfaWriteReg(g_rightAmps[i], 0x21, 0x1107);
        TfaWriteReg(g_rightAmps[i], 0x5f, 0x00a0);
        TfaWriteReg(g_rightAmps[i], 0x00, 0xf240);
    }
    usleep(12000);
    for (int i = 0; i < 3; i++) {
        TfaWriteReg(g_leftAmps[i],  0x10, 0xffff);
        TfaWriteReg(g_leftAmps[i],  0x00, 0xf258);
        TfaWriteReg(g_rightAmps[i], 0x10, 0xffff);
        TfaWriteReg(g_rightAmps[i], 0x00, 0xf258);
    }
    g_st.ampsAwake = true;
    AUDIO_FUNC_LOGI("SM8850 woke all 6 TFA9866 speaker amps");
}

static void SleepAllAmps(void)
{
    if (!g_st.ampsAwake) return;
    for (int i = 0; i < 3; i++) {
        TfaWriteReg(g_leftAmps[i],  0x00, 0xf261);
        TfaWriteReg(g_leftAmps[i],  0x04, 0x0340);
        TfaWriteReg(g_rightAmps[i], 0x00, 0xf261);
        TfaWriteReg(g_rightAmps[i], 0x04, 0x0340);
    }
    g_st.ampsAwake = false;
    AUDIO_FUNC_LOGI("SM8850 powered down all 6 TFA9866 speaker amps");
}

static int SendGprSync(uint32_t dstPort, uint32_t opcode, const void *payload, uint32_t plen,
                       bool hasApmHdr, uint32_t expectRsp, void *outBuf, size_t *outLen)
{
    if (g_st.afd < 0) return -1;
    uint32_t total = (uint32_t)sizeof(struct GprHdr) +
                     (hasApmHdr ? (uint32_t)sizeof(struct ApmCmdHdr) : 0u) + plen;
    uint8_t *pkt = (uint8_t *)calloc(1, total);
    if (!pkt) return -1;

    struct GprHdr *h = (struct GprHdr *)pkt;
    h->header = (((uint32_t)sizeof(struct GprHdr) / 4u) << 4) | (total << 8);
    h->dstDomainId = GPR_DOMAIN_ADSP;
    h->srcDomainId = GPR_DOMAIN_APPS;
    h->srcPort = SRC_PORT;
    h->dstPort = dstPort;
    h->token = g_st.nextTok++;
    h->opcode = opcode;

    uint8_t *p = pkt + sizeof(struct GprHdr);
    if (hasApmHdr) {
        ((struct ApmCmdHdr *)p)->payloadSize = plen;
        p += sizeof(struct ApmCmdHdr);
    }
    if (plen && payload) memcpy(p, payload, plen);

    ssize_t w = write(g_st.afd, pkt, total);
    free(pkt);
    if (w < 0) {
        AUDIO_FUNC_LOGE("SM8850 GPR write op=0x%{public}08x failed errno=%{public}d", opcode, errno);
        return -1;
    }

    for (int tries = 0; tries < 24; tries++) {
        struct pollfd pfd = { g_st.afd, POLLIN, 0 };
        int pr = poll(&pfd, 1, 2000);
        if (pr <= 0) {
            AUDIO_FUNC_LOGE("SM8850 GPR timeout op=0x%{public}08x", opcode);
            return -1;
        }
        uint8_t rb[512];
        ssize_t r = read(g_st.afd, rb, sizeof(rb));
        if (r < (ssize_t)sizeof(struct GprHdr)) continue;
        struct GprHdr *rh = (struct GprHdr *)rb;
        if (rh->opcode == DATA_RSP_WR_BUF_DONE_V2) {
            if (g_st.inFlight > 0) g_st.inFlight--;
            continue;
        }
        if (rh->opcode == GPR_BASIC_RSP && r >= (ssize_t)(sizeof(struct GprHdr) + 8)) {
            uint32_t rop = 0, st = 0;
            memcpy(&rop, rb + sizeof(struct GprHdr), 4);
            memcpy(&st, rb + sizeof(struct GprHdr) + 4, 4);
            if (rop == opcode) {
                if (st != 0) {
                    AUDIO_FUNC_LOGE("SM8850 GPR op=0x%{public}08x failed st=0x%{public}x", rop, st);
                    return -1;
                }
                return 0;
            }
        } else if (expectRsp && rh->opcode == expectRsp) {
            if (outBuf && outLen) {
                size_t pl = (size_t)r - sizeof(struct GprHdr);
                if (pl > *outLen) pl = *outLen;
                memcpy(outBuf, rb + sizeof(struct GprHdr), pl);
                *outLen = pl;
            }
            return 0;
        }
    }
    return -1;
}

static void DrainDoneBuffers(int timeoutMs)
{
    if (g_st.afd < 0) return;
    while (g_st.inFlight > 0) {
        struct pollfd pfd = { g_st.afd, POLLIN, 0 };
        int pr = poll(&pfd, 1, timeoutMs);
        if (pr <= 0) break;
        uint8_t rb[128];
        ssize_t r = read(g_st.afd, rb, sizeof(rb));
        if (r >= (ssize_t)sizeof(struct GprHdr)) {
            struct GprHdr *rh = (struct GprHdr *)rb;
            if (rh->opcode == DATA_RSP_WR_BUF_DONE_V2 && g_st.inFlight > 0) {
                g_st.inFlight--;
            }
        }
        timeoutMs = 0;
    }
}

static void StopSpfLocked(void)
{
    SleepAllAmps();
    if (g_st.started && g_st.afd >= 0) {
        uint8_t mgmt[32];
        memset(mgmt, 0, sizeof(mgmt));
        uint8_t *p = mgmt;
        Put32(&p, APM_IID); Put32(&p, 0x08001005); Put32(&p, 16); Put32(&p, 0);
        Put32(&p, 2); Put32(&p, SG1_ID); Put32(&p, SG2_ID);
        SendGprSync(APM_IID, APM_CMD_GRAPH_STOP, mgmt, 32, true, 0, NULL, NULL);
        SendGprSync(APM_IID, APM_CMD_GRAPH_CLOSE, mgmt, 32, true, 0, NULL, NULL);

        uint8_t clkRel[24];
        memset(clkRel, 0, sizeof(clkRel));
        p = clkRel;
        Put32(&p, PRM_IID); Put32(&p, 0x0800102C); Put32(&p, 8); Put32(&p, 0);
        Put32(&p, 1); Put32(&p, 0x100);
        uint8_t rsp[16]; size_t rlen = sizeof(rsp);
        SendGprSync(PRM_IID, PRM_CMD_REL_HW_RSC, clkRel, 24, true, PRM_RSP_REL_HW_RSC, rsp, &rlen);
    }
    if (g_st.memHandle && g_st.afd >= 0) {
        SendGprSync(APM_IID, APM_CMD_MEM_UNMAP, &g_st.memHandle, 4, false, 0, NULL, NULL);
        g_st.memHandle = 0;
    }
    if (g_st.ringVirt && g_st.ringVirt != MAP_FAILED) {
        munmap(g_st.ringVirt, RING_BYTES);
        g_st.ringVirt = NULL;
    }
    if (g_st.dmaBufFd >= 0) {
        if (g_st.ifd >= 0) ioctl(g_st.ifd, IOCTL_UNMAP_PHYS_ADDR, (unsigned long)g_st.dmaBufFd);
        close(g_st.dmaBufFd);
        g_st.dmaBufFd = -1;
    }
    if (g_st.pfdTdm >= 0) { close(g_st.pfdTdm); g_st.pfdTdm = -1; }
    if (g_st.hfd >= 0)    { close(g_st.hfd);    g_st.hfd = -1; }
    if (g_st.ifd >= 0)    { close(g_st.ifd);    g_st.ifd = -1; }
    if (g_st.afd >= 0)    { close(g_st.afd);    g_st.afd = -1; }
    g_st.started = false;
    g_st.inFlight = 0;
    g_st.curSlot = 0;
}

static bool StartSpfLocked(void)
{
    if (g_st.started) return true;

    g_st.pfdTdm = open("/dev/snd/pcmC0D14p", O_RDWR | O_NONBLOCK);
    g_st.afd    = open("/dev/aud_pasthru_adsp", O_RDWR);
    g_st.ifd    = open("/dev/msm_audio_ion", O_RDWR);
    g_st.hfd    = open("/dev/dma_heap/system", O_RDWR);
    if (g_st.afd < 0 || g_st.ifd < 0 || g_st.hfd < 0) {
        AUDIO_FUNC_LOGE("SM8850 open audio devs failed afd=%{public}d ifd=%{public}d hfd=%{public}d errno=%{public}d",
                        g_st.afd, g_st.ifd, g_st.hfd, errno);
        StopSpfLocked();
        return false;
    }

    SendGprSync(APM_IID, APM_CMD_CLOSE_ALL, NULL, 0, false, 0, NULL, NULL);

    struct dma_heap_allocation_data alloc;
    memset(&alloc, 0, sizeof(alloc));
    alloc.len = RING_BYTES;
    alloc.fd_flags = O_RDWR | O_CLOEXEC;
    if (ioctl(g_st.hfd, DMA_HEAP_IOCTL_ALLOC, &alloc) < 0) {
        AUDIO_FUNC_LOGE("SM8850 DMA_HEAP_ALLOC failed errno=%{public}d", errno);
        StopSpfLocked();
        return false;
    }
    g_st.dmaBufFd = (int)alloc.fd;
    g_st.ringVirt = (uint8_t *)mmap(NULL, RING_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, g_st.dmaBufFd, 0);
    if (g_st.ringVirt == MAP_FAILED) {
        g_st.ringVirt = NULL;
        StopSpfLocked();
        return false;
    }
    memset(g_st.ringVirt, 0, RING_BYTES);

    if (ioctl(g_st.ifd, IOCTL_MAP_PHYS_ADDR, (unsigned long)g_st.dmaBufFd) < 0) {
        AUDIO_FUNC_LOGE("SM8850 IOCTL_MAP_PHYS_ADDR failed errno=%{public}d", errno);
        StopSpfLocked();
        return false;
    }

    uint8_t mapReq[20];
    uint8_t *p = mapReq;
    Put16(&p, 3); Put16(&p, 1); Put32(&p, 0x4);
    Put32(&p, (uint32_t)g_st.dmaBufFd); Put32(&p, 0); Put32(&p, RING_BYTES);
    size_t rlen = sizeof(g_st.memHandle);
    if (SendGprSync(APM_IID, APM_CMD_MEM_MAP, mapReq, sizeof(mapReq), false,
                    APM_RSP_MEM_MAP, &g_st.memHandle, &rlen) < 0) {
        StopSpfLocked();
        return false;
    }

    uint8_t clkReq[36];
    memset(clkReq, 0, sizeof(clkReq));
    p = clkReq;
    Put32(&p, PRM_IID); Put32(&p, 0x0800102C); Put32(&p, 20); Put32(&p, 0);
    Put32(&p, 1); Put32(&p, 0x100); Put32(&p, 3072000); Put32(&p, 1); Put32(&p, 0);
    uint8_t prmRsp[16]; rlen = sizeof(prmRsp);
    if (SendGprSync(PRM_IID, PRM_CMD_REQ_HW_RSC, clkReq, sizeof(clkReq), true,
                    PRM_RSP_REQ_HW_RSC, prmRsp, &rlen) < 0) {
        StopSpfLocked();
        return false;
    }

    uint8_t gbuf[1024];
    memset(gbuf, 0, sizeof(gbuf));
    p = gbuf;

    uint8_t *s0 = p;
    Put32(&p, APM_IID); Put32(&p, 0x08001001); Put32(&p, 96); Put32(&p, 0); Put32(&p, 2);
    Put32(&p, SG1_ID); Put32(&p, 3);
    Put32(&p, 0x0800100E); Put32(&p, 4); Put32(&p, 2);
    Put32(&p, 0x0800100F); Put32(&p, 4); Put32(&p, 2);
    Put32(&p, 0x08001010); Put32(&p, 4); Put32(&p, 1);
    Put32(&p, SG2_ID); Put32(&p, 3);
    Put32(&p, 0x0800100E); Put32(&p, 4); Put32(&p, 2);
    Put32(&p, 0x0800100F); Put32(&p, 4); Put32(&p, 2);
    Put32(&p, 0x08001010); Put32(&p, 4); Put32(&p, 1);
    p = s0 + ALIGN8((size_t)(p - s0));

    uint8_t *s1 = p;
    Put32(&p, APM_IID); Put32(&p, 0x08001000); Put32(&p, 128); Put32(&p, 0); Put32(&p, 2);
    Put32(&p, CONT1_ID); Put32(&p, 4);
    Put32(&p, 0x08001011); Put32(&p, 8); Put32(&p, 1); Put32(&p, CONT_CAP_GC);
    Put32(&p, 0x08001012); Put32(&p, 4); Put32(&p, 1);
    Put32(&p, 0x08001013); Put32(&p, 4); Put32(&p, 16384);
    Put32(&p, 0x08001014); Put32(&p, 4); Put32(&p, 2);
    Put32(&p, CONT2_ID); Put32(&p, 4);
    Put32(&p, 0x08001011); Put32(&p, 8); Put32(&p, 1); Put32(&p, CONT_CAP_GC);
    Put32(&p, 0x08001012); Put32(&p, 4); Put32(&p, 4);
    Put32(&p, 0x08001013); Put32(&p, 4); Put32(&p, 16384);
    Put32(&p, 0x08001014); Put32(&p, 4); Put32(&p, 2);
    p = s1 + ALIGN8((size_t)(p - s1));

    uint8_t *s2 = p;
    Put32(&p, APM_IID); Put32(&p, 0x08001002); Put32(&p, 48); Put32(&p, 0); Put32(&p, 2);
    Put32(&p, SG1_ID); Put32(&p, CONT1_ID); Put32(&p, 1); Put32(&p, MOD_WR_SHMEM_EP); Put32(&p, SHMEM_IID);
    Put32(&p, SG2_ID); Put32(&p, CONT2_ID); Put32(&p, 1); Put32(&p, MOD_I2S_SINK);    Put32(&p, I2S_IID);
    p = s2 + ALIGN8((size_t)(p - s2));

    uint8_t *s3 = p;
    Put32(&p, APM_IID); Put32(&p, 0x08001003); Put32(&p, 56); Put32(&p, 0); Put32(&p, 2);
    Put32(&p, SHMEM_IID); Put32(&p, 1); Put32(&p, 0x08001015); Put32(&p, 8); Put32(&p, 0); Put32(&p, 1);
    Put32(&p, I2S_IID);   Put32(&p, 1); Put32(&p, 0x08001015); Put32(&p, 8); Put32(&p, 1); Put32(&p, 0);
    p = s3 + ALIGN8((size_t)(p - s3));

    uint8_t *s4 = p;
    Put32(&p, APM_IID); Put32(&p, 0x08001004); Put32(&p, 24); Put32(&p, 0); Put32(&p, 1);
    Put32(&p, SHMEM_IID); Put32(&p, 1); Put32(&p, I2S_IID); Put32(&p, 2);
    p = s4 + ALIGN8((size_t)(p - s4));

    if (SendGprSync(APM_IID, APM_CMD_GRAPH_OPEN, gbuf, (uint32_t)(p - gbuf), true, 0, NULL, NULL) < 0) {
        StopSpfLocked();
        return false;
    }

    uint8_t icfg[128];
    memset(icfg, 0, sizeof(icfg));
    p = icfg;
    uint8_t *c0 = p;
    Put32(&p, I2S_IID); Put32(&p, 0x08001019); Put32(&p, 16); Put32(&p, 0);
    Put32(&p, 0); Put32(&p, 0); Put16(&p, 2); Put16(&p, 1);
    p = c0 + ALIGN8((size_t)(p - c0));
    uint8_t *c1 = p;
    Put32(&p, I2S_IID); Put32(&p, 0x08001017); Put32(&p, 16); Put32(&p, 0);
    Put32(&p, 48000); Put16(&p, 32); Put16(&p, 2); Put32(&p, 1);
    p = c1 + ALIGN8((size_t)(p - c1));
    uint8_t *c2 = p;
    Put32(&p, I2S_IID); Put32(&p, 0x08001018); Put32(&p, 8); Put32(&p, 0); Put32(&p, 1);
    p = c2 + ALIGN8((size_t)(p - c2));
    if (SendGprSync(APM_IID, APM_CMD_SET_CFG, icfg, (uint32_t)(p - icfg), true, 0, NULL, NULL) < 0) {
        StopSpfLocked();
        return false;
    }

    uint8_t scfg[64];
    memset(scfg, 0, sizeof(scfg));
    p = scfg;
    Put32(&p, SHMEM_IID); Put32(&p, 0x0800100C); Put32(&p, 32); Put32(&p, 0);
    Put32(&p, 1); Put32(&p, 0x09001000); Put32(&p, 20);
    Put32(&p, 48000); Put16(&p, 32); Put16(&p, 1); Put16(&p, 32); Put16(&p, 31); Put16(&p, 1); Put16(&p, 2);
    *p++ = 1; *p++ = 2;
    p = scfg + ALIGN8((size_t)(p - scfg));
    if (SendGprSync(SHMEM_IID, APM_CMD_SET_CFG, scfg, (uint32_t)(p - scfg), true, 0, NULL, NULL) < 0) {
        StopSpfLocked();
        return false;
    }

    uint8_t mgmt[32];
    memset(mgmt, 0, sizeof(mgmt));
    p = mgmt;
    Put32(&p, APM_IID); Put32(&p, 0x08001005); Put32(&p, 16); Put32(&p, 0);
    Put32(&p, 2); Put32(&p, SG1_ID); Put32(&p, SG2_ID);
    if (SendGprSync(APM_IID, APM_CMD_GRAPH_PREPARE, mgmt, 32, true, 0, NULL, NULL) < 0 ||
        SendGprSync(APM_IID, APM_CMD_GRAPH_START, mgmt, 32, true, 0, NULL, NULL) < 0) {
        StopSpfLocked();
        return false;
    }

    g_st.started = true;
    g_st.curSlot = 0;
    g_st.inFlight = 0;
    AUDIO_FUNC_LOGI("SM8850 AudioReach SPF 48kHz 32-bit stereo playback started (mem=0x%{public}x)", g_st.memHandle);
    return true;
}

static bool QueueSlotLocked(uint32_t slotIdx, uint32_t bytes)
{
    uint8_t pkt[sizeof(struct GprHdr) + 44];
    memset(pkt, 0, sizeof(pkt));
    struct GprHdr *h = (struct GprHdr *)pkt;
    h->header = (((uint32_t)sizeof(struct GprHdr) / 4u) << 4) | ((uint32_t)sizeof(pkt) << 8);
    h->dstDomainId = GPR_DOMAIN_ADSP;
    h->srcDomainId = GPR_DOMAIN_APPS;
    h->srcPort = SRC_PORT;
    h->dstPort = SHMEM_IID;
    h->token = g_st.nextTok++;
    h->opcode = DATA_CMD_WR_BUF_V2;
    uint8_t *p = pkt + sizeof(struct GprHdr);
    Put32(&p, slotIdx * PERIOD_BYTES);
    Put32(&p, 0);
    Put32(&p, g_st.memHandle);
    Put32(&p, bytes);

    if (write(g_st.afd, pkt, sizeof(pkt)) < 0) {
        return false;
    }
    g_st.inFlight++;
    return true;
}

static int32_t ReadS24(const uint8_t *q)
{
    return ((int32_t)q[0] << 8) | ((int32_t)q[1] << 16) | ((int32_t)q[2] << 24);
}

static void WritePcmLocked(const uint8_t *src, size_t inBytes)
{
    if (!src || inBytes == 0) return;
    if (!g_st.started && !StartSpfLocked()) return;

    uint32_t ch = (g_st.channels == 1) ? 1u : 2u;
    size_t bps = 2;
    if (g_st.format == AUDIO_FORMAT_TYPE_PCM_32_BIT) bps = 4;
    else if (g_st.format == AUDIO_FORMAT_TYPE_PCM_24_BIT) bps = 3;
    else if (g_st.format == AUDIO_FORMAT_TYPE_PCM_8_BIT) bps = 1;
    size_t inFrameBytes = bps * ch;
    size_t frames = inBytes / inFrameBytes;
    if (frames == 0) return;

    float scale = 0.0f;
    if (!g_st.muted && !g_st.paused) {
        float v = g_st.volume / 100.0f;
        if (v < 0.0f) v = 0.0f;
        if (v > 1.0f) v = 1.0f;
        scale = v * v * 0.60f;
    }

    const size_t maxOutFrames = PERIOD_BYTES / 8;
    size_t offsetFrames = 0;
    while (offsetFrames < frames) {
        size_t chunk = frames - offsetFrames;
        if (chunk > maxOutFrames) chunk = maxOutFrames;

        while (g_st.inFlight >= MAX_IN_FLIGHT) {
            DrainDoneBuffers(200);
            if (g_st.inFlight >= MAX_IN_FLIGHT) break;
        }

        uint32_t slot = g_st.curSlot;
        int32_t *dst = (int32_t *)(g_st.ringVirt + slot * PERIOD_BYTES);
        const uint8_t *sptr = src + offsetFrames * inFrameBytes;

        bool nonZero = false;
        for (size_t i = 0; i < chunk; i++) {
            float l = 0.0f, r = 0.0f;
            if (bps == 2) {
                int16_t sl = 0, sr = 0;
                memcpy(&sl, sptr + i * inFrameBytes, 2);
                if (ch == 2) memcpy(&sr, sptr + i * inFrameBytes + 2, 2);
                else sr = sl;
                l = (float)sl * 65536.0f;
                r = (float)sr * 65536.0f;
            } else if (bps == 4) {
                int32_t sl = 0, sr = 0;
                memcpy(&sl, sptr + i * inFrameBytes, 4);
                if (ch == 2) memcpy(&sr, sptr + i * inFrameBytes + 4, 4);
                else sr = sl;
                l = (float)sl;
                r = (float)sr;
            } else if (bps == 3) {
                l = (float)ReadS24(sptr + i * inFrameBytes);
                r = (ch == 2) ? (float)ReadS24(sptr + i * inFrameBytes + 3) : l;
            } else {
                int32_t sl = ((int32_t)sptr[i * inFrameBytes] - 128) << 24;
                int32_t sr = (ch == 2) ? (((int32_t)sptr[i * inFrameBytes + 1] - 128) << 24) : sl;
                l = (float)sl;
                r = (float)sr;
            }
            int32_t ol = (int32_t)(l * scale);
            int32_t or_ = (int32_t)(r * scale);
            if (ol != 0 || or_ != 0) nonZero = true;
            dst[i * 2]     = ol;
            dst[i * 2 + 1] = or_;
        }

        if (QueueSlotLocked(slot, (uint32_t)(chunk * 8))) {
            g_st.curSlot = (g_st.curSlot + 1) % NUM_PERIODS;
            g_st.totalFrames += chunk;
            if (nonZero) {
                g_st.silentBufs = 0;
                if (!g_st.ampsAwake) {
                    WakeAllAmps();
                }
            } else if (g_st.ampsAwake && ++g_st.silentBufs >= 45) {
                SleepAllAmps();
                g_st.silentBufs = 0;
            }
        }
        offsetFrames += chunk;
    }
    DrainDoneBuffers(0);
}

__attribute__((visibility("default")))
int32_t AudioGetAllCardInfo(struct AudioAdapterDescriptor **descs, int32_t *sndCardNum)
{
    if (descs == NULL || sndCardNum == NULL) {
        return HDF_ERR_INVALID_PARAM;
    }
    if (*descs == NULL) {
        *descs = (struct AudioAdapterDescriptor *)OsalMemCalloc(sizeof(struct AudioAdapterDescriptor));
        if (*descs == NULL) {
            return HDF_ERR_MALLOC_FAIL;
        }
    }
    *sndCardNum = 1;
    (*descs)[0].adapterName = strdup("primary");
#ifdef AUDIO_HDI_SERVICE_MODE
    (*descs)[0].portsLen = 3;
#else
    (*descs)[0].portNum = 3;
#endif
    (*descs)[0].ports = (struct AudioPort *)OsalMemCalloc(sizeof(struct AudioPort) * 3);
    if ((*descs)[0].ports == NULL) {
        return HDF_ERR_MALLOC_FAIL;
    }
    (*descs)[0].ports[0].dir = PORT_OUT;
    (*descs)[0].ports[0].portId = 0;
    (*descs)[0].ports[0].portName = strdup("AOP");
    (*descs)[0].ports[1].dir = PORT_IN;
    (*descs)[0].ports[1].portId = 0;
    (*descs)[0].ports[1].portName = strdup("AIP");
    (*descs)[0].ports[2].dir = PORT_OUT_IN;
    (*descs)[0].ports[2].portId = 0;
    (*descs)[0].ports[2].portName = strdup("AIOP");
    AUDIO_FUNC_LOGI("SM8850 AudioGetAllCardInfo returned primary (6x TFA9866 SPF)");
    return HDF_SUCCESS;
}

__attribute__((visibility("default")))
struct DevHandle *AudioBindService(const char *name)
{
    if (name == NULL) return NULL;
    struct DevHandle *handle = (struct DevHandle *)OsalMemCalloc(sizeof(struct DevHandle));
    AUDIO_FUNC_LOGI("SM8850 AudioBindService(%{public}s) -> %{public}p", name, handle);
    return handle;
}

__attribute__((visibility("default")))
void AudioCloseService(const struct DevHandle *handle)
{
    if (handle != NULL) {
        OsalMemFree((void *)handle);
    }
}

__attribute__((visibility("default")))
int32_t AudioInterfaceLibModeRender(
    const struct DevHandle *handle, struct AudioHwRenderParam *handleData, int cmdId)
{
    (void)handle;
    if (handleData == NULL) {
        return HDF_ERR_INVALID_PARAM;
    }

    pthread_mutex_lock(&g_st.mtx);
    int32_t ret = HDF_SUCCESS;
    switch (cmdId) {
        case AUDIO_DRV_PCM_IOCTRL_RENDER_OPEN:
            g_st.opened = true;
            g_st.paused = false;
            g_st.totalFrames = 0;
            AUDIO_FUNC_LOGI("SM8850 RENDER_OPEN");
            break;

        case AUDIO_DRV_PCM_IOCTL_HW_PARAMS:
            g_st.sampleRate = handleData->frameRenderMode.attrs.sampleRate ?
                              handleData->frameRenderMode.attrs.sampleRate : 48000;
            g_st.channels   = handleData->frameRenderMode.attrs.channelCount ?
                              handleData->frameRenderMode.attrs.channelCount : 2;
            g_st.format     = handleData->frameRenderMode.attrs.format;
            AUDIO_FUNC_LOGI("SM8850 HW_PARAMS rate=%{public}u ch=%{public}u fmt=%{public}d",
                            g_st.sampleRate, g_st.channels, g_st.format);
            break;

        case AUDIO_DRV_PCM_IOCTL_PREPARE:
            break;

        case AUDIO_DRV_PCM_IOCTRL_START:
            g_st.paused = false;
            ret = StartSpfLocked() ? HDF_SUCCESS : HDF_FAILURE;
            break;

        case AUDIO_DRV_PCM_IOCTL_WRITE: {
            size_t bytes = (size_t)handleData->frameRenderMode.bufferSize;
            if (bytes == 0 && handleData->frameRenderMode.bufferFrameSize > 0) {
                size_t bps = (g_st.format == AUDIO_FORMAT_TYPE_PCM_32_BIT) ? 4 : 2;
                bytes = (size_t)handleData->frameRenderMode.bufferFrameSize *
                        bps * (g_st.channels ? g_st.channels : 2);
            }
            WritePcmLocked((const uint8_t *)handleData->frameRenderMode.buffer, bytes);
            handleData->frameRenderMode.frames = g_st.totalFrames;
            break;
        }

        case AUDIO_DRV_PCM_IOCTRL_STOP:
            StopSpfLocked();
            break;

        case AUDIO_DRV_PCM_IOCTRL_RENDER_CLOSE:
            StopSpfLocked();
            g_st.opened = false;
            AUDIO_FUNC_LOGI("SM8850 RENDER_CLOSE");
            break;

        case AUDIODRV_CTL_IOCTL_PAUSE_WRITE:
            g_st.paused = handleData->renderMode.ctlParam.pause;
            if (g_st.paused) {
                SleepAllAmps();
            }
            break;

        case AUDIODRV_CTL_IOCTL_ELEM_WRITE:
            g_st.volume = handleData->renderMode.ctlParam.volume;
            AUDIO_FUNC_LOGI("SM8850 SetVolume=%{public}.1f", g_st.volume);
            break;

        case AUDIODRV_CTL_IOCTL_ELEM_READ:
            handleData->renderMode.ctlParam.volume = g_st.volume;
            break;

        case AUDIODRV_CTL_IOCTL_VOL_THRESHOLD_READ:
            handleData->renderMode.ctlParam.volThreshold.volMin = 0;
            handleData->renderMode.ctlParam.volThreshold.volMax = 100;
            break;

        case AUDIODRV_CTL_IOCTL_MUTE_WRITE:
            g_st.muted = handleData->renderMode.ctlParam.mute;
            break;

        case AUDIODRV_CTL_IOCTL_MUTE_READ:
            handleData->renderMode.ctlParam.mute = g_st.muted;
            break;

        case AUDIODRV_CTL_IOCTL_GAIN_WRITE:
            g_st.gain = handleData->renderMode.ctlParam.audioGain.gain;
            break;

        case AUDIODRV_CTL_IOCTL_GAIN_READ:
            handleData->renderMode.ctlParam.audioGain.gain = g_st.gain;
            break;

        case AUDIODRV_CTL_IOCTL_GAINTHRESHOLD_READ:
            handleData->renderMode.ctlParam.audioGain.gainMin = 0.0f;
            handleData->renderMode.ctlParam.audioGain.gainMax = 1.0f;
            break;

        case AUDIODRV_CTL_IOCTL_CHANNEL_MODE_WRITE:
            g_st.chMode = handleData->frameRenderMode.mode;
            break;

        case AUDIODRV_CTL_IOCTL_CHANNEL_MODE_READ:
            handleData->frameRenderMode.mode = g_st.chMode;
            break;

        case AUDIO_DRV_PCM_IOCTL_MMAP_POSITION:
            handleData->frameRenderMode.frames = g_st.totalFrames;
            break;

        default:
            break;
    }
    pthread_mutex_unlock(&g_st.mtx);
    return ret;
}
