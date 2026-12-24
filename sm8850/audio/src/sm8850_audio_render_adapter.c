/*
 * Copyright (c) 2026 OnePlus Pad 3 Pro OpenHarmony Port
 * SPDX-License-Identifier: Apache-2.0
 *
 * OpenHarmony 7.0 Primary Audio Render Adapter (libaudio_render_adapter.z.so)
 * for Qualcomm SM8850 (AudioReach SPF over shared Sm8850SpfBus)
 * driving 6x NXP TFA9866 Smart Speaker Amplifiers over Primary LPAIF I2S/TDM.
 */

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "audio_if_lib_render.h"
#include "audio_uhdf_log.h"
#include "osal_mem.h"
#include "sm8850_spf_bus.h"

#ifdef HDF_LOG_TAG
#undef HDF_LOG_TAG
#endif
#define HDF_LOG_TAG SM8850_AUDIO_RENDER

#define SG1_ID                  0x00004001u
#define SG2_ID                  0x00004002u
#define CONT1_ID                0x00005001u
#define CONT2_ID                0x00005002u
#define SHMEM_IID               0x00006001u
#define I2S_IID                 0x00006002u

#define MOD_WR_SHMEM_EP         0x07001000u
#define MOD_I2S_SINK            0x0700100Au
#define CONT_CAP_GC             0x0B001001u

#define NUM_PERIODS             8u
#define PERIOD_BYTES            16384u
#define RING_BYTES              (NUM_PERIODS * PERIOD_BYTES)
#define MAX_IN_FLIGHT           3u

static const char *const g_leftAmps[3]  = { "0-0034",  "0-0036",  "0-0037" };
static const char *const g_rightAmps[3] = { "22-0034", "22-0036", "22-0037" };

struct Sm8850AudioState {
    pthread_mutex_t mtx;
    int pfdTdm;
    int dmaBufFd;
    uint8_t *ringVirt;
    uint32_t memHandle;
    uint32_t nextTok;
    uint32_t curSlot;
    uint32_t inFlight;
    uint32_t silentBufs;
    bool spfAcquired;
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
    .pfdTdm = -1,
    .dmaBufFd = -1,
    .ringVirt = NULL,
    .memHandle = 0,
    .nextTok = 1,
    .curSlot = 0,
    .inFlight = 0,
    .silentBufs = 0,
    .spfAcquired = false,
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

static void DrainDoneBuffers(int timeoutMs)
{
    while (g_st.inFlight > 0) {
        uint8_t rb[128];
        int r = Sm8850SpfPopData(SPF_CLIENT_RENDER, rb, sizeof(rb), timeoutMs);
        if (r <= 0) break;
        if (r >= (int)sizeof(struct SpfGprHdr)) {
            struct SpfGprHdr *rh = (struct SpfGprHdr *)rb;
            if (rh->opcode == DATA_RSP_WR_BUF_DONE_V2 && g_st.inFlight > 0) {
                g_st.inFlight--;
            }
        }
        timeoutMs = 0;
    }
}

static void CloseRenderSubgraphsLocked(void)
{
    uint8_t mgmt[32];
    memset(mgmt, 0, sizeof(mgmt));
    uint8_t *p = mgmt;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001005); SpfPut32(&p, 16); SpfPut32(&p, 0);
    SpfPut32(&p, 2); SpfPut32(&p, SG1_ID); SpfPut32(&p, SG2_ID);
    Sm8850SpfSendSync(SPF_CLIENT_RENDER, APM_IID, APM_CMD_GRAPH_STOP, mgmt, 32, true, 0, NULL, NULL);
    Sm8850SpfSendSync(SPF_CLIENT_RENDER, APM_IID, APM_CMD_GRAPH_CLOSE, mgmt, 32, true, 0, NULL, NULL);
}

static void StopSpfLocked(void)
{
    SleepAllAmps();
    if (g_st.started && g_st.spfAcquired) {
        CloseRenderSubgraphsLocked();

        uint8_t clkRel[24];
        memset(clkRel, 0, sizeof(clkRel));
        uint8_t *p = clkRel;
        SpfPut32(&p, PRM_IID); SpfPut32(&p, 0x0800102C); SpfPut32(&p, 8); SpfPut32(&p, 0);
        SpfPut32(&p, 1); SpfPut32(&p, 0x100);
        uint8_t rsp[16];
        size_t rlen = sizeof(rsp);
        Sm8850SpfSendSync(SPF_CLIENT_RENDER, PRM_IID, PRM_CMD_REL_HW_RSC, clkRel, 24, true,
                          PRM_RSP_REL_HW_RSC, rsp, &rlen);
    }
    if (g_st.spfAcquired) {
        Sm8850SpfUnmapFreeMem(SPF_CLIENT_RENDER, g_st.dmaBufFd, g_st.ringVirt, RING_BYTES, g_st.memHandle);
        g_st.dmaBufFd = -1;
        g_st.ringVirt = NULL;
        g_st.memHandle = 0;
        Sm8850SpfRelease(SPF_CLIENT_RENDER);
        g_st.spfAcquired = false;
    }
    if (g_st.pfdTdm >= 0) {
        close(g_st.pfdTdm);
        g_st.pfdTdm = -1;
    }
    g_st.started = false;
    g_st.inFlight = 0;
    g_st.curSlot = 0;
}

static bool StartSpfLocked(void)
{
    if (g_st.started) return true;

    g_st.pfdTdm = open("/dev/snd/pcmC0D14p", O_RDWR | O_NONBLOCK);
    if (Sm8850SpfAcquire(SPF_CLIENT_RENDER) < 0) {
        StopSpfLocked();
        return false;
    }
    g_st.spfAcquired = true;

    if (Sm8850SpfAllocMapMem(SPF_CLIENT_RENDER, RING_BYTES,
                             &g_st.dmaBufFd, &g_st.ringVirt, &g_st.memHandle) < 0) {
        StopSpfLocked();
        return false;
    }

    uint8_t clkReq[36];
    memset(clkReq, 0, sizeof(clkReq));
    uint8_t *p = clkReq;
    SpfPut32(&p, PRM_IID); SpfPut32(&p, 0x0800102C); SpfPut32(&p, 20); SpfPut32(&p, 0);
    SpfPut32(&p, 1); SpfPut32(&p, 0x100); SpfPut32(&p, 3072000); SpfPut32(&p, 1); SpfPut32(&p, 0);
    uint8_t prmRsp[16];
    size_t rlen = sizeof(prmRsp);
    if (Sm8850SpfSendSync(SPF_CLIENT_RENDER, PRM_IID, PRM_CMD_REQ_HW_RSC, clkReq, sizeof(clkReq), true,
                          PRM_RSP_REQ_HW_RSC, prmRsp, &rlen) < 0) {
        StopSpfLocked();
        return false;
    }

    uint8_t gbuf[1024];
    memset(gbuf, 0, sizeof(gbuf));
    p = gbuf;

    uint8_t *s0 = p;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001001); SpfPut32(&p, 96); SpfPut32(&p, 0); SpfPut32(&p, 2);
    SpfPut32(&p, SG1_ID); SpfPut32(&p, 3);
    SpfPut32(&p, 0x0800100E); SpfPut32(&p, 4); SpfPut32(&p, 2);
    SpfPut32(&p, 0x0800100F); SpfPut32(&p, 4); SpfPut32(&p, 2);
    SpfPut32(&p, 0x08001010); SpfPut32(&p, 4); SpfPut32(&p, 1);
    SpfPut32(&p, SG2_ID); SpfPut32(&p, 3);
    SpfPut32(&p, 0x0800100E); SpfPut32(&p, 4); SpfPut32(&p, 2);
    SpfPut32(&p, 0x0800100F); SpfPut32(&p, 4); SpfPut32(&p, 2);
    SpfPut32(&p, 0x08001010); SpfPut32(&p, 4); SpfPut32(&p, 1);
    p = s0 + SPF_ALIGN8((size_t)(p - s0));

    uint8_t *s1 = p;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001000); SpfPut32(&p, 128); SpfPut32(&p, 0); SpfPut32(&p, 2);
    SpfPut32(&p, CONT1_ID); SpfPut32(&p, 4);
    SpfPut32(&p, 0x08001011); SpfPut32(&p, 8); SpfPut32(&p, 1); SpfPut32(&p, CONT_CAP_GC);
    SpfPut32(&p, 0x08001012); SpfPut32(&p, 4); SpfPut32(&p, 1);
    SpfPut32(&p, 0x08001013); SpfPut32(&p, 4); SpfPut32(&p, 16384);
    SpfPut32(&p, 0x08001014); SpfPut32(&p, 4); SpfPut32(&p, 2);
    SpfPut32(&p, CONT2_ID); SpfPut32(&p, 4);
    SpfPut32(&p, 0x08001011); SpfPut32(&p, 8); SpfPut32(&p, 1); SpfPut32(&p, CONT_CAP_GC);
    SpfPut32(&p, 0x08001012); SpfPut32(&p, 4); SpfPut32(&p, 4);
    SpfPut32(&p, 0x08001013); SpfPut32(&p, 4); SpfPut32(&p, 16384);
    SpfPut32(&p, 0x08001014); SpfPut32(&p, 4); SpfPut32(&p, 2);
    p = s1 + SPF_ALIGN8((size_t)(p - s1));

    uint8_t *s2 = p;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001002); SpfPut32(&p, 48); SpfPut32(&p, 0); SpfPut32(&p, 2);
    SpfPut32(&p, SG1_ID); SpfPut32(&p, CONT1_ID); SpfPut32(&p, 1); SpfPut32(&p, MOD_WR_SHMEM_EP); SpfPut32(&p, SHMEM_IID);
    SpfPut32(&p, SG2_ID); SpfPut32(&p, CONT2_ID); SpfPut32(&p, 1); SpfPut32(&p, MOD_I2S_SINK);    SpfPut32(&p, I2S_IID);
    p = s2 + SPF_ALIGN8((size_t)(p - s2));

    uint8_t *s3 = p;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001003); SpfPut32(&p, 56); SpfPut32(&p, 0); SpfPut32(&p, 2);
    SpfPut32(&p, SHMEM_IID); SpfPut32(&p, 1); SpfPut32(&p, 0x08001015); SpfPut32(&p, 8); SpfPut32(&p, 0); SpfPut32(&p, 1);
    SpfPut32(&p, I2S_IID);   SpfPut32(&p, 1); SpfPut32(&p, 0x08001015); SpfPut32(&p, 8); SpfPut32(&p, 1); SpfPut32(&p, 0);
    p = s3 + SPF_ALIGN8((size_t)(p - s3));

    uint8_t *s4 = p;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001004); SpfPut32(&p, 24); SpfPut32(&p, 0); SpfPut32(&p, 1);
    SpfPut32(&p, SHMEM_IID); SpfPut32(&p, 1); SpfPut32(&p, I2S_IID); SpfPut32(&p, 2);
    p = s4 + SPF_ALIGN8((size_t)(p - s4));

    uint32_t gbufLen = (uint32_t)(p - gbuf);
    if (Sm8850SpfSendSync(SPF_CLIENT_RENDER, APM_IID, APM_CMD_GRAPH_OPEN, gbuf, gbufLen, true, 0, NULL, NULL) < 0) {
        CloseRenderSubgraphsLocked();
        if (Sm8850SpfSendSync(SPF_CLIENT_RENDER, APM_IID, APM_CMD_GRAPH_OPEN, gbuf, gbufLen, true, 0, NULL, NULL) < 0) {
            StopSpfLocked();
            return false;
        }
    }

    uint8_t icfg[128];
    memset(icfg, 0, sizeof(icfg));
    p = icfg;
    uint8_t *c0 = p;
    SpfPut32(&p, I2S_IID); SpfPut32(&p, 0x08001019); SpfPut32(&p, 16); SpfPut32(&p, 0);
    SpfPut32(&p, 0); SpfPut32(&p, 0); SpfPut16(&p, 2); SpfPut16(&p, 1);
    p = c0 + SPF_ALIGN8((size_t)(p - c0));
    uint8_t *c1 = p;
    SpfPut32(&p, I2S_IID); SpfPut32(&p, 0x08001017); SpfPut32(&p, 16); SpfPut32(&p, 0);
    SpfPut32(&p, 48000); SpfPut16(&p, 32); SpfPut16(&p, 2); SpfPut32(&p, 1);
    p = c1 + SPF_ALIGN8((size_t)(p - c1));
    uint8_t *c2 = p;
    SpfPut32(&p, I2S_IID); SpfPut32(&p, 0x08001018); SpfPut32(&p, 8); SpfPut32(&p, 0); SpfPut32(&p, 1);
    p = c2 + SPF_ALIGN8((size_t)(p - c2));
    if (Sm8850SpfSendSync(SPF_CLIENT_RENDER, APM_IID, APM_CMD_SET_CFG, icfg, (uint32_t)(p - icfg),
                          true, 0, NULL, NULL) < 0) {
        StopSpfLocked();
        return false;
    }

    uint8_t scfg[64];
    memset(scfg, 0, sizeof(scfg));
    p = scfg;
    SpfPut32(&p, SHMEM_IID); SpfPut32(&p, 0x0800100C); SpfPut32(&p, 32); SpfPut32(&p, 0);
    SpfPut32(&p, 1); SpfPut32(&p, 0x09001000); SpfPut32(&p, 20);
    SpfPut32(&p, 48000); SpfPut16(&p, 32); SpfPut16(&p, 1); SpfPut16(&p, 32); SpfPut16(&p, 31); SpfPut16(&p, 1); SpfPut16(&p, 2);
    *p++ = 1; *p++ = 2;
    p = scfg + SPF_ALIGN8((size_t)(p - scfg));
    if (Sm8850SpfSendSync(SPF_CLIENT_RENDER, SHMEM_IID, APM_CMD_SET_CFG, scfg, (uint32_t)(p - scfg),
                          true, 0, NULL, NULL) < 0) {
        StopSpfLocked();
        return false;
    }

    uint8_t mgmt[32];
    memset(mgmt, 0, sizeof(mgmt));
    p = mgmt;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001005); SpfPut32(&p, 16); SpfPut32(&p, 0);
    SpfPut32(&p, 2); SpfPut32(&p, SG1_ID); SpfPut32(&p, SG2_ID);
    if (Sm8850SpfSendSync(SPF_CLIENT_RENDER, APM_IID, APM_CMD_GRAPH_PREPARE, mgmt, 32, true, 0, NULL, NULL) < 0 ||
        Sm8850SpfSendSync(SPF_CLIENT_RENDER, APM_IID, APM_CMD_GRAPH_START, mgmt, 32, true, 0, NULL, NULL) < 0) {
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
    uint8_t pkt[sizeof(struct SpfGprHdr) + 44];
    memset(pkt, 0, sizeof(pkt));
    struct SpfGprHdr *h = (struct SpfGprHdr *)pkt;
    h->header = (((uint32_t)sizeof(struct SpfGprHdr) / 4u) << 4) | ((uint32_t)sizeof(pkt) << 8);
    h->dstDomainId = GPR_DOMAIN_ADSP;
    h->srcDomainId = GPR_DOMAIN_APPS;
    h->srcPort = SPF_RENDER_SRC_PORT;
    h->dstPort = SHMEM_IID;
    h->token = g_st.nextTok++;
    h->opcode = DATA_CMD_WR_BUF_V2;
    uint8_t *p = pkt + sizeof(struct SpfGprHdr);
    SpfPut32(&p, slotIdx * PERIOD_BYTES);
    SpfPut32(&p, 0);
    SpfPut32(&p, g_st.memHandle);
    SpfPut32(&p, bytes);

    if (Sm8850SpfWriteRaw(pkt, sizeof(pkt)) < 0) {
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
    AUDIO_FUNC_LOGI("SM8850 AudioGetAllCardInfo returned primary (6x TFA9866 SPF shared bus)");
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

        default:
            break;
    }
    pthread_mutex_unlock(&g_st.mtx);
    return ret;
}
