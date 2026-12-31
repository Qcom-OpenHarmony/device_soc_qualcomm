/*
 * Copyright (c) 2026 OnePlus Pad 3 Pro OpenHarmony Port
 * SPDX-License-Identifier: Apache-2.0
 *
 * OpenHarmony 7.0 Primary Audio Render Adapter (libaudio_render_adapter.z.so)
 * for Qualcomm SM8850 (AudioReach SPF over shared Sm8850SpfBus)
 * driving 6x NXP TFA9866 Smart Speaker Amplifiers (4x 7-ohm mid-high + 2x 4.8-ohm woofers)
 * over Primary LPAIF I2S/TDM, with:
 *   - Tablet Bass DSP (45 Hz sub-bass protection HPF + +6.5 dB @ 115 Hz low-shelf bass boost + soft limiter)
 *   - Fast / Low-Latency MMAP channel (5ms period, shared memfd ring buffer + RT pump thread)
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <time.h>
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
#define MAX_IN_FLIGHT           6u

/* Fast / MMAP ultra-low-latency channel parameters (48 kHz stereo: 120 frames = 2.5 ms, 960 frames = 20 ms ring) */
#define MMAP_TRANSFER_FRAMES    120u
#define MMAP_TOTAL_FRAMES       960u

/* Concurrent normal + fast software mixer ring (4096 stereo float frames = 85.3 ms @ 48 kHz) */
#define NORMAL_MIX_RING_FRAMES  4096u
#define NORMAL_MIX_RING_MASK    (NORMAL_MIX_RING_FRAMES - 1u)

static const char *const g_leftAmps[3]  = { "0-0034",  "0-0036",  "0-0037" };
static const char *const g_rightAmps[3] = { "22-0034", "22-0036", "22-0037" };

/* Biquad filter state (Direct Form II Transposed) */
struct BiquadState {
    float b0, b1, b2, a1, a2;
    float z1[2];
    float z2[2];
};

struct BassDsp {
    bool initialized;
    uint32_t sampleRate;
    struct BiquadState hpf;   /* 45 Hz 2nd-order Butterworth sub-bass protection HPF */
    struct BiquadState shelf; /* +6.5 dB @ 115 Hz low-shelf bass boost for 2x 4.8-ohm woofers */
};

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
    int normalOpenCount;

    /* Fast / MMAP low-latency stream state */
    const struct DevHandle *mmapHandle;
    int mmapFd;
    uint8_t *mmapVirt;
    size_t mmapBytes;
    uint32_t mmapTotalFrames;
    uint32_t mmapTransferFrames;
    uint32_t mmapSampleRate;
    uint32_t mmapChannels;
    enum AudioFormat mmapFormat;
    uint32_t mmapPosSeq;
    uint64_t mmapFrames;
    int64_t mmapTickSec;
    int64_t mmapTickNsec;
    bool mmapRunning;
    bool mmapThreadValid;
    pthread_t mmapThread;

    /* Concurrent normal-stream mixer ring when Fast/MMAP pump is active */
    float normalMixBuf[NORMAL_MIX_RING_FRAMES * 2];
    uint32_t normalMixHead;
    uint32_t normalMixTail;

    /* Tablet bass enhancement DSP */
    struct BassDsp dsp;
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
    .normalOpenCount = 0,
    .mmapHandle = NULL,
    .mmapFd = -1,
    .mmapVirt = NULL,
    .mmapBytes = 0,
    .mmapTotalFrames = 0,
    .mmapTransferFrames = 0,
    .mmapSampleRate = 48000,
    .mmapChannels = 2,
    .mmapFormat = AUDIO_FORMAT_TYPE_PCM_16_BIT,
    .mmapPosSeq = 0,
    .mmapFrames = 0,
    .mmapTickSec = 0,
    .mmapTickNsec = 0,
    .mmapRunning = false,
    .mmapThreadValid = false,
};

static inline void PublishMmapPos(uint64_t frames, const struct timespec *ts)
{
    uint32_t seq = __atomic_load_n(&g_st.mmapPosSeq, __ATOMIC_RELAXED);
    __atomic_store_n(&g_st.mmapPosSeq, seq + 1u, __ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&g_st.mmapFrames, frames, __ATOMIC_RELAXED);
    __atomic_store_n(&g_st.mmapTickSec, ts ? (int64_t)ts->tv_sec : 0, __ATOMIC_RELAXED);
    __atomic_store_n(&g_st.mmapTickNsec, ts ? (int64_t)ts->tv_nsec : 0, __ATOMIC_RELAXED);
    __atomic_store_n(&g_st.mmapPosSeq, seq + 2u, __ATOMIC_RELEASE);
}

static inline void ReadMmapPos(uint64_t *frames, int64_t *tvSec, int64_t *tvNSec)
{
    for (;;) {
        uint32_t s1 = __atomic_load_n(&g_st.mmapPosSeq, __ATOMIC_ACQUIRE);
        if (s1 & 1u) {
            continue;
        }
        uint64_t f = __atomic_load_n(&g_st.mmapFrames, __ATOMIC_RELAXED);
        int64_t sec = __atomic_load_n(&g_st.mmapTickSec, __ATOMIC_RELAXED);
        int64_t nsec = __atomic_load_n(&g_st.mmapTickNsec, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t s2 = __atomic_load_n(&g_st.mmapPosSeq, __ATOMIC_ACQUIRE);
        if (s1 == s2) {
            *frames = f;
            *tvSec = sec;
            *tvNSec = nsec;
            return;
        }
    }
}

static void BiquadInitHpf(struct BiquadState *bq, float fs, float fc, float q)
{
    const float pi = 3.14159265358979323846f;
    float w0 = 2.0f * pi * fc / fs;
    float cosw0 = cosf(w0);
    float sinw0 = sinf(w0);
    float alpha = sinw0 / (2.0f * q);
    float a0 = 1.0f + alpha;

    bq->b0 = ((1.0f + cosw0) * 0.5f) / a0;
    bq->b1 = (-(1.0f + cosw0)) / a0;
    bq->b2 = ((1.0f + cosw0) * 0.5f) / a0;
    bq->a1 = (-2.0f * cosw0) / a0;
    bq->a2 = (1.0f - alpha) / a0;
    bq->z1[0] = bq->z1[1] = 0.0f;
    bq->z2[0] = bq->z2[1] = 0.0f;
}

static void BiquadInitLowShelf(struct BiquadState *bq, float fs, float fc, float gainDb, float slope)
{
    const float pi = 3.14159265358979323846f;
    float a = powf(10.0f, gainDb / 40.0f);
    float w0 = 2.0f * pi * fc / fs;
    float cosw0 = cosf(w0);
    float sinw0 = sinf(w0);
    float alpha = sinw0 * 0.5f * sqrtf((a + 1.0f / a) * (1.0f / slope - 1.0f) + 2.0f);
    float twoSqrtAAlpha = 2.0f * sqrtf(a) * alpha;

    float a0 = (a + 1.0f) + (a - 1.0f) * cosw0 + twoSqrtAAlpha;
    bq->b0 = (a * ((a + 1.0f) - (a - 1.0f) * cosw0 + twoSqrtAAlpha)) / a0;
    bq->b1 = (2.0f * a * ((a - 1.0f) - (a + 1.0f) * cosw0)) / a0;
    bq->b2 = (a * ((a + 1.0f) - (a - 1.0f) * cosw0 - twoSqrtAAlpha)) / a0;
    bq->a1 = (-2.0f * ((a - 1.0f) + (a + 1.0f) * cosw0)) / a0;
    bq->a2 = ((a + 1.0f) + (a - 1.0f) * cosw0 - twoSqrtAAlpha) / a0;
    bq->z1[0] = bq->z1[1] = 0.0f;
    bq->z2[0] = bq->z2[1] = 0.0f;
}

static inline float BiquadStep(struct BiquadState *bq, int ch, float x)
{
    float y = bq->b0 * x + bq->z1[ch];
    bq->z1[ch] = bq->b1 * x - bq->a1 * y + bq->z2[ch];
    bq->z2[ch] = bq->b2 * x - bq->a2 * y;
    return y;
}

static void EnsureBassDspLocked(uint32_t sampleRate)
{
    if (sampleRate == 0) sampleRate = 48000;
    if (g_st.dsp.initialized && g_st.dsp.sampleRate == sampleRate) {
        return;
    }
    BiquadInitHpf(&g_st.dsp.hpf, (float)sampleRate, 45.0f, 0.7071f);
    BiquadInitLowShelf(&g_st.dsp.shelf, (float)sampleRate, 115.0f, 6.5f, 0.80f);
    g_st.dsp.sampleRate = sampleRate;
    g_st.dsp.initialized = true;
}

static inline float SoftLimit(float x)
{
    /* Smooth soft-knee limiter above +/-0.78 to prevent clipping on boosted bass transients */
    const float knee = 0.78f;
    const float ceiling = 0.98f;
    float ax = fabsf(x);
    if (ax <= knee) {
        return x;
    }
    float excess = ax - knee;
    float span = ceiling - knee;
    float compressed = knee + span * (excess / (excess + span));
    return (x < 0.0f) ? -compressed : compressed;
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
    AUDIO_FUNC_LOGI("SM8850 woke all 6 TFA9866 speaker amps (4x 7ohm + 2x 4.8ohm woofers)");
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
    EnsureBassDspLocked(g_st.sampleRate);
    AUDIO_FUNC_LOGI("SM8850 AudioReach SPF 48kHz 32-bit stereo playback started (mem=0x%{public}x, bass-dsp=on)", g_st.memHandle);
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

static size_t FormatBps(enum AudioFormat fmt)
{
    if (fmt == AUDIO_FORMAT_TYPE_PCM_32_BIT) return 4;
    if (fmt == AUDIO_FORMAT_TYPE_PCM_24_BIT) return 3;
    if (fmt == AUDIO_FORMAT_TYPE_PCM_8_BIT)  return 1;
    return 2;
}

static inline void DecodeSampleFrame(const uint8_t *p, uint32_t ch, size_t bps, float *fl, float *fr)
{
    const float invInt32 = 1.0f / 2147483648.0f;
    if (bps == 2) {
        int16_t sl = 0, sr = 0;
        memcpy(&sl, p, 2);
        if (ch == 2) memcpy(&sr, p + 2, 2);
        else sr = sl;
        *fl = (float)sl * (1.0f / 32768.0f);
        *fr = (float)sr * (1.0f / 32768.0f);
    } else if (bps == 4) {
        int32_t sl = 0, sr = 0;
        memcpy(&sl, p, 4);
        if (ch == 2) memcpy(&sr, p + 4, 4);
        else sr = sl;
        *fl = (float)sl * invInt32;
        *fr = (float)sr * invInt32;
    } else if (bps == 3) {
        *fl = (float)ReadS24(p) * invInt32;
        *fr = (ch == 2) ? ((float)ReadS24(p + 3) * invInt32) : *fl;
    } else {
        *fl = (float)(((int32_t)p[0] - 128) << 24) * invInt32;
        *fr = (ch == 2) ? ((float)(((int32_t)p[1] - 128) << 24) * invInt32) : *fl;
    }
}

static void WritePcmExLocked(const uint8_t *src, size_t inBytes,
                             uint32_t sampleRate, uint32_t channels, enum AudioFormat format,
                             bool mixNormal)
{
    if (!src || inBytes == 0) return;
    if (!g_st.started && !StartSpfLocked()) return;

    EnsureBassDspLocked(sampleRate);

    uint32_t ch = (channels == 1) ? 1u : 2u;
    size_t bps = FormatBps(format);
    size_t inFrameBytes = bps * ch;
    size_t frames = inBytes / inFrameBytes;
    if (frames == 0) return;

    float scale = 0.0f;
    if (!g_st.muted && !g_st.paused) {
        float v = g_st.volume / 100.0f;
        if (v < 0.0f) v = 0.0f;
        if (v > 1.0f) v = 1.0f;
        scale = v * v * 0.85f;
    }

    const float toInt32  = 2147483647.0f;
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
            float fl = 0.0f, fr = 0.0f;
            DecodeSampleFrame(sptr + i * inFrameBytes, ch, bps, &fl, &fr);

            if (mixNormal && g_st.normalMixTail != g_st.normalMixHead) {
                uint32_t idx = (g_st.normalMixTail++ & NORMAL_MIX_RING_MASK) * 2u;
                fl += g_st.normalMixBuf[idx];
                fr += g_st.normalMixBuf[idx + 1u];
            }

            if (scale > 0.0f) {
                /* 45 Hz sub-bass protection HPF + +6.5 dB @ 115 Hz low-shelf bass boost + soft limiter */
                fl = BiquadStep(&g_st.dsp.hpf, 0, fl);
                fr = BiquadStep(&g_st.dsp.hpf, 1, fr);
                fl = BiquadStep(&g_st.dsp.shelf, 0, fl);
                fr = BiquadStep(&g_st.dsp.shelf, 1, fr);
                fl = SoftLimit(fl * scale);
                fr = SoftLimit(fr * scale);
            } else {
                fl = 0.0f;
                fr = 0.0f;
            }

            int32_t ol = (int32_t)(fl * toInt32);
            int32_t or_ = (int32_t)(fr * toInt32);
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
            } else if (g_st.ampsAwake && ++g_st.silentBufs >= 600) {
                SleepAllAmps();
                g_st.silentBufs = 0;
            }
        }
        offsetFrames += chunk;
    }
    DrainDoneBuffers(0);
}

static void PushNormalMixLocked(const uint8_t *src, size_t inBytes)
{
    if (!src || inBytes == 0) return;
    uint32_t ch = (g_st.channels == 1) ? 1u : 2u;
    size_t bps = FormatBps(g_st.format);
    size_t inFrameBytes = bps * ch;
    size_t frames = inBytes / inFrameBytes;
    if (frames == 0) return;

    uint32_t sr = g_st.sampleRate ? g_st.sampleRate : 48000;
    for (size_t i = 0; i < frames; i++) {
        uint32_t used = g_st.normalMixHead - g_st.normalMixTail;
        if (used >= NORMAL_MIX_RING_FRAMES - 1u) {
            /* Drop oldest frame if producer outruns 85ms ring */
            g_st.normalMixTail++;
        }
        float fl = 0.0f, fr = 0.0f;
        DecodeSampleFrame(src + i * inFrameBytes, ch, bps, &fl, &fr);
        uint32_t idx = (g_st.normalMixHead++ & NORMAL_MIX_RING_MASK) * 2u;
        g_st.normalMixBuf[idx] = fl;
        g_st.normalMixBuf[idx + 1u] = fr;
    }
    g_st.totalFrames += frames;

    /* Gently pace normal writer to ~20-40ms ahead of MmapPumpThread so Browser stays 48kHz-synced */
    uint32_t queued = g_st.normalMixHead - g_st.normalMixTail;
    if (queued > 1440u) {
        uint32_t excess = queued - 960u;
        uint32_t sleepUs = (uint32_t)(((uint64_t)excess * 1000000ULL) / sr);
        if (sleepUs > 25000u) sleepUs = 25000u;
        pthread_mutex_unlock(&g_st.mtx);
        usleep(sleepUs);
        pthread_mutex_lock(&g_st.mtx);
    }
}

static void WritePcmLocked(const uint8_t *src, size_t inBytes)
{
    if (g_st.mmapRunning) {
        PushNormalMixLocked(src, inBytes);
    } else {
        WritePcmExLocked(src, inBytes, g_st.sampleRate, g_st.channels, g_st.format, false);
    }
}

static int CreateSharedMemFd(const char *name, size_t size)
{
    int fd = -1;
#ifdef __NR_memfd_create
    fd = (int)syscall(__NR_memfd_create, name, 0u);
#endif
    if (fd < 0) {
        return -1;
    }
    if (ftruncate(fd, (off_t)size) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static void *MmapPumpThread(void *arg)
{
    (void)arg;
    (void)pthread_setname_np(pthread_self(), "SM8850MmapPump");
    /* Elevate Fast/MMAP pump thread to SCHED_FIFO (or nice -19 fallback) and pin to SM8850 perf/prime cores (cpu 4..7) */
    struct sched_param sp = { .sched_priority = 4 };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        (void)setpriority(PRIO_PROCESS, 0, -19);
    }
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    for (int c = 4; c < 8; c++) {
        CPU_SET(c, &cpuset);
    }
    (void)sched_setaffinity(0, sizeof(cpuset), &cpuset);

    struct timespec nextTick;
    clock_gettime(CLOCK_MONOTONIC, &nextTick);

    uint8_t localBuf[MMAP_TRANSFER_FRAMES * 8]; /* max 32-bit stereo */
    AUDIO_FUNC_LOGI("SM8850 Fast/MMAP pump thread started (transfer=%{public}u frames = 2.5ms)", g_st.mmapTransferFrames);

    while (1) {
        pthread_mutex_lock(&g_st.mtx);
        if (!g_st.mmapRunning || g_st.mmapVirt == NULL || g_st.mmapTotalFrames == 0) {
            pthread_mutex_unlock(&g_st.mtx);
            break;
        }

        uint32_t tf = g_st.mmapTransferFrames;
        uint32_t tot = g_st.mmapTotalFrames;
        uint32_t sr = g_st.mmapSampleRate ? g_st.mmapSampleRate : 48000;
        uint32_t ch = (g_st.mmapChannels == 1) ? 1u : 2u;
        enum AudioFormat fmt = g_st.mmapFormat;
        size_t fb = FormatBps(fmt) * ch;

        uint64_t curFrames = __atomic_load_n(&g_st.mmapFrames, __ATOMIC_RELAXED);
        uint32_t frameIdx = (uint32_t)(curFrames % tot);
        uint32_t firstPart = tot - frameIdx;
        if (firstPart > tf) firstPart = tf;
        uint32_t secondPart = tf - firstPart;

        size_t b1 = firstPart * fb;
        size_t b2 = secondPart * fb;
        struct timespec tickNow;
        clock_gettime(CLOCK_MONOTONIC, &tickNow);
        PublishMmapPos(curFrames + tf, &tickNow);
        if (b1 + b2 <= sizeof(localBuf)) {
            memcpy(localBuf, g_st.mmapVirt + frameIdx * fb, b1);
            if (b2 > 0) {
                memcpy(localBuf + b1, g_st.mmapVirt, b2);
            }
            /* Zero consumed region so stale audio is never replayed if writer pauses */
            memset(g_st.mmapVirt + frameIdx * fb, 0, b1);
            if (b2 > 0) {
                memset(g_st.mmapVirt, 0, b2);
            }
            WritePcmExLocked(localBuf, b1 + b2, sr, ch, fmt, true);
        }
        pthread_mutex_unlock(&g_st.mtx);

        uint64_t stepNs = ((uint64_t)tf * 1000000000ULL) / (uint64_t)sr;
        nextTick.tv_nsec += (long)stepNs;
        while (nextTick.tv_nsec >= 1000000000L) {
            nextTick.tv_nsec -= 1000000000L;
            nextTick.tv_sec += 1;
        }
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        int64_t lagNs = (int64_t)(now.tv_sec - nextTick.tv_sec) * 1000000000LL +
                        (int64_t)(now.tv_nsec - nextTick.tv_nsec);
        if (lagNs > 0) {
            /* Never burst back-to-back with 0ms sleep (which would overtake HpaeFastSinkOutputNode) */
            nextTick = now;
            nextTick.tv_nsec += (long)stepNs;
            while (nextTick.tv_nsec >= 1000000000L) {
                nextTick.tv_nsec -= 1000000000L;
                nextTick.tv_sec += 1;
            }
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &nextTick, NULL);
    }

    AUDIO_FUNC_LOGI("SM8850 Fast/MMAP pump thread stopped");
    return NULL;
}

static void StopMmapPumpLocked(void)
{
    if (!g_st.mmapThreadValid) {
        g_st.mmapRunning = false;
        g_st.normalMixHead = 0;
        g_st.normalMixTail = 0;
        return;
    }
    g_st.mmapRunning = false;
    pthread_t th = g_st.mmapThread;
    g_st.mmapThreadValid = false;
    pthread_mutex_unlock(&g_st.mtx);
    pthread_join(th, NULL);
    pthread_mutex_lock(&g_st.mtx);
    g_st.normalMixHead = 0;
    g_st.normalMixTail = 0;
}

static void ReleaseMmapBufferLocked(void)
{
    StopMmapPumpLocked();
    if (g_st.mmapVirt != NULL && g_st.mmapVirt != MAP_FAILED) {
        munmap(g_st.mmapVirt, g_st.mmapBytes);
    }
    g_st.mmapVirt = NULL;
    g_st.mmapBytes = 0;
    if (g_st.mmapFd >= 0) {
        close(g_st.mmapFd);
        g_st.mmapFd = -1;
    }
    g_st.mmapTotalFrames = 0;
    g_st.mmapTransferFrames = 0;
    PublishMmapPos(0, NULL);
    g_st.mmapHandle = NULL;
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
    AUDIO_FUNC_LOGI("SM8850 AudioGetAllCardInfo returned primary (6x TFA9866 SPF + Fast MMAP + Bass DSP)");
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
        pthread_mutex_lock(&g_st.mtx);
        if (handle == g_st.mmapHandle) {
            ReleaseMmapBufferLocked();
        }
        pthread_mutex_unlock(&g_st.mtx);
        OsalMemFree((void *)handle);
    }
}

__attribute__((visibility("default")))
int32_t AudioInterfaceLibModeRender(
    const struct DevHandle *handle, struct AudioHwRenderParam *handleData, int cmdId)
{
    if (handleData == NULL) {
        return HDF_ERR_INVALID_PARAM;
    }

    if (cmdId == AUDIO_DRV_PCM_IOCTL_MMAP_POSITION) {
        uint64_t frames = 0;
        int64_t tvSec = 0;
        int64_t tvNSec = 0;
        ReadMmapPos(&frames, &tvSec, &tvNSec);
        handleData->frameRenderMode.frames = frames;
        handleData->frameRenderMode.time.tvSec = tvSec;
        handleData->frameRenderMode.time.tvNSec = tvNSec;
        return HDF_SUCCESS;
    }

    pthread_mutex_lock(&g_st.mtx);
    int32_t ret = HDF_SUCCESS;
    bool isMmap = (handle != NULL && handle == g_st.mmapHandle) ||
                  (handleData->frameRenderMode.attrs.type == AUDIO_MMAP_NOIRQ);

    switch (cmdId) {
        case AUDIO_DRV_PCM_IOCTRL_RENDER_OPEN:
            if (handleData->frameRenderMode.attrs.type == AUDIO_MMAP_NOIRQ) {
                g_st.mmapHandle = handle;
                PublishMmapPos(0, NULL);
                AUDIO_FUNC_LOGI("SM8850 RENDER_OPEN (FAST/MMAP handle=%{public}p)", handle);
            } else {
                g_st.normalOpenCount++;
                g_st.paused = false;
                g_st.totalFrames = 0;
                AUDIO_FUNC_LOGI("SM8850 RENDER_OPEN (normal cnt=%{public}d)", g_st.normalOpenCount);
            }
            break;

        case AUDIO_DRV_PCM_IOCTL_HW_PARAMS:
            if (isMmap) {
                g_st.mmapSampleRate = handleData->frameRenderMode.attrs.sampleRate ?
                                      handleData->frameRenderMode.attrs.sampleRate : 48000;
                g_st.mmapChannels   = handleData->frameRenderMode.attrs.channelCount ?
                                      handleData->frameRenderMode.attrs.channelCount : 2;
                g_st.mmapFormat     = handleData->frameRenderMode.attrs.format;
                AUDIO_FUNC_LOGI("SM8850 MMAP HW_PARAMS rate=%{public}u ch=%{public}u fmt=%{public}d",
                                g_st.mmapSampleRate, g_st.mmapChannels, g_st.mmapFormat);
            } else {
                g_st.sampleRate = handleData->frameRenderMode.attrs.sampleRate ?
                                  handleData->frameRenderMode.attrs.sampleRate : 48000;
                g_st.channels   = handleData->frameRenderMode.attrs.channelCount ?
                                  handleData->frameRenderMode.attrs.channelCount : 2;
                g_st.format     = handleData->frameRenderMode.attrs.format;
                AUDIO_FUNC_LOGI("SM8850 HW_PARAMS rate=%{public}u ch=%{public}u fmt=%{public}d",
                                g_st.sampleRate, g_st.channels, g_st.format);
            }
            break;

        case AUDIO_DRV_PCM_IOCTL_PREPARE:
            break;

        case AUDIO_DRV_PCM_IOCTL_MMAP_BUFFER: {
            ReleaseMmapBufferLocked();
            g_st.mmapHandle = handle;
            uint32_t sr = handleData->frameRenderMode.attrs.sampleRate ?
                          handleData->frameRenderMode.attrs.sampleRate : 48000;
            uint32_t ch = handleData->frameRenderMode.attrs.channelCount ?
                          handleData->frameRenderMode.attrs.channelCount : 2;
            enum AudioFormat fmt = handleData->frameRenderMode.attrs.format;
            size_t fb = FormatBps(fmt) * ((ch == 1) ? 1u : 2u);

            uint32_t totalFrames = MMAP_TOTAL_FRAMES;
            if (handleData->frameRenderMode.mmapBufDesc.totalBufferFrames >= (int32_t)MMAP_TRANSFER_FRAMES * 2) {
                totalFrames = (uint32_t)handleData->frameRenderMode.mmapBufDesc.totalBufferFrames;
                /* Round to multiple of MMAP_TRANSFER_FRAMES */
                totalFrames = ((totalFrames + MMAP_TRANSFER_FRAMES - 1) / MMAP_TRANSFER_FRAMES) * MMAP_TRANSFER_FRAMES;
            }
            size_t totalBytes = (size_t)totalFrames * fb;
            int fd = CreateSharedMemFd("sm8850_fast_mmap", totalBytes);
            if (fd < 0) {
                AUDIO_FUNC_LOGE("SM8850 MMAP_BUFFER memfd_create failed errno=%{public}d", errno);
                ret = HDF_FAILURE;
                break;
            }
            uint8_t *virt = (uint8_t *)mmap(NULL, totalBytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
            if (virt == MAP_FAILED) {
                close(fd);
                AUDIO_FUNC_LOGE("SM8850 MMAP_BUFFER mmap failed errno=%{public}d", errno);
                ret = HDF_FAILURE;
                break;
            }
            memset(virt, 0, totalBytes);
            int dupFd = dup(fd);
            if (dupFd < 0) {
                munmap(virt, totalBytes);
                close(fd);
                ret = HDF_FAILURE;
                break;
            }

            g_st.mmapFd = fd;
            g_st.mmapVirt = virt;
            g_st.mmapBytes = totalBytes;
            g_st.mmapTotalFrames = totalFrames;
            g_st.mmapTransferFrames = MMAP_TRANSFER_FRAMES;
            g_st.mmapSampleRate = sr;
            g_st.mmapChannels = ch;
            g_st.mmapFormat = fmt;
            PublishMmapPos(0, NULL);

            handleData->frameRenderMode.mmapBufDesc.memoryAddress = NULL;
            handleData->frameRenderMode.mmapBufDesc.memoryFd = dupFd;
            handleData->frameRenderMode.mmapBufDesc.totalBufferFrames = (int32_t)totalFrames;
            handleData->frameRenderMode.mmapBufDesc.transferFrameSize = (int32_t)MMAP_TRANSFER_FRAMES;
            handleData->frameRenderMode.mmapBufDesc.isShareable = 1;
            handleData->frameRenderMode.mmapBufDesc.offset = 0;
            handleData->frameRenderMode.mmapBufDesc.syncInfoSize = 0;
            AUDIO_FUNC_LOGI("SM8850 MMAP_BUFFER ok fd=%{public}d frames=%{public}u transfer=%{public}u bytes=%{public}zu",
                            dupFd, totalFrames, MMAP_TRANSFER_FRAMES, totalBytes);
            break;
        }

        case AUDIO_DRV_PCM_IOCTL_MMAP_POSITION: {
            uint64_t frames = 0;
            int64_t tvSec = 0;
            int64_t tvNSec = 0;
            ReadMmapPos(&frames, &tvSec, &tvNSec);
            handleData->frameRenderMode.frames = frames;
            handleData->frameRenderMode.time.tvSec = tvSec;
            handleData->frameRenderMode.time.tvNSec = tvNSec;
            break;
        }

        case AUDIO_DRV_PCM_IOCTRL_START:
            g_st.paused = false;
            if (!StartSpfLocked()) {
                ret = HDF_FAILURE;
                break;
            }
            if (isMmap && g_st.mmapVirt != NULL && !g_st.mmapThreadValid) {
                struct timespec startTs;
                clock_gettime(CLOCK_MONOTONIC, &startTs);
                PublishMmapPos(g_st.mmapFrames, &startTs);
                g_st.mmapRunning = true;
                if (pthread_create(&g_st.mmapThread, NULL, MmapPumpThread, NULL) == 0) {
                    g_st.mmapThreadValid = true;
                } else {
                    g_st.mmapRunning = false;
                    ret = HDF_FAILURE;
                }
            }
            break;

        case AUDIO_DRV_PCM_IOCTL_WRITE: {
            size_t bytes = (size_t)handleData->frameRenderMode.bufferSize;
            if (bytes == 0 && handleData->frameRenderMode.bufferFrameSize > 0) {
                size_t bps = FormatBps(g_st.format);
                bytes = (size_t)handleData->frameRenderMode.bufferFrameSize *
                        bps * (g_st.channels ? g_st.channels : 2);
            }
            WritePcmLocked((const uint8_t *)handleData->frameRenderMode.buffer, bytes);
            handleData->frameRenderMode.frames = g_st.totalFrames;
            break;
        }

        case AUDIO_DRV_PCM_IOCTRL_STOP:
            if (isMmap) {
                StopMmapPumpLocked();
                if (g_st.normalOpenCount <= 0) {
                    StopSpfLocked();
                }
            } else {
                if (!g_st.mmapRunning) {
                    StopSpfLocked();
                }
            }
            break;

        case AUDIO_DRV_PCM_IOCTRL_RENDER_CLOSE:
            if (isMmap) {
                ReleaseMmapBufferLocked();
                if (g_st.normalOpenCount <= 0) {
                    StopSpfLocked();
                }
                AUDIO_FUNC_LOGI("SM8850 RENDER_CLOSE (FAST/MMAP)");
            } else {
                if (g_st.normalOpenCount > 0) {
                    g_st.normalOpenCount--;
                }
                if (g_st.normalOpenCount <= 0 && !g_st.mmapRunning) {
                    StopSpfLocked();
                }
                AUDIO_FUNC_LOGI("SM8850 RENDER_CLOSE (normal cnt=%{public}d)", g_st.normalOpenCount);
            }
            break;

        case AUDIODRV_CTL_IOCTL_PAUSE_WRITE:
            g_st.paused = handleData->renderMode.ctlParam.pause;
            if (g_st.paused && !g_st.mmapRunning) {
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
