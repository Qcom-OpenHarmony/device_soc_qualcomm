/*
 * Copyright (c) 2026 OnePlus Pad 3 Pro OpenHarmony Port
 * SPDX-License-Identifier: Apache-2.0
 *
 * OpenHarmony 7.0 Primary Audio Capture Adapter (libaudio_capture_adapter.z.so)
 * for Qualcomm SM8850 (OnePlus Pad 3 Pro).
 *
 * Drives the dual internal analog MEMS microphones (WCD939x AMIC1 + AMIC5 ->
 * ADC1/ADC2 -> SoundWire TX -> TX_MACRO DEC0/DEC1 -> LPAIF_RXTX TX3 ->
 * AudioReach SPF CODEC_DMA_SOURCE -> RD_SHARED_MEM_EP) over the shared
 * Sm8850SpfBus exported by libaudio_render_adapter.z.so so render + capture
 * run concurrently (full-duplex) over the single /dev/aud_pasthru_adsp channel.
 */

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sound/asound.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "audio_if_lib_capture.h"
#include "audio_uhdf_log.h"
#include "osal_mem.h"
#include "sm8850_spf_bus.h"

#ifdef HDF_LOG_TAG
#undef HDF_LOG_TAG
#endif
#define HDF_LOG_TAG SM8850_AUDIO_CAPTURE

/* Distinct subgraph/container/module IDs from render (0x4001/0x4002) */
#define SG3_ID                  0x00004003u
#define SG4_ID                  0x00004004u
#define CONT3_ID                0x00005003u
#define CONT4_ID                0x00005004u
#define CDMA_TX_IID             0x00006003u
#define SHMEM_RD_IID            0x00006004u

#define MOD_RD_SHMEM_EP         0x07001001u
#define MOD_CODEC_DMA_SOURCE    0x07001024u
#define CONT_CAP_GC             0x0B001001u

#define NATIVE_RATE             48000u
#define NATIVE_CH               2u
#define NATIVE_PERIOD_FRAMES    960u    /* 20ms @ 48kHz */
#define NATIVE_PERIOD_BYTES     (NATIVE_PERIOD_FRAMES * NATIVE_CH * 2u) /* 3840 bytes */
#define NUM_PERIODS             4u
#define SLOT_STRIDE             4096u
#define RING_BYTES              (NUM_PERIODS * SLOT_STRIDE)
#define MAX_HDI_FRAME_BYTES     16384u  /* FRAME_DATA in OHOS audio_internal.h */

struct __attribute__((packed)) RdBufDoneV2 {
    uint32_t status;
    uint32_t bufAddrLsw;
    uint32_t bufAddrMsw;
    uint32_t memMapHandle;
    uint32_t dataSize;
    uint32_t tsLsw;
    uint32_t tsMsw;
    uint32_t flags;
    uint32_t numFrames;
    uint32_t mdStatus;
    uint32_t mdLsw;
    uint32_t mdMsw;
    uint32_t mdHandle;
    uint32_t mdSize;
};

struct SpfBusApi {
    void *dlHandle;
    int  (*Acquire)(int clientId);
    void (*Release)(int clientId);
    int  (*AllocMapMem)(int clientId, size_t bytes, int *outDmaFd, uint8_t **outVirt, uint32_t *outMemHandle);
    void (*UnmapFreeMem)(int clientId, int dmaFd, uint8_t *virt, size_t bytes, uint32_t memHandle);
    int  (*SendSync)(int clientId, uint32_t dstPort, uint32_t opcode, const void *payload, uint32_t plen,
                     bool hasApmHdr, uint32_t expectRsp, void *outBuf, size_t *outLen);
    int  (*WriteRaw)(const void *pkt, size_t len);
    int  (*PopData)(int clientId, void *outPkt, size_t maxLen, int timeoutMs);
};

struct Sm8850CaptureState {
    pthread_mutex_t mtx;
    struct SpfBusApi spf;
    int cfd;
    int pfd;
    int dmaBufFd;
    uint8_t *ringVirt;
    uint32_t memHandle;
    bool spfAcquired;
    bool opened;
    bool started;
    bool mixerActive;
    bool muted;
    bool paused;
    float volume;
    float gain;
    uint32_t sampleRate;
    uint32_t channels;
    enum AudioFormat format;
    uint64_t totalFrames;
};

static struct Sm8850CaptureState g_cap = {
    .mtx = PTHREAD_MUTEX_INITIALIZER,
    .cfd = -1,
    .pfd = -1,
    .dmaBufFd = -1,
    .ringVirt = NULL,
    .memHandle = 0,
    .spfAcquired = false,
    .opened = false,
    .started = false,
    .mixerActive = false,
    .muted = false,
    .paused = false,
    .volume = 100.0f,
    .gain = 1.0f,
    .sampleRate = NATIVE_RATE,
    .channels = NATIVE_CH,
    .format = AUDIO_FORMAT_TYPE_PCM_16_BIT,
    .totalFrames = 0,
};

static bool ResolveSpfBusApiLocked(void)
{
    if (g_cap.spf.Acquire != NULL) return true;

    void *h = dlopen("libaudio_render_adapter.z.so", RTLD_NOW | RTLD_LOCAL);
    if (!h) {
        h = dlopen("/vendor/lib64/libaudio_render_adapter.z.so", RTLD_NOW | RTLD_LOCAL);
    }
    if (!h) {
        AUDIO_FUNC_LOGE("SM8850 capture dlopen libaudio_render_adapter.z.so failed: %{public}s", dlerror());
        return false;
    }

    g_cap.spf.dlHandle     = h;
    g_cap.spf.Acquire      = (int (*)(int))dlsym(h, "Sm8850SpfAcquire");
    g_cap.spf.Release      = (void (*)(int))dlsym(h, "Sm8850SpfRelease");
    g_cap.spf.AllocMapMem  = (int (*)(int, size_t, int *, uint8_t **, uint32_t *))dlsym(h, "Sm8850SpfAllocMapMem");
    g_cap.spf.UnmapFreeMem = (void (*)(int, int, uint8_t *, size_t, uint32_t))dlsym(h, "Sm8850SpfUnmapFreeMem");
    g_cap.spf.SendSync     = (int (*)(int, uint32_t, uint32_t, const void *, uint32_t, bool, uint32_t, void *, size_t *))
                             dlsym(h, "Sm8850SpfSendSync");
    g_cap.spf.WriteRaw     = (int (*)(const void *, size_t))dlsym(h, "Sm8850SpfWriteRaw");
    g_cap.spf.PopData      = (int (*)(int, void *, size_t, int))dlsym(h, "Sm8850SpfPopData");

    if (!g_cap.spf.Acquire || !g_cap.spf.Release || !g_cap.spf.AllocMapMem ||
        !g_cap.spf.UnmapFreeMem || !g_cap.spf.SendSync || !g_cap.spf.WriteRaw || !g_cap.spf.PopData) {
        AUDIO_FUNC_LOGE("SM8850 capture dlsym Sm8850Spf* failed");
        memset(&g_cap.spf, 0, sizeof(g_cap.spf));
        return false;
    }
    return true;
}

static int SetMixerCtlInt(int cfd, const char *name, long val)
{
    struct snd_ctl_elem_info info;
    memset(&info, 0, sizeof(info));
    info.id.iface = SNDRV_CTL_ELEM_IFACE_MIXER;
    strncpy((char *)info.id.name, name, sizeof(info.id.name) - 1);
    if (ioctl(cfd, SNDRV_CTL_IOCTL_ELEM_INFO, &info) < 0) {
        AUDIO_FUNC_LOGW("SM8850 capture ctl info failed: %{public}s errno=%{public}d", name, errno);
        return -1;
    }

    struct snd_ctl_elem_value elem;
    memset(&elem, 0, sizeof(elem));
    elem.id = info.id;
    if (info.type == SNDRV_CTL_ELEM_TYPE_ENUMERATED) {
        elem.value.enumerated.item[0] = (unsigned int)val;
    } else {
        elem.value.integer.value[0] = val;
    }
    if (ioctl(cfd, SNDRV_CTL_IOCTL_ELEM_WRITE, &elem) < 0) {
        AUDIO_FUNC_LOGW("SM8850 capture ctl write failed: %{public}s=%{public}ld errno=%{public}d",
                        name, val, errno);
        return -1;
    }
    return 0;
}

static void ConfigureMicMixer(int cfd, bool enable)
{
    if (cfd < 0) return;
    if (enable) {
        /* WCD939x AMIC1 (Left) + AMIC5 (Right) -> ADC1/ADC2 -> SWR_MIC0/1 -> DEC0/1 -> TX_AIF1_CAP */
        SetMixerCtlInt(cfd, "TX_AIF1_CAP Mixer DEC0", 1);
        SetMixerCtlInt(cfd, "TX_AIF1_CAP Mixer DEC1", 1);
        SetMixerCtlInt(cfd, "TX DEC0 MUX", 1);          /* SWR_MIC */
        SetMixerCtlInt(cfd, "TX DEC1 MUX", 1);          /* SWR_MIC */
        SetMixerCtlInt(cfd, "TX SMIC MUX0", 1);         /* SWR_MIC0 */
        SetMixerCtlInt(cfd, "TX SMIC MUX1", 2);         /* SWR_MIC1 */
        SetMixerCtlInt(cfd, "TX_DEC0 Volume", 96);      /* 84=0dB, 96=+12dB */
        SetMixerCtlInt(cfd, "TX_DEC1 Volume", 96);
        SetMixerCtlInt(cfd, "DEC0 MODE", 2);            /* ADC_HIGH_PERF */
        SetMixerCtlInt(cfd, "DEC1 MODE", 2);
        SetMixerCtlInt(cfd, "TX0 MODE", 3);             /* ADC_NORMAL */
        SetMixerCtlInt(cfd, "TX1 MODE", 3);
        SetMixerCtlInt(cfd, "ADC1 ChMap", 2);           /* SWRM_TX1_CH1 */
        SetMixerCtlInt(cfd, "ADC2 ChMap", 3);           /* SWRM_TX1_CH2 */
        SetMixerCtlInt(cfd, "ADC1 MUX", 1);             /* CH1_AMIC1 */
        SetMixerCtlInt(cfd, "ADC2 MUX", 5);             /* CH2_AMIC5 */
        SetMixerCtlInt(cfd, "AMIC1_MIXER Switch", 1);
        SetMixerCtlInt(cfd, "AMIC5_MIXER Switch", 1);
        SetMixerCtlInt(cfd, "ADC1_MIXER Switch", 1);
        SetMixerCtlInt(cfd, "ADC2_MIXER Switch", 1);
        SetMixerCtlInt(cfd, "ADC1 Volume", 12);         /* 0..20 */
        SetMixerCtlInt(cfd, "ADC2 Volume", 12);
    } else {
        SetMixerCtlInt(cfd, "ADC1_MIXER Switch", 0);
        SetMixerCtlInt(cfd, "ADC2_MIXER Switch", 0);
        SetMixerCtlInt(cfd, "AMIC1_MIXER Switch", 0);
        SetMixerCtlInt(cfd, "AMIC5_MIXER Switch", 0);
        SetMixerCtlInt(cfd, "ADC1 ChMap", 0);
        SetMixerCtlInt(cfd, "ADC2 ChMap", 0);
        SetMixerCtlInt(cfd, "TX SMIC MUX0", 0);
        SetMixerCtlInt(cfd, "TX SMIC MUX1", 0);
        SetMixerCtlInt(cfd, "TX_AIF1_CAP Mixer DEC0", 0);
        SetMixerCtlInt(cfd, "TX_AIF1_CAP Mixer DEC1", 0);
    }
}

static inline void MaskSetBit(struct snd_mask *m, unsigned int bit)
{
    m->bits[bit / 32u] |= (1u << (bit % 32u));
}

static inline void IntervalSetSingle(struct snd_interval *iv, unsigned int val)
{
    iv->min = val;
    iv->max = val;
    iv->integer = 1;
    iv->openmin = 0;
    iv->openmax = 0;
}

static inline void IntervalSetAny(struct snd_interval *iv)
{
    iv->min = 0;
    iv->max = ~0u;
    iv->integer = 0;
    iv->openmin = 0;
    iv->openmax = 0;
}

static int OpenAndStartCapturePcm(const char *dev)
{
    int pfd = open(dev, O_RDWR | O_NONBLOCK);
    if (pfd < 0) {
        AUDIO_FUNC_LOGE("SM8850 capture open %{public}s failed errno=%{public}d", dev, errno);
        return -1;
    }

    struct snd_pcm_hw_params hp;
    memset(&hp, 0, sizeof(hp));
    for (int i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_MASK - SNDRV_PCM_HW_PARAM_FIRST_MASK; i++) {
        memset(&hp.masks[i], 0xff, sizeof(hp.masks[i]));
    }
    for (int i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_INTERVAL - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL; i++) {
        IntervalSetAny(&hp.intervals[i]);
    }
    hp.rmask = ~0u;
    if (ioctl(pfd, SNDRV_PCM_IOCTL_HW_REFINE, &hp) < 0) {
        AUDIO_FUNC_LOGW("SM8850 capture HW_REFINE failed errno=%{public}d", errno);
    }

    memset(&hp.masks[SNDRV_PCM_HW_PARAM_ACCESS - SNDRV_PCM_HW_PARAM_FIRST_MASK], 0, sizeof(struct snd_mask));
    MaskSetBit(&hp.masks[SNDRV_PCM_HW_PARAM_ACCESS - SNDRV_PCM_HW_PARAM_FIRST_MASK], SNDRV_PCM_ACCESS_RW_INTERLEAVED);
    memset(&hp.masks[SNDRV_PCM_HW_PARAM_FORMAT - SNDRV_PCM_HW_PARAM_FIRST_MASK], 0, sizeof(struct snd_mask));
    MaskSetBit(&hp.masks[SNDRV_PCM_HW_PARAM_FORMAT - SNDRV_PCM_HW_PARAM_FIRST_MASK], SNDRV_PCM_FORMAT_S16_LE);
    IntervalSetSingle(&hp.intervals[SNDRV_PCM_HW_PARAM_CHANNELS - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL], NATIVE_CH);
    IntervalSetSingle(&hp.intervals[SNDRV_PCM_HW_PARAM_RATE - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL], NATIVE_RATE);
    hp.rmask = ~0u;

    if (ioctl(pfd, SNDRV_PCM_IOCTL_HW_PARAMS, &hp) < 0) {
        AUDIO_FUNC_LOGE("SM8850 capture HW_PARAMS failed errno=%{public}d", errno);
        close(pfd);
        return -1;
    }
    if (ioctl(pfd, SNDRV_PCM_IOCTL_PREPARE) < 0) {
        AUDIO_FUNC_LOGE("SM8850 capture PREPARE failed errno=%{public}d", errno);
        close(pfd);
        return -1;
    }
    if (ioctl(pfd, SNDRV_PCM_IOCTL_START) < 0) {
        AUDIO_FUNC_LOGW("SM8850 capture START ioctl errno=%{public}d", errno);
    }
    return pfd;
}

static bool QueueRdSlotLocked(uint32_t slot)
{
    if (!g_cap.spfAcquired || !g_cap.memHandle) return false;
    uint8_t pkt[sizeof(struct SpfGprHdr) + 32];
    memset(pkt, 0, sizeof(pkt));
    struct SpfGprHdr *h = (struct SpfGprHdr *)pkt;
    h->header = (((uint32_t)sizeof(struct SpfGprHdr) / 4u) << 4) | ((uint32_t)sizeof(pkt) << 8);
    h->dstDomainId = GPR_DOMAIN_ADSP;
    h->srcDomainId = GPR_DOMAIN_APPS;
    h->srcPort = SPF_CAPTURE_SRC_PORT;
    h->dstPort = SHMEM_RD_IID;
    h->token = slot;
    h->opcode = DATA_CMD_RD_BUF_V2;
    uint8_t *p = pkt + sizeof(struct SpfGprHdr);
    SpfPut32(&p, slot * SLOT_STRIDE);
    SpfPut32(&p, 0);
    SpfPut32(&p, g_cap.memHandle);
    SpfPut32(&p, NATIVE_PERIOD_BYTES);
    return (g_cap.spf.WriteRaw(pkt, sizeof(pkt)) == 0);
}

static void CloseCaptureSubgraphsLocked(void)
{
    if (!g_cap.spfAcquired) return;
    uint8_t mgmt[32];
    memset(mgmt, 0, sizeof(mgmt));
    uint8_t *p = mgmt;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001005); SpfPut32(&p, 16); SpfPut32(&p, 0);
    SpfPut32(&p, 2); SpfPut32(&p, SG3_ID); SpfPut32(&p, SG4_ID);
    g_cap.spf.SendSync(SPF_CLIENT_CAPTURE, APM_IID, APM_CMD_GRAPH_STOP, mgmt, 32, true, 0, NULL, NULL);
    g_cap.spf.SendSync(SPF_CLIENT_CAPTURE, APM_IID, APM_CMD_GRAPH_CLOSE, mgmt, 32, true, 0, NULL, NULL);
}

static void StopCaptureLocked(void)
{
    if (g_cap.started && g_cap.spfAcquired) {
        CloseCaptureSubgraphsLocked();
    }
    if (g_cap.spfAcquired) {
        g_cap.spf.UnmapFreeMem(SPF_CLIENT_CAPTURE, g_cap.dmaBufFd, g_cap.ringVirt, RING_BYTES, g_cap.memHandle);
        g_cap.dmaBufFd = -1;
        g_cap.ringVirt = NULL;
        g_cap.memHandle = 0;
        g_cap.spf.Release(SPF_CLIENT_CAPTURE);
        g_cap.spfAcquired = false;
    }
    if (g_cap.pfd >= 0) { close(g_cap.pfd); g_cap.pfd = -1; }
    if (g_cap.mixerActive && g_cap.cfd >= 0) {
        ConfigureMicMixer(g_cap.cfd, false);
        g_cap.mixerActive = false;
    }
    if (g_cap.cfd >= 0) { close(g_cap.cfd); g_cap.cfd = -1; }
    if (g_cap.started) {
        AUDIO_FUNC_LOGI("SM8850 microphone capture stopped");
    }
    g_cap.started = false;
}

static bool StartCaptureLocked(void)
{
    if (g_cap.started) return true;
    if (!ResolveSpfBusApiLocked()) return false;

    g_cap.cfd = open("/dev/snd/controlC0", O_RDWR);
    if (g_cap.cfd < 0) {
        AUDIO_FUNC_LOGE("SM8850 capture open controlC0 failed errno=%{public}d", errno);
        StopCaptureLocked();
        return false;
    }
    ConfigureMicMixer(g_cap.cfd, true);
    g_cap.mixerActive = true;

    g_cap.pfd = OpenAndStartCapturePcm("/dev/snd/pcmC0D32c");
    if (g_cap.pfd < 0) {
        StopCaptureLocked();
        return false;
    }

    if (g_cap.spf.Acquire(SPF_CLIENT_CAPTURE) < 0) {
        StopCaptureLocked();
        return false;
    }
    g_cap.spfAcquired = true;

    if (g_cap.spf.AllocMapMem(SPF_CLIENT_CAPTURE, RING_BYTES,
                              &g_cap.dmaBufFd, &g_cap.ringVirt, &g_cap.memHandle) < 0) {
        StopCaptureLocked();
        return false;
    }

    uint8_t gbuf[1024];
    memset(gbuf, 0, sizeof(gbuf));
    uint8_t *p = gbuf;

    uint8_t *s0 = p;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001001); SpfPut32(&p, 96); SpfPut32(&p, 0); SpfPut32(&p, 2);
    SpfPut32(&p, SG3_ID); SpfPut32(&p, 3);
    SpfPut32(&p, 0x0800100E); SpfPut32(&p, 4); SpfPut32(&p, 2);
    SpfPut32(&p, 0x0800100F); SpfPut32(&p, 4); SpfPut32(&p, 1); /* TX */
    SpfPut32(&p, 0x08001010); SpfPut32(&p, 4); SpfPut32(&p, 1);
    SpfPut32(&p, SG4_ID); SpfPut32(&p, 3);
    SpfPut32(&p, 0x0800100E); SpfPut32(&p, 4); SpfPut32(&p, 2);
    SpfPut32(&p, 0x0800100F); SpfPut32(&p, 4); SpfPut32(&p, 1); /* TX */
    SpfPut32(&p, 0x08001010); SpfPut32(&p, 4); SpfPut32(&p, 1);
    p = s0 + SPF_ALIGN8((size_t)(p - s0));

    uint8_t *s1 = p;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001000); SpfPut32(&p, 128); SpfPut32(&p, 0); SpfPut32(&p, 2);
    SpfPut32(&p, CONT3_ID); SpfPut32(&p, 4);
    SpfPut32(&p, 0x08001011); SpfPut32(&p, 8); SpfPut32(&p, 1); SpfPut32(&p, CONT_CAP_GC);
    SpfPut32(&p, 0x08001012); SpfPut32(&p, 4); SpfPut32(&p, 4); /* DEVICE */
    SpfPut32(&p, 0x08001013); SpfPut32(&p, 4); SpfPut32(&p, 16384);
    SpfPut32(&p, 0x08001014); SpfPut32(&p, 4); SpfPut32(&p, 2); /* ADSP */
    SpfPut32(&p, CONT4_ID); SpfPut32(&p, 4);
    SpfPut32(&p, 0x08001011); SpfPut32(&p, 8); SpfPut32(&p, 1); SpfPut32(&p, CONT_CAP_GC);
    SpfPut32(&p, 0x08001012); SpfPut32(&p, 4); SpfPut32(&p, 1); /* STREAM */
    SpfPut32(&p, 0x08001013); SpfPut32(&p, 4); SpfPut32(&p, 16384);
    SpfPut32(&p, 0x08001014); SpfPut32(&p, 4); SpfPut32(&p, 2);
    p = s1 + SPF_ALIGN8((size_t)(p - s1));

    uint8_t *s2 = p;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001002); SpfPut32(&p, 48); SpfPut32(&p, 0); SpfPut32(&p, 2);
    SpfPut32(&p, SG3_ID); SpfPut32(&p, CONT3_ID); SpfPut32(&p, 1); SpfPut32(&p, MOD_CODEC_DMA_SOURCE); SpfPut32(&p, CDMA_TX_IID);
    SpfPut32(&p, SG4_ID); SpfPut32(&p, CONT4_ID); SpfPut32(&p, 1); SpfPut32(&p, MOD_RD_SHMEM_EP);      SpfPut32(&p, SHMEM_RD_IID);
    p = s2 + SPF_ALIGN8((size_t)(p - s2));

    uint8_t *s3 = p;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001003); SpfPut32(&p, 56); SpfPut32(&p, 0); SpfPut32(&p, 2);
    SpfPut32(&p, CDMA_TX_IID);  SpfPut32(&p, 1); SpfPut32(&p, 0x08001015); SpfPut32(&p, 8); SpfPut32(&p, 0); SpfPut32(&p, 1);
    SpfPut32(&p, SHMEM_RD_IID); SpfPut32(&p, 1); SpfPut32(&p, 0x08001015); SpfPut32(&p, 8); SpfPut32(&p, 1); SpfPut32(&p, 0);
    p = s3 + SPF_ALIGN8((size_t)(p - s3));

    uint8_t *s4 = p;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001004); SpfPut32(&p, 24); SpfPut32(&p, 0); SpfPut32(&p, 1);
    SpfPut32(&p, CDMA_TX_IID); SpfPut32(&p, 1); SpfPut32(&p, SHMEM_RD_IID); SpfPut32(&p, 2);
    p = s4 + SPF_ALIGN8((size_t)(p - s4));

    uint32_t gbufLen = (uint32_t)(p - gbuf);
    if (g_cap.spf.SendSync(SPF_CLIENT_CAPTURE, APM_IID, APM_CMD_GRAPH_OPEN, gbuf, gbufLen, true, 0, NULL, NULL) < 0) {
        CloseCaptureSubgraphsLocked();
        if (g_cap.spf.SendSync(SPF_CLIENT_CAPTURE, APM_IID, APM_CMD_GRAPH_OPEN, gbuf, gbufLen, true, 0, NULL, NULL) < 0) {
            StopCaptureLocked();
            return false;
        }
    }

    uint8_t ccfg[256];
    memset(ccfg, 0, sizeof(ccfg));
    p = ccfg;
    uint8_t *c0 = p;
    SpfPut32(&p, CDMA_TX_IID); SpfPut32(&p, 0x08001017); SpfPut32(&p, 16); SpfPut32(&p, 0); /* HW_EP_MF_CFG */
    SpfPut32(&p, NATIVE_RATE); SpfPut16(&p, 16); SpfPut16(&p, NATIVE_CH); SpfPut32(&p, 1);
    p = c0 + SPF_ALIGN8((size_t)(p - c0));
    uint8_t *c1 = p;
    SpfPut32(&p, CDMA_TX_IID); SpfPut32(&p, 0x08001018); SpfPut32(&p, 8); SpfPut32(&p, 0); /* FRAME_SIZE_FACTOR */
    SpfPut32(&p, 1);
    p = c1 + SPF_ALIGN8((size_t)(p - c1));
    uint8_t *c2 = p;
    SpfPut32(&p, CDMA_TX_IID); SpfPut32(&p, 0x08001063); SpfPut32(&p, 16); SpfPut32(&p, 0); /* CODEC_DMA_INTF_CFG */
    SpfPut32(&p, 1); SpfPut32(&p, 4); SpfPut32(&p, 0x3); /* RXTX=1, TX3=4, 2ch mask */
    p = c2 + SPF_ALIGN8((size_t)(p - c2));
    uint8_t *c3 = p;
    SpfPut32(&p, CDMA_TX_IID); SpfPut32(&p, 0x08001176); SpfPut32(&p, 8); SpfPut32(&p, 0); /* HW_EP_POWER_MODE_CFG */
    SpfPut32(&p, 0);
    p = c3 + SPF_ALIGN8((size_t)(p - c3));
    uint8_t *c4 = p;
    SpfPut32(&p, SHMEM_RD_IID); SpfPut32(&p, 0x08001007); SpfPut32(&p, 8); SpfPut32(&p, 0); /* PARAM_ID_RD_SH_MEM_CFG */
    SpfPut32(&p, 20); SpfPut32(&p, 0); /* 20 x 1ms frames = 20ms = 960 frames = 3840 bytes */
    p = c4 + SPF_ALIGN8((size_t)(p - c4));

    if (g_cap.spf.SendSync(SPF_CLIENT_CAPTURE, APM_IID, APM_CMD_SET_CFG, ccfg, (uint32_t)(p - ccfg),
                           true, 0, NULL, NULL) < 0) {
        StopCaptureLocked();
        return false;
    }

    uint8_t mgmt[32];
    memset(mgmt, 0, sizeof(mgmt));
    p = mgmt;
    SpfPut32(&p, APM_IID); SpfPut32(&p, 0x08001005); SpfPut32(&p, 16); SpfPut32(&p, 0);
    SpfPut32(&p, 2); SpfPut32(&p, SG3_ID); SpfPut32(&p, SG4_ID);
    if (g_cap.spf.SendSync(SPF_CLIENT_CAPTURE, APM_IID, APM_CMD_GRAPH_PREPARE, mgmt, 32, true, 0, NULL, NULL) < 0 ||
        g_cap.spf.SendSync(SPF_CLIENT_CAPTURE, APM_IID, APM_CMD_GRAPH_START, mgmt, 32, true, 0, NULL, NULL) < 0) {
        StopCaptureLocked();
        return false;
    }

    for (uint32_t s = 0; s < NUM_PERIODS; s++) {
        QueueRdSlotLocked(s);
    }

    g_cap.started = true;
    AUDIO_FUNC_LOGI("SM8850 AudioReach SPF WCD939x AMIC1+AMIC5 capture started (mem=0x%{public}x rate=%{public}u ch=%{public}u fmt=%{public}d)",
                    g_cap.memHandle, g_cap.sampleRate, g_cap.channels, g_cap.format);
    return true;
}

static inline int16_t ClampS16(float v)
{
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)v;
}

static size_t BytesPerSample(enum AudioFormat fmt)
{
    switch (fmt) {
        case AUDIO_FORMAT_TYPE_PCM_8_BIT:  return 1;
        case AUDIO_FORMAT_TYPE_PCM_16_BIT: return 2;
        case AUDIO_FORMAT_TYPE_PCM_24_BIT: return 3;
        case AUDIO_FORMAT_TYPE_PCM_32_BIT: return 4;
        default:                           return 2;
    }
}

static void WriteSampleFmt(uint8_t *dst, enum AudioFormat fmt, float s16Val)
{
    int16_t v16 = ClampS16(s16Val);
    switch (fmt) {
        case AUDIO_FORMAT_TYPE_PCM_8_BIT:
            dst[0] = (uint8_t)((v16 >> 8) + 128);
            break;
        case AUDIO_FORMAT_TYPE_PCM_24_BIT: {
            int32_t v24 = ((int32_t)v16) << 8;
            dst[0] = (uint8_t)(v24 & 0xff);
            dst[1] = (uint8_t)((v24 >> 8) & 0xff);
            dst[2] = (uint8_t)((v24 >> 16) & 0xff);
            break;
        }
        case AUDIO_FORMAT_TYPE_PCM_32_BIT: {
            int32_t v32 = ((int32_t)v16) << 16;
            memcpy(dst, &v32, 4);
            break;
        }
        case AUDIO_FORMAT_TYPE_PCM_16_BIT:
        default:
            memcpy(dst, &v16, 2);
            break;
    }
}

static int32_t ReadPcmLocked(struct AudioHwCaptureParam *handleData)
{
    uint8_t *outBuf = (uint8_t *)handleData->frameCaptureMode.buffer;
    if (outBuf == NULL) {
        return HDF_ERR_INVALID_PARAM;
    }

    uint32_t outRate = g_cap.sampleRate ? g_cap.sampleRate : NATIVE_RATE;
    uint32_t outCh   = (g_cap.channels == 1) ? 1u : 2u;
    enum AudioFormat outFmt = g_cap.format;
    size_t bps = BytesPerSample(outFmt);
    size_t outFrameBytes = bps * outCh;

    /* Produce 20ms of audio in the requested output format */
    size_t outFrames = (size_t)((outRate + 25u) / 50u);
    if (outFrames == 0) outFrames = NATIVE_PERIOD_FRAMES;
    if (outFrames * outFrameBytes > MAX_HDI_FRAME_BYTES) {
        outFrames = MAX_HDI_FRAME_BYTES / outFrameBytes;
    }
    size_t outBytes = outFrames * outFrameBytes;

    if (g_cap.paused) {
        usleep(20000);
        memset(outBuf, 0, outBytes);
        handleData->frameCaptureMode.bufferSize = outBytes;
        handleData->frameCaptureMode.bufferFrameSize = outFrames;
        return HDF_SUCCESS;
    }

    if (!g_cap.started && !StartCaptureLocked()) {
        usleep(20000);
        memset(outBuf, 0, outBytes);
        handleData->frameCaptureMode.bufferSize = outBytes;
        handleData->frameCaptureMode.bufferFrameSize = outFrames;
        return HDF_SUCCESS;
    }

    const int16_t *inPcm = NULL;
    size_t inFrames = 0;
    uint32_t doneSlot = NUM_PERIODS;

    uint8_t rb[256];
    int r = g_cap.spf.PopData(SPF_CLIENT_CAPTURE, rb, sizeof(rb), 500);
    if (r >= (int)(sizeof(struct SpfGprHdr) + 20u)) {
        struct SpfGprHdr *rh = (struct SpfGprHdr *)rb;
        if (rh->opcode == DATA_RSP_RD_BUF_DONE_V2) {
            struct RdBufDoneV2 done;
            memset(&done, 0, sizeof(done));
            size_t cp = (size_t)r - sizeof(struct SpfGprHdr);
            if (cp > sizeof(done)) cp = sizeof(done);
            memcpy(&done, rb + sizeof(struct SpfGprHdr), cp);
            doneSlot = rh->token % NUM_PERIODS;
            uint32_t sz = (done.dataSize > 0 && done.dataSize <= NATIVE_PERIOD_BYTES)
                          ? done.dataSize : NATIVE_PERIOD_BYTES;
            inPcm = (const int16_t *)(g_cap.ringVirt + doneSlot * SLOT_STRIDE);
            inFrames = sz / (NATIVE_CH * 2u);
        }
    } else {
        AUDIO_FUNC_LOGW("SM8850 capture RD data timeout r=%{public}d", r);
    }

    if (inPcm == NULL || inFrames == 0) {
        memset(outBuf, 0, outBytes);
        handleData->frameCaptureMode.bufferSize = outBytes;
        handleData->frameCaptureMode.bufferFrameSize = outFrames;
        return HDF_SUCCESS;
    }

    float scale = 0.0f;
    if (!g_cap.muted) {
        float vol = g_cap.volume / 100.0f;
        if (vol < 0.0f) vol = 0.0f;
        if (vol > 1.0f) vol = 1.0f;
        float gn = g_cap.gain;
        if (gn <= 0.0f) gn = 1.0f;
        if (gn > 2.0f) gn = 2.0f;
        scale = vol * gn;
    }

    if (scale == 0.0f) {
        memset(outBuf, 0, outBytes);
    } else if (outRate == NATIVE_RATE && outCh == NATIVE_CH &&
               outFmt == AUDIO_FORMAT_TYPE_PCM_16_BIT && scale >= 0.999f && scale <= 1.001f) {
        size_t copyFrames = (inFrames < outFrames) ? inFrames : outFrames;
        memcpy(outBuf, inPcm, copyFrames * 4u);
        if (copyFrames < outFrames) {
            memset(outBuf + copyFrames * 4u, 0, (outFrames - copyFrames) * 4u);
        }
    } else {
        double ratio = (outFrames > 0) ? ((double)inFrames / (double)outFrames) : 1.0;
        for (size_t i = 0; i < outFrames; i++) {
            double pos = (double)i * ratio;
            size_t idx0 = (size_t)pos;
            if (idx0 >= inFrames) idx0 = inFrames - 1;
            size_t idx1 = (idx0 + 1 < inFrames) ? (idx0 + 1) : idx0;
            float frac = (float)(pos - (double)idx0);

            float l = ((float)inPcm[idx0 * 2] * (1.0f - frac) + (float)inPcm[idx1 * 2] * frac) * scale;
            float r_ = ((float)inPcm[idx0 * 2 + 1] * (1.0f - frac) + (float)inPcm[idx1 * 2 + 1] * frac) * scale;

            uint8_t *dst = outBuf + i * outFrameBytes;
            if (outCh == 1) {
                WriteSampleFmt(dst, outFmt, 0.5f * (l + r_));
            } else {
                WriteSampleFmt(dst, outFmt, l);
                WriteSampleFmt(dst + bps, outFmt, r_);
            }
        }
    }

    if (doneSlot < NUM_PERIODS) {
        QueueRdSlotLocked(doneSlot);
    }

    g_cap.totalFrames += outFrames;
    handleData->frameCaptureMode.bufferSize = outBytes;
    handleData->frameCaptureMode.bufferFrameSize = outFrames;
    return HDF_SUCCESS;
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
    AUDIO_FUNC_LOGI("SM8850 Capture AudioGetAllCardInfo returned primary (WCD939x AMIC1+AMIC5 shared SPF bus)");
    return HDF_SUCCESS;
}

__attribute__((visibility("default")))
struct DevHandle *AudioBindService(const char *name)
{
    if (name == NULL) return NULL;
    return (struct DevHandle *)OsalMemCalloc(sizeof(struct DevHandle));
}

__attribute__((visibility("default")))
void AudioCloseService(const struct DevHandle *handle)
{
    if (handle != NULL) {
        OsalMemFree((void *)handle);
    }
}

__attribute__((visibility("default")))
int32_t AudioInterfaceLibModeCapture(
    const struct DevHandle *handle, struct AudioHwCaptureParam *handleData, int cmdId)
{
    (void)handle;
    if (handleData == NULL) {
        return HDF_ERR_INVALID_PARAM;
    }

    pthread_mutex_lock(&g_cap.mtx);
    int32_t ret = HDF_SUCCESS;
    switch (cmdId) {
        case AUDIO_DRV_PCM_IOCTRL_CAPTURE_OPEN:
            g_cap.opened = true;
            g_cap.paused = false;
            g_cap.totalFrames = 0;
            AUDIO_FUNC_LOGI("SM8850 CAPTURE_OPEN");
            break;

        case AUDIO_DRV_PCM_IOCTL_HW_PARAMS:
            g_cap.sampleRate = handleData->frameCaptureMode.attrs.sampleRate ?
                               handleData->frameCaptureMode.attrs.sampleRate : NATIVE_RATE;
            g_cap.channels   = handleData->frameCaptureMode.attrs.channelCount ?
                               handleData->frameCaptureMode.attrs.channelCount : NATIVE_CH;
            g_cap.format     = handleData->frameCaptureMode.attrs.format;
            AUDIO_FUNC_LOGI("SM8850 CAPTURE HW_PARAMS rate=%{public}u ch=%{public}u fmt=%{public}d",
                            g_cap.sampleRate, g_cap.channels, g_cap.format);
            break;

        case AUDIO_DRV_PCM_IOCTL_PREPARE_CAPTURE:
            break;

        case AUDIO_DRV_PCM_IOCTRL_START_CAPTURE:
            g_cap.paused = false;
            ret = StartCaptureLocked() ? HDF_SUCCESS : HDF_FAILURE;
            break;

        case AUDIO_DRV_PCM_IOCTL_READ:
            ret = ReadPcmLocked(handleData);
            break;

        case AUDIO_DRV_PCM_IOCTRL_STOP_CAPTURE:
            StopCaptureLocked();
            break;

        case AUDIO_DRV_PCM_IOCTRL_CAPTURE_CLOSE:
            StopCaptureLocked();
            g_cap.opened = false;
            AUDIO_FUNC_LOGI("SM8850 CAPTURE_CLOSE");
            break;

        case AUDIODRV_CTL_IOCTL_PAUSE_WRITE_CAPTURE:
            g_cap.paused = handleData->captureMode.ctlParam.pause;
            break;

        case AUDIODRV_CTL_IOCTL_PAUSE_READ_CAPTURE:
            handleData->captureMode.ctlParam.pause = g_cap.paused;
            break;

        case AUDIODRV_CTL_IOCTL_ELEM_WRITE_CAPTURE:
            g_cap.volume = handleData->captureMode.ctlParam.volume;
            break;

        case AUDIODRV_CTL_IOCTL_ELEM_READ_CAPTURE:
            handleData->captureMode.ctlParam.volume = g_cap.volume;
            break;

        case AUDIODRV_CTL_IOCTL_VOL_THRESHOLD_CAPTURE:
            handleData->captureMode.ctlParam.volThreshold.volMin = 0;
            handleData->captureMode.ctlParam.volThreshold.volMax = 100;
            break;

        case AUDIODRV_CTL_IOCTL_MUTE_WRITE_CAPTURE:
            g_cap.muted = handleData->captureMode.ctlParam.mute;
            break;

        case AUDIODRV_CTL_IOCTL_MUTE_READ_CAPTURE:
            handleData->captureMode.ctlParam.mute = g_cap.muted;
            break;

        case AUDIODRV_CTL_IOCTL_GAIN_WRITE_CAPTURE:
            g_cap.gain = handleData->captureMode.ctlParam.audioGain.gain;
            break;

        case AUDIODRV_CTL_IOCTL_GAIN_READ_CAPTURE:
            handleData->captureMode.ctlParam.audioGain.gain = g_cap.gain;
            break;

        case AUDIODRV_CTL_IOCTL_GAINTHRESHOLD_CAPTURE:
            handleData->captureMode.ctlParam.audioGain.gainMin = 0.0f;
            handleData->captureMode.ctlParam.audioGain.gainMax = 1.0f;
            break;

        case AUDIODRV_CTL_IOCTL_SCENESELECT_CAPTURE:
            break;

        default:
            break;
    }
    pthread_mutex_unlock(&g_cap.mtx);
    return ret;
}
