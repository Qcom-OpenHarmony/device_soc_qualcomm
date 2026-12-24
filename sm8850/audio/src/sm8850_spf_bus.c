/*
 * Copyright (c) 2026 OnePlus Pad 3 Pro OpenHarmony Port
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shared AudioReach SPF GPR / ION / DMA-BUF multiplexer implementation.
 */

#include "sm8850_spf_bus.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/dma-heap.h>
#include <poll.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "audio_uhdf_log.h"

#ifdef HDF_LOG_TAG
#undef HDF_LOG_TAG
#endif
#define HDF_LOG_TAG SM8850_SPF_BUS

#define AUDIO_IOCTL_MAGIC       'a'
#define IOCTL_MAP_PHYS_ADDR     _IOW(AUDIO_IOCTL_MAGIC, 97, int)
#define IOCTL_UNMAP_PHYS_ADDR   _IOW(AUDIO_IOCTL_MAGIC, 98, int)

#define Q_CAP                   32u
#define MAX_PKT_BYTES           512u

struct PktSlot {
    uint8_t data[MAX_PKT_BYTES];
    size_t  len;
};

struct PktRing {
    struct PktSlot slots[Q_CAP];
    uint32_t head;
    uint32_t tail;
    uint32_t count;
};

struct SpfClient {
    uint32_t srcPort;
    uint32_t nextTok;
    pthread_mutex_t mtx;
    pthread_cond_t  ctrlCond;
    pthread_cond_t  dataCond;
    bool            condInited;
    struct PktRing  ctrlQ;
    struct PktRing  dataQ;
};

struct SpfBus {
    pthread_mutex_t mtx;
    pthread_mutex_t writeMtx;
    int afd;
    int ifd;
    int hfd;
    int refCount;
    bool running;
    pthread_t rxThread;
    struct SpfClient clients[SPF_CLIENT_MAX];
};

static struct SpfBus g_bus = {
    .mtx = PTHREAD_MUTEX_INITIALIZER,
    .writeMtx = PTHREAD_MUTEX_INITIALIZER,
    .afd = -1,
    .ifd = -1,
    .hfd = -1,
    .refCount = 0,
    .running = false,
    .clients = {
        [SPF_CLIENT_RENDER] = {
            .srcPort = SPF_RENDER_SRC_PORT,
            .nextTok = 1,
            .mtx = PTHREAD_MUTEX_INITIALIZER,
        },
        [SPF_CLIENT_CAPTURE] = {
            .srcPort = SPF_CAPTURE_SRC_PORT,
            .nextTok = 1,
            .mtx = PTHREAD_MUTEX_INITIALIZER,
        },
    },
};

static void InitClientConds(struct SpfClient *c)
{
    if (c->condInited) return;
    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&c->ctrlCond, &attr);
    pthread_cond_init(&c->dataCond, &attr);
    pthread_condattr_destroy(&attr);
    c->condInited = true;
}

static void RingReset(struct PktRing *r)
{
    r->head = 0;
    r->tail = 0;
    r->count = 0;
}

static void RingPush(struct PktRing *r, const void *buf, size_t len)
{
    if (len > MAX_PKT_BYTES) len = MAX_PKT_BYTES;
    if (r->count == Q_CAP) {
        /* Drop oldest packet to avoid stalling the RX thread */
        r->head = (r->head + 1u) % Q_CAP;
        r->count--;
    }
    memcpy(r->slots[r->tail].data, buf, len);
    r->slots[r->tail].len = len;
    r->tail = (r->tail + 1u) % Q_CAP;
    r->count++;
}

static size_t RingPop(struct PktRing *r, void *out, size_t maxLen)
{
    if (r->count == 0) return 0;
    size_t len = r->slots[r->head].len;
    size_t cp = (len < maxLen) ? len : maxLen;
    if (out && cp > 0) memcpy(out, r->slots[r->head].data, cp);
    r->head = (r->head + 1u) % Q_CAP;
    r->count--;
    return cp;
}

static void MakeAbsTimeout(struct timespec *ts, int timeoutMs)
{
    clock_gettime(CLOCK_MONOTONIC, ts);
    ts->tv_sec += timeoutMs / 1000;
    ts->tv_nsec += (long)(timeoutMs % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec += 1;
        ts->tv_nsec -= 1000000000L;
    }
}

static void *SpfRxThreadMain(void *arg)
{
    (void)arg;
    uint8_t rb[MAX_PKT_BYTES];

    while (g_bus.running) {
        int afd = g_bus.afd;
        if (afd < 0) break;

        struct pollfd pf = { afd, POLLIN, 0 };
        int pr = poll(&pf, 1, 100);
        if (pr <= 0) continue;

        ssize_t r = read(afd, rb, sizeof(rb));
        if (r < (ssize_t)sizeof(struct SpfGprHdr)) continue;

        struct SpfGprHdr *rh = (struct SpfGprHdr *)rb;
        int cid = -1;
        if (rh->dstPort == SPF_RENDER_SRC_PORT) {
            cid = SPF_CLIENT_RENDER;
        } else if (rh->dstPort == SPF_CAPTURE_SRC_PORT) {
            cid = SPF_CLIENT_CAPTURE;
        } else {
            continue;
        }

        struct SpfClient *c = &g_bus.clients[cid];
        bool isData = (rh->opcode == DATA_RSP_WR_BUF_DONE_V2 ||
                       rh->opcode == DATA_RSP_RD_BUF_DONE_V2);

        pthread_mutex_lock(&c->mtx);
        if (isData) {
            RingPush(&c->dataQ, rb, (size_t)r);
            pthread_cond_signal(&c->dataCond);
        } else {
            RingPush(&c->ctrlQ, rb, (size_t)r);
            pthread_cond_signal(&c->ctrlCond);
        }
        pthread_mutex_unlock(&c->mtx);
    }
    return NULL;
}

__attribute__((visibility("default")))
int Sm8850SpfAcquire(int clientId)
{
    if (clientId < 0 || clientId >= SPF_CLIENT_MAX) return -1;

    pthread_mutex_lock(&g_bus.mtx);
    for (int i = 0; i < SPF_CLIENT_MAX; i++) {
        InitClientConds(&g_bus.clients[i]);
    }

    if (g_bus.refCount == 0) {
        g_bus.afd = open("/dev/aud_pasthru_adsp", O_RDWR);
        g_bus.ifd = open("/dev/msm_audio_ion", O_RDWR);
        g_bus.hfd = open("/dev/dma_heap/system", O_RDWR);
        if (g_bus.afd < 0 || g_bus.ifd < 0 || g_bus.hfd < 0) {
            AUDIO_FUNC_LOGE("SM8850 SPF bus open failed afd=%{public}d ifd=%{public}d hfd=%{public}d errno=%{public}d",
                            g_bus.afd, g_bus.ifd, g_bus.hfd, errno);
            if (g_bus.hfd >= 0) { close(g_bus.hfd); g_bus.hfd = -1; }
            if (g_bus.ifd >= 0) { close(g_bus.ifd); g_bus.ifd = -1; }
            if (g_bus.afd >= 0) { close(g_bus.afd); g_bus.afd = -1; }
            pthread_mutex_unlock(&g_bus.mtx);
            return -1;
        }
        g_bus.running = true;
        if (pthread_create(&g_bus.rxThread, NULL, SpfRxThreadMain, NULL) != 0) {
            g_bus.running = false;
            close(g_bus.hfd); g_bus.hfd = -1;
            close(g_bus.ifd); g_bus.ifd = -1;
            close(g_bus.afd); g_bus.afd = -1;
            pthread_mutex_unlock(&g_bus.mtx);
            return -1;
        }
        AUDIO_FUNC_LOGI("SM8850 shared SPF GPR bus opened (afd=%{public}d ifd=%{public}d hfd=%{public}d)",
                        g_bus.afd, g_bus.ifd, g_bus.hfd);
    }

    struct SpfClient *c = &g_bus.clients[clientId];
    pthread_mutex_lock(&c->mtx);
    RingReset(&c->ctrlQ);
    RingReset(&c->dataQ);
    pthread_mutex_unlock(&c->mtx);

    g_bus.refCount++;
    pthread_mutex_unlock(&g_bus.mtx);
    return 0;
}

__attribute__((visibility("default")))
void Sm8850SpfRelease(int clientId)
{
    if (clientId < 0 || clientId >= SPF_CLIENT_MAX) return;

    pthread_t joinTid = 0;
    bool shouldJoin = false;

    pthread_mutex_lock(&g_bus.mtx);
    struct SpfClient *c = &g_bus.clients[clientId];
    pthread_mutex_lock(&c->mtx);
    RingReset(&c->ctrlQ);
    RingReset(&c->dataQ);
    pthread_cond_broadcast(&c->ctrlCond);
    pthread_cond_broadcast(&c->dataCond);
    pthread_mutex_unlock(&c->mtx);

    if (g_bus.refCount > 0) {
        g_bus.refCount--;
    }
    if (g_bus.refCount == 0 && g_bus.running) {
        g_bus.running = false;
        joinTid = g_bus.rxThread;
        shouldJoin = true;
    }
    pthread_mutex_unlock(&g_bus.mtx);

    if (shouldJoin) {
        pthread_join(joinTid, NULL);
        pthread_mutex_lock(&g_bus.mtx);
        if (g_bus.refCount == 0) {
            if (g_bus.hfd >= 0) { close(g_bus.hfd); g_bus.hfd = -1; }
            if (g_bus.ifd >= 0) { close(g_bus.ifd); g_bus.ifd = -1; }
            if (g_bus.afd >= 0) { close(g_bus.afd); g_bus.afd = -1; }
            AUDIO_FUNC_LOGI("SM8850 shared SPF GPR bus closed (refCount=0)");
        }
        pthread_mutex_unlock(&g_bus.mtx);
    }
}

__attribute__((visibility("default")))
int Sm8850SpfWriteRaw(const void *pkt, size_t len)
{
    if (!pkt || len == 0 || g_bus.afd < 0) return -1;
    pthread_mutex_lock(&g_bus.writeMtx);
    int afd = g_bus.afd;
    ssize_t w = (afd >= 0) ? write(afd, pkt, len) : -1;
    pthread_mutex_unlock(&g_bus.writeMtx);
    return (w == (ssize_t)len) ? 0 : -1;
}

__attribute__((visibility("default")))
int Sm8850SpfSendSync(int clientId, uint32_t dstPort, uint32_t opcode, const void *payload, uint32_t plen,
                      bool hasApmHdr, uint32_t expectRsp, void *outBuf, size_t *outLen)
{
    if (clientId < 0 || clientId >= SPF_CLIENT_MAX || g_bus.afd < 0) return -1;
    struct SpfClient *c = &g_bus.clients[clientId];

    uint32_t total = (uint32_t)sizeof(struct SpfGprHdr) +
                     (hasApmHdr ? (uint32_t)sizeof(struct SpfApmCmdHdr) : 0u) + plen;
    uint8_t *pkt = (uint8_t *)calloc(1, total);
    if (!pkt) return -1;

    struct SpfGprHdr *h = (struct SpfGprHdr *)pkt;
    h->header = (((uint32_t)sizeof(struct SpfGprHdr) / 4u) << 4) | (total << 8);
    h->dstDomainId = GPR_DOMAIN_ADSP;
    h->srcDomainId = GPR_DOMAIN_APPS;
    h->srcPort = c->srcPort;
    h->dstPort = dstPort;
    h->token = __sync_fetch_and_add(&c->nextTok, 1u);
    h->opcode = opcode;

    uint8_t *p = pkt + sizeof(struct SpfGprHdr);
    if (hasApmHdr) {
        ((struct SpfApmCmdHdr *)p)->payloadSize = plen;
        p += sizeof(struct SpfApmCmdHdr);
    }
    if (plen && payload) memcpy(p, payload, plen);

    if (Sm8850SpfWriteRaw(pkt, total) < 0) {
        AUDIO_FUNC_LOGE("SM8850 SPF[%{public}d] GPR write op=0x%{public}08x failed errno=%{public}d",
                        clientId, opcode, errno);
        free(pkt);
        return -1;
    }
    free(pkt);

    struct timespec deadline;
    MakeAbsTimeout(&deadline, 2000);

    for (int tries = 0; tries < 24; tries++) {
        uint8_t rb[MAX_PKT_BYTES];
        size_t rlen = 0;

        pthread_mutex_lock(&c->mtx);
        while (c->ctrlQ.count == 0 && g_bus.running) {
            int wr = pthread_cond_timedwait(&c->ctrlCond, &c->mtx, &deadline);
            if (wr == ETIMEDOUT) {
                pthread_mutex_unlock(&c->mtx);
                AUDIO_FUNC_LOGE("SM8850 SPF[%{public}d] GPR timeout op=0x%{public}08x", clientId, opcode);
                return -1;
            }
        }
        rlen = RingPop(&c->ctrlQ, rb, sizeof(rb));
        pthread_mutex_unlock(&c->mtx);

        if (rlen < sizeof(struct SpfGprHdr)) continue;
        struct SpfGprHdr *rh = (struct SpfGprHdr *)rb;
        if (rh->opcode == GPR_BASIC_RSP && rlen >= sizeof(struct SpfGprHdr) + 8u) {
            uint32_t rop = 0, st = 0;
            memcpy(&rop, rb + sizeof(struct SpfGprHdr), 4);
            memcpy(&st, rb + sizeof(struct SpfGprHdr) + 4, 4);
            if (rop == opcode) {
                if (st != 0) {
                    AUDIO_FUNC_LOGE("SM8850 SPF[%{public}d] GPR op=0x%{public}08x failed st=0x%{public}x",
                                    clientId, rop, st);
                    return -1;
                }
                return 0;
            }
        } else if (expectRsp && rh->opcode == expectRsp) {
            if (outBuf && outLen) {
                size_t pl = rlen - sizeof(struct SpfGprHdr);
                if (pl > *outLen) pl = *outLen;
                memcpy(outBuf, rb + sizeof(struct SpfGprHdr), pl);
                *outLen = pl;
            }
            return 0;
        }
    }
    return -1;
}

__attribute__((visibility("default")))
int Sm8850SpfPopData(int clientId, void *outPkt, size_t maxLen, int timeoutMs)
{
    if (clientId < 0 || clientId >= SPF_CLIENT_MAX) return -1;
    struct SpfClient *c = &g_bus.clients[clientId];

    pthread_mutex_lock(&c->mtx);
    if (c->dataQ.count == 0 && timeoutMs > 0 && g_bus.running) {
        struct timespec deadline;
        MakeAbsTimeout(&deadline, timeoutMs);
        while (c->dataQ.count == 0 && g_bus.running) {
            int wr = pthread_cond_timedwait(&c->dataCond, &c->mtx, &deadline);
            if (wr == ETIMEDOUT) break;
        }
    }
    size_t rlen = RingPop(&c->dataQ, outPkt, maxLen);
    pthread_mutex_unlock(&c->mtx);
    return (int)rlen;
}

__attribute__((visibility("default")))
int Sm8850SpfAllocMapMem(int clientId, size_t bytes, int *outDmaFd, uint8_t **outVirt, uint32_t *outMemHandle)
{
    if (!outDmaFd || !outVirt || !outMemHandle || g_bus.hfd < 0 || g_bus.ifd < 0) return -1;
    *outDmaFd = -1;
    *outVirt = NULL;
    *outMemHandle = 0;

    struct dma_heap_allocation_data alloc;
    memset(&alloc, 0, sizeof(alloc));
    alloc.len = bytes;
    alloc.fd_flags = O_RDWR | O_CLOEXEC;
    if (ioctl(g_bus.hfd, DMA_HEAP_IOCTL_ALLOC, &alloc) < 0) {
        AUDIO_FUNC_LOGE("SM8850 SPF[%{public}d] DMA_HEAP_ALLOC failed errno=%{public}d", clientId, errno);
        return -1;
    }
    int dmaFd = (int)alloc.fd;
    uint8_t *virt = (uint8_t *)mmap(NULL, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, dmaFd, 0);
    if (virt == MAP_FAILED) {
        close(dmaFd);
        return -1;
    }
    memset(virt, 0, bytes);

    if (ioctl(g_bus.ifd, IOCTL_MAP_PHYS_ADDR, (unsigned long)dmaFd) < 0) {
        AUDIO_FUNC_LOGE("SM8850 SPF[%{public}d] IOCTL_MAP_PHYS_ADDR failed errno=%{public}d", clientId, errno);
        munmap(virt, bytes);
        close(dmaFd);
        return -1;
    }

    uint8_t mapReq[20];
    uint8_t *p = mapReq;
    SpfPut16(&p, 3); SpfPut16(&p, 1); SpfPut32(&p, 0x4);
    SpfPut32(&p, (uint32_t)dmaFd); SpfPut32(&p, 0); SpfPut32(&p, (uint32_t)bytes);
    uint32_t memHandle = 0;
    size_t rlen = sizeof(memHandle);
    if (Sm8850SpfSendSync(clientId, APM_IID, APM_CMD_MEM_MAP, mapReq, sizeof(mapReq), false,
                          APM_RSP_MEM_MAP, &memHandle, &rlen) < 0) {
        ioctl(g_bus.ifd, IOCTL_UNMAP_PHYS_ADDR, (unsigned long)dmaFd);
        munmap(virt, bytes);
        close(dmaFd);
        return -1;
    }

    *outDmaFd = dmaFd;
    *outVirt = virt;
    *outMemHandle = memHandle;
    return 0;
}

__attribute__((visibility("default")))
void Sm8850SpfUnmapFreeMem(int clientId, int dmaFd, uint8_t *virt, size_t bytes, uint32_t memHandle)
{
    if (memHandle) {
        Sm8850SpfSendSync(clientId, APM_IID, APM_CMD_MEM_UNMAP, &memHandle, 4, false, 0, NULL, NULL);
    }
    if (virt && virt != MAP_FAILED) {
        munmap(virt, bytes);
    }
    if (dmaFd >= 0) {
        if (g_bus.ifd >= 0) {
            ioctl(g_bus.ifd, IOCTL_UNMAP_PHYS_ADDR, (unsigned long)dmaFd);
        }
        close(dmaFd);
    }
}
