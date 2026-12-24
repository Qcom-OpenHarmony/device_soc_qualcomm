/*
 * Copyright (c) 2026 OnePlus Pad 3 Pro OpenHarmony Port
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shared AudioReach SPF GPR / ION / DMA-BUF multiplexer for SM8850 audio_host.
 *
 * Qualcomm's /dev/aud_pasthru_adsp (audio-pkt.c) maintains a single kernel RX
 * queue and invokes spf_core_apm_close_all() on release(). Render and capture
 * adapters inside audio_host must therefore share one open fd and demultiplex
 * responses by GPR dstPort so simultaneous full-duplex audio works cleanly.
 */

#ifndef SM8850_SPF_BUS_H
#define SM8850_SPF_BUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SPF_CLIENT_RENDER       0
#define SPF_CLIENT_CAPTURE      1
#define SPF_CLIENT_MAX          2

#define GPR_DOMAIN_ADSP         2
#define GPR_DOMAIN_APPS         3
#define SPF_RENDER_SRC_PORT     0x20001001u
#define SPF_CAPTURE_SRC_PORT    0x20002001u

#define APM_IID                 0x00000001u
#define PRM_IID                 0x00000002u

#define APM_CMD_GRAPH_OPEN      0x01001000u
#define APM_CMD_GRAPH_PREPARE   0x01001001u
#define APM_CMD_GRAPH_START     0x01001002u
#define APM_CMD_GRAPH_STOP      0x01001003u
#define APM_CMD_GRAPH_CLOSE     0x01001004u
#define APM_CMD_SET_CFG         0x01001006u
#define APM_CMD_MEM_MAP         0x0100100Cu
#define APM_CMD_MEM_UNMAP       0x0100100Du
#define APM_RSP_MEM_MAP         0x02001001u
#define GPR_BASIC_RSP           0x02001005u

#define PRM_CMD_REQ_HW_RSC      0x0100100Fu
#define PRM_CMD_REL_HW_RSC      0x01001010u
#define PRM_RSP_REQ_HW_RSC      0x02001002u
#define PRM_RSP_REL_HW_RSC      0x02001003u

#define DATA_CMD_WR_BUF_V2      0x0400100Au
#define DATA_CMD_RD_BUF_V2      0x0400100Bu
#define DATA_RSP_WR_BUF_DONE_V2 0x05001004u
#define DATA_RSP_RD_BUF_DONE_V2 0x05001005u

#define SPF_ALIGN8(x)           (((x) + 7u) & ~7u)

struct __attribute__((packed)) SpfGprHdr {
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

struct __attribute__((packed)) SpfApmCmdHdr {
    uint32_t payloadAddrLsw;
    uint32_t payloadAddrMsw;
    uint32_t memMapHandle;
    uint32_t payloadSize;
};

static inline void SpfPut32(uint8_t **p, uint32_t v)
{
    __builtin_memcpy(*p, &v, 4);
    *p += 4;
}

static inline void SpfPut16(uint8_t **p, uint16_t v)
{
    __builtin_memcpy(*p, &v, 2);
    *p += 2;
}

int  Sm8850SpfAcquire(int clientId);
void Sm8850SpfRelease(int clientId);
int  Sm8850SpfAllocMapMem(int clientId, size_t bytes, int *outDmaFd, uint8_t **outVirt, uint32_t *outMemHandle);
void Sm8850SpfUnmapFreeMem(int clientId, int dmaFd, uint8_t *virt, size_t bytes, uint32_t memHandle);
int  Sm8850SpfSendSync(int clientId, uint32_t dstPort, uint32_t opcode, const void *payload, uint32_t plen,
                       bool hasApmHdr, uint32_t expectRsp, void *outBuf, size_t *outLen);
int  Sm8850SpfWriteRaw(const void *pkt, size_t len);
int  Sm8850SpfPopData(int clientId, void *outPkt, size_t maxLen, int timeoutMs);

#ifdef __cplusplus
}
#endif

#endif /* SM8850_SPF_BUS_H */
