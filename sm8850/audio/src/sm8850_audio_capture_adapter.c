/*
 * Copyright (c) 2026 OnePlus Pad 3 Pro OpenHarmony Port
 * SPDX-License-Identifier: Apache-2.0
 *
 * OpenHarmony 7.0 Primary Audio Capture Adapter (libaudio_capture_adapter.z.so)
 * for Qualcomm SM8850 (OnePlus Pad 3 Pro).
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "audio_if_lib_capture.h"
#include "audio_uhdf_log.h"
#include "osal_mem.h"

#ifdef HDF_LOG_TAG
#undef HDF_LOG_TAG
#endif
#define HDF_LOG_TAG SM8850_AUDIO_CAPTURE

static float g_capVol = 100.0f;
static bool  g_capMute = false;
static float g_capGain = 1.0f;
static uint64_t g_capFrames = 0;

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
    AUDIO_FUNC_LOGI("SM8850 Capture AudioGetAllCardInfo returned primary");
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
    switch (cmdId) {
        case AUDIO_DRV_PCM_IOCTRL_CAPTURE_OPEN:
            g_capFrames = 0;
            return HDF_SUCCESS;
        case AUDIO_DRV_PCM_IOCTL_READ: {
            size_t bytes = (size_t)handleData->frameCaptureMode.bufferSize;
            if (handleData->frameCaptureMode.buffer != NULL && bytes > 0) {
                memset(handleData->frameCaptureMode.buffer, 0, bytes);
            }
            usleep(20000);
            g_capFrames += handleData->frameCaptureMode.bufferFrameSize ?
                           handleData->frameCaptureMode.bufferFrameSize : 960;
            handleData->frameCaptureMode.frames = g_capFrames;
            return HDF_SUCCESS;
        }
        case AUDIODRV_CTL_IOCTL_ELEM_WRITE_CAPTURE:
            g_capVol = handleData->captureMode.ctlParam.volume;
            return HDF_SUCCESS;
        case AUDIODRV_CTL_IOCTL_ELEM_READ_CAPTURE:
            handleData->captureMode.ctlParam.volume = g_capVol;
            return HDF_SUCCESS;
        case AUDIODRV_CTL_IOCTL_VOL_THRESHOLD_CAPTURE:
            handleData->captureMode.ctlParam.volThreshold.volMin = 0;
            handleData->captureMode.ctlParam.volThreshold.volMax = 100;
            return HDF_SUCCESS;
        case AUDIODRV_CTL_IOCTL_MUTE_WRITE_CAPTURE:
            g_capMute = handleData->captureMode.ctlParam.mute;
            return HDF_SUCCESS;
        case AUDIODRV_CTL_IOCTL_MUTE_READ_CAPTURE:
            handleData->captureMode.ctlParam.mute = g_capMute;
            return HDF_SUCCESS;
        case AUDIODRV_CTL_IOCTL_GAIN_WRITE_CAPTURE:
            g_capGain = handleData->captureMode.ctlParam.audioGain.gain;
            return HDF_SUCCESS;
        case AUDIODRV_CTL_IOCTL_GAIN_READ_CAPTURE:
            handleData->captureMode.ctlParam.audioGain.gain = g_capGain;
            return HDF_SUCCESS;
        case AUDIODRV_CTL_IOCTL_GAINTHRESHOLD_CAPTURE:
            handleData->captureMode.ctlParam.audioGain.gainMin = 0.0f;
            handleData->captureMode.ctlParam.audioGain.gainMax = 1.0f;
            return HDF_SUCCESS;
        default:
            return HDF_SUCCESS;
    }
}
