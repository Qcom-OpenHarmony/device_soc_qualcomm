/*
 * Copyright (c) 2021-2023 Huawei Device Co., Ltd.
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "drm_display.h"
#include <string>
#include <cerrno>
#include <memory>
#include <sys/ioctl.h>
#include <xf86drm.h>
#include <xf86drmMode.h>
#include "display_buffer_vdi_impl.h"
#include "display_log.h"
#include "drm_device.h"
#include "drm_vsync_worker.h"
#include "hdi_drm_composition.h"
#include "idisplay_buffer_vdi.h"

namespace OHOS {
namespace HDI {
namespace DISPLAY {
using namespace OHOS::HDI::Display::Buffer::V1_0;
DrmDisplay::DrmDisplay(std::shared_ptr<DrmConnector> connector, std::shared_ptr<DrmCrtc> crtc,
    std::shared_ptr<DrmDevice> drmDevice)
    : mDrmDevice(drmDevice), mConnector(connector), mCrtc(crtc)
{
    DISPLAY_LOGD();
}

DrmDisplay::~DrmDisplay()
{
    if (mCrtc != nullptr) {
        mCrtc->UnBindDisplay(GetId());
    }
}

int32_t DrmDisplay::Init()
{
    int ret;
    DISPLAY_CHK_RETURN((mCrtc == nullptr), DISPLAY_FAILURE, DISPLAY_LOGE("crtc is null"));
    DISPLAY_CHK_RETURN((mConnector == nullptr), DISPLAY_FAILURE, DISPLAY_LOGE("connector is null"));
    DISPLAY_CHK_RETURN((mDrmDevice == nullptr), DISPLAY_FAILURE, DISPLAY_LOGE("drmDevice is null"));
    DISPLAY_LOGD();

    ret = HdiDisplay::Init();
    DISPLAY_CHK_RETURN((ret != DISPLAY_SUCCESS), DISPLAY_FAILURE, DISPLAY_LOGE("init failed"));

    auto postComp = std::make_unique<HdiDrmComposition>(mConnector, mCrtc, mDrmDevice);
    DISPLAY_CHK_RETURN((postComp == nullptr), DISPLAY_FAILURE,
        DISPLAY_LOGE("can not new HdiDrmComposition errno %{public}d", errno));
    ret = postComp->Init();
    DISPLAY_CHK_RETURN((ret != DISPLAY_SUCCESS), DISPLAY_FAILURE, DISPLAY_LOGE("can not init HdiDrmComposition"));
    mComposer = std::make_unique<HdiComposer>(nullptr, std::move(postComp));
    ret = mCrtc->BindToDisplay(GetId());
    DISPLAY_CHK_RETURN((ret != DISPLAY_SUCCESS), DISPLAY_FAILURE, DISPLAY_LOGE("bind crtc failed"));

    if (mConnector->IsConnected()) {
        // If connector was previously attached to a different CRTC (e.g. before composer_host restart),
        // record it as stale so the first atomic modeset cleanly disables it when switching to mCrtc.
        uint32_t encId = mConnector->GetEncoderId();
        if (encId != 0) {
            drmModeEncoderPtr enc = drmModeGetEncoder(mDrmDevice->GetDrmFd(), encId);
            if (enc != nullptr) {
                if (enc->crtc_id != 0 && enc->crtc_id != mCrtc->GetId()) {
                    HdiDrmComposition *drmComp = static_cast<HdiDrmComposition *>(mComposer->GetPostCompostion());
                    drmComp->SetStaleCrtcId(enc->crtc_id);
                    DISPLAY_LOGI("Display %{public}u clearing stale CRTC %{public}u -> bound CRTC %{public}u",
                        mId, enc->crtc_id, mCrtc->GetId());
                }
                drmModeFreeEncoder(enc);
            }
        }
        ret = ChosePreferenceMode();
        DISPLAY_CHK_RETURN((ret != DISPLAY_SUCCESS), DISPLAY_FAILURE, DISPLAY_LOGE("choose preference mode failed"));
    }
    DISPLAY_LOGI("Display %{public}d (connector=%{public}u crtc=%{public}u pipe=%{public}u) Create Success",
        mId, mConnector->GetId(), mCrtc->GetId(), mCrtc->GetPipe());
    return DISPLAY_SUCCESS;
}

int32_t DrmDisplay::GetDisplayCapability(DisplayCapability *info)
{
    mConnector->GetDisplayCap(*info);
    return DISPLAY_SUCCESS;
}

int32_t DrmDisplay::GetDisplaySupportedModes(uint32_t *num, DisplayModeInfo *modes)
{
    mConnector->GetDisplaySupportedModes(num, modes);
    return DISPLAY_SUCCESS;
}

int32_t DrmDisplay::GetDisplayMode(uint32_t *modeId)
{
    DISPLAY_CHK_RETURN((modeId == nullptr), DISPLAY_NULL_PTR, DISPLAY_LOGE("the in modeId is nullptr"));
    *modeId = mCrtc->GetActiveModeId();
    return DISPLAY_SUCCESS;
}

int32_t DrmDisplay::SetDisplayMode(uint32_t modeId)
{
    DISPLAY_CHK_RETURN((!mConnector->HasMode(static_cast<int32_t>(modeId))), DISPLAY_PARAM_ERR,
        DISPLAY_LOGE("invalid mode id %{public}u", modeId));
    DISPLAY_LOGI("SetDisplayMode: modeId=%{public}u", modeId);
    return mCrtc->SetActivieMode(static_cast<int32_t>(modeId));
}

int32_t DrmDisplay::GetDisplayPowerStatus(DispPowerStatus *status)
{
    DISPLAY_CHK_RETURN((status == nullptr), DISPLAY_NULL_PTR, DISPLAY_LOGE("status is nullptr"));
    *status = mPowerStatus;
    return DISPLAY_SUCCESS;
}

int32_t DrmDisplay::SetDisplayPowerStatus(DispPowerStatus status)
{
    DISPLAY_LOGI("SetDisplayPowerStatus disp=%{public}u power state %{public}u -> %{public}u",
        mId, mPowerStatus, status);
    if (status == mPowerStatus) {
        return DISPLAY_SUCCESS;
    }
    bool turningOff = (status == POWER_STATUS_OFF || status == POWER_STATUS_SUSPEND || status == POWER_STATUS_STANDBY);
    bool wasOff = (mPowerStatus == POWER_STATUS_OFF || mPowerStatus == POWER_STATUS_SUSPEND ||
        mPowerStatus == POWER_STATUS_STANDBY);
    HdiDrmComposition *drmComp = static_cast<HdiDrmComposition *>(mComposer->GetPostCompostion());

    if (turningOff && !wasOff) {
        if (mConnector->GetType() == DISP_INTF_MIPI) {
            uint32_t cur = 0;
            if (mConnector->GetBrightness(cur) == DISPLAY_SUCCESS && cur > 0) {
                mSavedBacklight = cur;
            }
            mConnector->SetBrightness(0);
        }
        if (mVsyncWorker != nullptr) {
            mVsyncWorker->EnableVsync(false);
        }
        if (mConnector->IsConnected() && drmComp != nullptr) {
            drmComp->SetPowerActive(false);
        }
        mPowerStatus = status;
        return DISPLAY_SUCCESS;
    }

    if (status == POWER_STATUS_ON && wasOff) {
        mPowerStatus = status;
        if (mConnector->IsConnected() && drmComp != nullptr) {
            if (drmComp->SetPowerActive(true) != DISPLAY_SUCCESS) {
                DISPLAY_LOGW("SetPowerActive(ON) failed on disp=%{public}u, falling back to PushFirstFrame", mId);
                mCrtc->SetActivieMode(mCrtc->GetActiveModeId());
                PushFirstFrame();
            }
        }
        if (mConnector->GetType() == DISP_INTF_MIPI) {
            uint32_t restore = (mSavedBacklight > 0) ? mSavedBacklight : 32768;
            mConnector->SetBrightness(restore);
        }
        if (mVsyncWorker != nullptr && mVsyncEnabled) {
            mVsyncWorker->EnableVsync(true);
        }
        return DISPLAY_SUCCESS;
    }

    mPowerStatus = status;
    return DISPLAY_SUCCESS;
}

int32_t DrmDisplay::ConvertToHdiPowerState(uint32_t drmPowerState, DispPowerStatus &hdiPowerState)
{
    int32_t ret = DISPLAY_SUCCESS;
    switch (drmPowerState) {
        case DRM_MODE_DPMS_OFF:
            hdiPowerState = POWER_STATUS_OFF;
            break;
        case DRM_MODE_DPMS_ON:
            hdiPowerState = POWER_STATUS_ON;
            break;
        case DRM_MODE_DPMS_STANDBY:
            hdiPowerState = POWER_STATUS_STANDBY;
            break;
        case DRM_MODE_DPMS_SUSPEND:
            hdiPowerState = POWER_STATUS_SUSPEND;
            break;
        default:
            hdiPowerState = POWER_STATUS_BUTT;
            ret = DISPLAY_FAILURE;
            break;
    }
    DISPLAY_LOGD("hdi power state %{public}u", hdiPowerState);
    return ret;
}

int32_t DrmDisplay::ConvertToDrmPowerState(DispPowerStatus hdiPowerState, uint32_t &drmPowerState)
{
    int32_t ret = DISPLAY_SUCCESS;
    switch (hdiPowerState) {
        case POWER_STATUS_OFF:
            drmPowerState = DRM_MODE_DPMS_OFF;
            break;
        case POWER_STATUS_ON:
            drmPowerState = DRM_MODE_DPMS_ON;
            break;
        case POWER_STATUS_STANDBY:
            drmPowerState = DRM_MODE_DPMS_STANDBY;
            break;
        case POWER_STATUS_SUSPEND:
            drmPowerState = DRM_MODE_DPMS_SUSPEND;
            break;
        default:
            ret = DISPLAY_FAILURE;
            break;
    }
    return ret;
}

std::unique_ptr<HdiLayer> DrmDisplay::CreateHdiLayer(LayerType type)
{
    DISPLAY_LOGD();
    return std::make_unique<HdiDrmLayer>(type);
}

int32_t DrmDisplay::WaitForVBlank(uint64_t *ns)
{
    int ret;
    constexpr uint64_t nPerS = 1000000000;
    constexpr uint64_t nPerUS = 1000;
    drmVBlank vbl = {
        .request.type = DRM_VBLANK_RELATIVE,
        .request.sequence = 0,
        .request.signal = 0,
    };
    DISPLAY_CHK_RETURN((ns == nullptr), DISPLAY_NULL_PTR, DISPLAY_LOGE("in ns is nullptr"));
    ret = drmWaitVBlank(mDrmDevice->GetDrmFd(), &vbl);
    DISPLAY_CHK_RETURN((ret != 0), DISPLAY_FAILURE, DISPLAY_LOGE("wait vblank failed errno %{public}d", errno));
    *ns = static_cast<uint64_t>(vbl.reply.tval_sec * nPerS + vbl.reply.tval_usec * nPerUS);
    return DISPLAY_SUCCESS;
}

bool DrmDisplay::IsConnected()
{
    DISPLAY_LOGD("conneted %{public}d", mConnector->IsConnected());
    return mConnector->IsConnected();
}

int32_t DrmDisplay::PushFirstFrame()
{
    std::shared_ptr<IDisplayBufferVdi> hdiImpl = std::make_shared<DisplayBufferVdiImpl>();
    int ret = DISPLAY_SUCCESS;
    DrmMode mode;
    ret = mConnector->GetModeFromId(mCrtc->GetActiveModeId(), mode);
    DISPLAY_CHK_RETURN((ret != DISPLAY_SUCCESS), DISPLAY_FAILURE,
        DISPLAY_LOGE("can not get the mode from id %{public}d", mCrtc->GetActiveModeId()));
    const AllocInfo info = {
        .width = mode.GetModeInfoPtr()->hdisplay,
        .height = mode.GetModeInfoPtr()->vdisplay,
        .usage = HBM_USE_MEM_DMA | HBM_USE_CPU_READ | HBM_USE_CPU_WRITE,
        .format = PIXEL_FMT_BGRA_8888
    };

    BufferHandle *buffer = nullptr;
    ret = hdiImpl->AllocMem(info, buffer);
    hdiImpl->Mmap(*buffer);
    DISPLAY_LOGD("buffer addr %{public}p", buffer->virAddr);
    memset(buffer->virAddr, 0, buffer->size);
    hdiImpl->Unmap(*buffer);
    DISPLAY_CHK_RETURN((ret != DISPLAY_SUCCESS), DISPLAY_FAILURE, DISPLAY_LOGE("can not alloc memory"));
    mClientLayer->SetLayerBuffer(buffer, -1);
    IRect rect = {0, 0, static_cast<int32_t>(info.width), static_cast<int32_t>(info.height)};
    mClientLayer->SetLayerRegion(&rect);
    mClientLayer->SetLayerCrop(&rect);
    mClientLayer->SetLayerZorder(1);

    std::vector<HdiLayer *> layers;
    HdiDrmComposition *drmComp = static_cast<HdiDrmComposition *>(mComposer->GetPostCompostion());
    drmComp->SetDisplayOff(false);
    ret = drmComp->SetLayers(layers, *mClientLayer);
    DISPLAY_CHK_RETURN((ret != DISPLAY_SUCCESS), DISPLAY_FAILURE,
        DISPLAY_LOGE("PushFirstFrame SetLayers failed disp=%{public}u", mId));
    ret = drmComp->Apply(true);
    DISPLAY_LOGI("PushFirstFrame disp=%{public}u %{public}dx%{public}d@%{public}uHz ret=%{public}d",
        mId, mode.GetModeInfoPtr()->hdisplay, mode.GetModeInfoPtr()->vdisplay,
        mode.GetModeInfoPtr()->vrefresh, ret);
    return ret;
}

int32_t DrmDisplay::ChosePreferenceMode()
{
    int32_t ret;
    int32_t modeId = mConnector->GetPreferenceId();
    if (modeId == INVALID_MODE_ID) {
        uint32_t num = 0;
        ret = GetDisplaySupportedModes(&num, nullptr);
        DISPLAY_CHK_RETURN((num == 0) && (ret != DISPLAY_SUCCESS), DISPLAY_FAILURE, DISPLAY_LOGE("can not get modes"));
        modeId = 0;
    }

    // For external DP/HDMI monitors, probe preferred-resolution modes from highest refresh rate down
    // using DRM_MODE_ATOMIC_TEST_ONLY so high-refresh monitors (e.g. 2560x1440@235Hz/165Hz/144Hz)
    // automatically bring up at the highest rate supported by SM8850 SDE and the DP link.
    if (mConnector->GetType() != DISP_INTF_MIPI) {
        HdiDrmComposition *drmComp = static_cast<HdiDrmComposition *>(mComposer->GetPostCompostion());
        auto candidates = mConnector->GetCandidateModeIdsForPreferredRes();
        for (int32_t candId : candidates) {
            if (drmComp->TestMode(candId)) {
                modeId = candId;
                break;
            }
        }
        DrmMode chosen;
        if (mConnector->GetModeFromId(modeId, chosen) == DISPLAY_SUCCESS && chosen.GetModeInfoPtr() != nullptr) {
            DISPLAY_LOGI("External disp=%{public}u chose modeId=%{public}d (%{public}dx%{public}d@%{public}uHz)",
                mId, modeId, chosen.GetModeInfoPtr()->hdisplay, chosen.GetModeInfoPtr()->vdisplay,
                chosen.GetModeInfoPtr()->vrefresh);
        }
    }

    ret = SetDisplayMode(modeId);
    // Push first frame to the drm, for that the vblank must init all the componet.
    DISPLAY_CHK_RETURN((ret != DISPLAY_SUCCESS), DISPLAY_FAILURE, DISPLAY_LOGE("set display mode failed"));
    return PushFirstFrame();
}

bool DrmDisplay::HandleHotplug()
{
    bool plugIn = false;
    uint32_t staleCrtcId = 0;
    if (!mConnector->RefreshFromDrm(plugIn, staleCrtcId)) {
        return false;
    }

    mConnector->Init(*mDrmDevice);
    HdiDrmComposition *drmComp = static_cast<HdiDrmComposition *>(mComposer->GetPostCompostion());
    if (plugIn) {
        if (staleCrtcId != 0 && staleCrtcId != mCrtc->GetId()) {
            drmComp->SetStaleCrtcId(staleCrtcId);
        }
        int32_t ret = ChosePreferenceMode();
        if (ret != DISPLAY_SUCCESS) {
            DISPLAY_LOGE("Hotplug CONNECTED disp=%{public}u ChosePreferenceMode failed ret=%{public}d", mId, ret);
            return false;
        }
        mPowerStatus = POWER_STATUS_ON;
        DISPLAY_LOGI("Hotplug CONNECTED disp=%{public}u activeMode=%{public}d ready",
            mId, mCrtc->GetActiveModeId());
        return true;
    } else {
        if (mVsyncWorker != nullptr) {
            mVsyncWorker->EnableVsync(false);
        }
        drmComp->DisableDisplay();
        mCrtc->SetActivieMode(INVALID_MODE_ID);
        mCrtc->ClearModeSet();
        mPowerStatus = POWER_STATUS_OFF;
        DISPLAY_LOGI("Hotplug DISCONNECTED disp=%{public}u cleaned up", mId);
        return true;
    }
}

int32_t DrmDisplay::RegDisplayVBlankCallback(VBlankCallback cb, void *data)
{
    if (!mVsyncWorker) {
        mVsyncWorker = std::make_unique<DrmVsyncWorker>(mDrmDevice->GetDrmFd());
        mVsyncWorker->Init();
    }
    std::shared_ptr<VsyncCallBack> vsyncCb = std::make_shared<VsyncCallBack>(cb, data, mCrtc->GetPipe());
    mVsyncWorker->ReqesterVBlankCb(vsyncCb);
    return DISPLAY_SUCCESS;
}

int32_t DrmDisplay::SetDisplayVsyncEnabled(bool enabled)
{
    DISPLAY_LOGD("disp=%{public}u enable %{public}d", mId, enabled);
    mVsyncEnabled = enabled;
    if (!mVsyncWorker) {
        mVsyncWorker = std::make_unique<DrmVsyncWorker>(mDrmDevice->GetDrmFd());
        mVsyncWorker->Init();
    }
    bool effective = enabled && (mPowerStatus == POWER_STATUS_ON);
    mVsyncWorker->EnableVsync(effective);
    return DISPLAY_SUCCESS;
}

int32_t DrmDisplay::GetDisplayBacklight(uint32_t *value)
{
    DISPLAY_CHK_RETURN((value == nullptr), DISPLAY_NULL_PTR, DISPLAY_LOGE("value is nullptr"));
    return mConnector->GetBrightness(*value);
}

int32_t DrmDisplay::SetDisplayBacklight(uint32_t value)
{
    return mConnector->SetBrightness(value);
}
} // namespace OHOS
} // namespace HDI
} // namespace DISPLAY
