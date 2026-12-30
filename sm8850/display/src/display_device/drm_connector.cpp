/*
 * Copyright (c) 2021-2023 Huawei Device Co., Ltd.
 * Copyright 2024 Cix Technology Group Co., Ltd.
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

#include "drm_connector.h"
#include <algorithm>
#include <xf86drm.h>
#include <xf86drmMode.h>
#include <cinttypes>
#include <securec.h>
#include "display_log.h"
#include "drm_device.h"
#include "drm_vsync_worker.h"

namespace OHOS {
namespace HDI {
namespace DISPLAY {
void DrmMode::ConvertToHdiMode(DisplayModeInfo &hdiMode)
{
    hdiMode.height = mModeInfo.vdisplay;
    hdiMode.width = mModeInfo.hdisplay;
    hdiMode.freshRate = mModeInfo.vrefresh;
    hdiMode.id = mId;
}

DrmConnector::DrmConnector(drmModeConnector c, FdPtr &fd)
    : mId(c.connector_id),
      mPhyWidth(c.mmWidth),
      mPhyHeight(c.mmHeight),
      mEncoderId(c.encoder_id),
      mConnectState(c.connection),
      mDrmFdPtr(fd)
{
    DISPLAY_LOGD("encoder_id %{public}d", mEncoderId);
    DISPLAY_LOGD("the connect state is %{public}d", mConnectState);

    for (int i = 0; i < c.count_encoders; i++) {
        mPossibleEncoders.push_back(c.encoders[i]);
        DISPLAY_LOGD("add possible encoder id %{public}d", c.encoders[i]);
    }

    ConvertToHdiType(c.connector_type, mType);
    ConvertTypeToName(mType, mName);
    InitModes(c);
    DISPLAY_LOGD("name %{public}s", mName.c_str());
}

void DrmConnector::InitModes(drmModeConnector c)
{
    DISPLAY_LOGD("id %{public}d  mode size %{public}d", mId, c.count_modes);
    mModes.clear();
    mPreferenceId = INVALID_MODE_ID;
    int32_t preferredFlagId = INVALID_MODE_ID;
    uint32_t bestPixels = 0;
    uint32_t bestVrefresh = 0;
    for (int i = 0; i < c.count_modes; i++) {
        drmModeModeInfoPtr mode = c.modes + i;
        DISPLAY_LOGI("mode[%{public}d]: %{public}dx%{public}d@%{public}dHz type=0x%{public}x name=%{public}s",
            i, mode->hdisplay, mode->vdisplay, mode->vrefresh, mode->type, mode->name);
        if ((mode->type & DRM_MODE_TYPE_PREFERRED) && preferredFlagId == INVALID_MODE_ID) {
            preferredFlagId = i;
        }
        uint32_t pixels = static_cast<uint32_t>(mode->hdisplay) * static_cast<uint32_t>(mode->vdisplay);
        if (pixels > bestPixels || (pixels == bestPixels && mode->vrefresh > bestVrefresh)) {
            bestPixels = pixels;
            bestVrefresh = mode->vrefresh;
            mPreferenceId = i;
        }
        mModes.emplace(i, DrmMode { *mode, i });
    }
    // Prefer kernel DRM_MODE_TYPE_PREFERRED mode (3392x2400@120Hz on Pad 3 Pro, matching hardware VBlank)
    // so RenderService activeMode refreshRate matches actual hardware VSync period (8.333ms).
    if (preferredFlagId != INVALID_MODE_ID) {
        mPreferenceId = preferredFlagId;
        bestVrefresh = mModes[preferredFlagId].GetModeInfoPtr()->vrefresh;
    }
    DISPLAY_LOGI("selected preferred mode id=%{public}d (%{public}u Hz) out of %{public}zd modes",
        mPreferenceId, bestVrefresh, mModes.size());
}

std::vector<int32_t> DrmConnector::GetCandidateModeIdsForPreferredRes() const
{
    std::vector<int32_t> candidates;
    if (mModes.empty()) {
        return candidates;
    }

    uint32_t targetW = 0;
    uint32_t targetH = 0;
    auto prefIt = mModes.find(mPreferenceId);
    if (prefIt != mModes.end()) {
        DrmMode m = prefIt->second;
        if (m.GetModeInfoPtr() != nullptr) {
            targetW = m.GetModeInfoPtr()->hdisplay;
            targetH = m.GetModeInfoPtr()->vdisplay;
        }
    }

    struct ModeCand {
        int32_t id;
        uint32_t vrefresh;
        uint32_t clock;
        bool preferred;
    };
    std::vector<ModeCand> list;
    for (const auto &kv : mModes) {
        DrmMode m = kv.second;
        const drmModeModeInfo *mi = m.GetModeInfoPtr();
        if (mi == nullptr) continue;
        if (targetW > 0 && targetH > 0 && (mi->hdisplay != targetW || mi->vdisplay != targetH)) {
            continue;
        }
        list.push_back({ kv.first, mi->vrefresh, mi->clock, (mi->type & DRM_MODE_TYPE_PREFERRED) != 0 });
    }
    std::sort(list.begin(), list.end(), [](const ModeCand &a, const ModeCand &b) {
        if (a.vrefresh != b.vrefresh) return a.vrefresh > b.vrefresh;
        if (a.preferred != b.preferred) return a.preferred;
        return a.clock < b.clock;
    });
    for (const auto &c : list) {
        candidates.push_back(c.id);
    }
    if (mPreferenceId != INVALID_MODE_ID &&
        std::find(candidates.begin(), candidates.end(), mPreferenceId) == candidates.end()) {
        candidates.push_back(mPreferenceId);
    }
    return candidates;
}

int32_t DrmConnector::Init(DrmDevice &drmDevice)
{
    int32_t ret;
    DrmProperty prop;
    DISPLAY_LOGD();
    DISPLAY_CHK_RETURN((mDrmFdPtr == nullptr), DISPLAY_FAILURE, DISPLAY_LOGE("the mDrmFdPtr is nullptr"));
    DISPLAY_CHK_RETURN((mDrmFdPtr->GetFd() == -1), DISPLAY_FAILURE, DISPLAY_LOGE("the drm fd is -1"));
    // find dpms prop
    ret = drmDevice.GetConnectorProperty(*this, PROP_DPMS, prop);
    DISPLAY_CHK_RETURN((ret != DISPLAY_SUCCESS), DISPLAY_FAILURE, DISPLAY_LOGE("can not get mode prop id"));
    mPropDpmsId = prop.propId;
    mDpmsState = prop.value;
    DISPLAY_LOGD("dpms state : %{public}" PRIu64 "", mDpmsState);
    // find the crtcid
    ret = drmDevice.GetConnectorProperty(*this, PROP_CRTCID, prop);
    DISPLAY_CHK_RETURN((ret != DISPLAY_SUCCESS), DISPLAY_FAILURE, DISPLAY_LOGE("cat not get out fence prop id"));
    mPropCrtcId = prop.propId;
    DISPLAY_LOGD("encoder_id %{public}d", mEncoderId);
    DISPLAY_LOGD("mPropCrtcId %{public}d", mPropCrtcId);
    ret = drmDevice.GetConnectorProperty(*this, PROP_MAX_BPC, prop);
    if (ret == DISPLAY_SUCCESS) {
        mPropMaxBpcId = prop.propId;
    }
    // find the brightness
    ret = drmDevice.GetConnectorProperty(*this, PROP_BRIGHTNESS, prop);
    if (ret == DISPLAY_SUCCESS) {
        mPropBrightnessId =  prop.propId;
        mBrightnessLevel = static_cast<uint32_t>(prop.value);
        DISPLAY_LOGD("prop brightness is %{public}d, level is %{public}d", mPropBrightnessId, mBrightnessLevel);
    } else {
        DISPLAY_LOGW("can not get the brightness prop, can not set the brightness");
    }
    return DISPLAY_SUCCESS;
}

int32_t DrmConnector::GetBrightness(uint32_t& level)
{
    level = mBrightnessLevel;
    return DISPLAY_SUCCESS;
}

int32_t DrmConnector::SetBrightness(uint32_t level)
{
    if (mType != DISP_INTF_MIPI) {
        mBrightnessLevel = level;
        return DISPLAY_SUCCESS;
    }
    static int32_t brFd = -1;
    static uint32_t maxBr = 8191;
    char buffer[16] = {0};

    DISPLAY_LOGD("set %{public}u", level);
    if (brFd < 0) {
        int maxFd = open("/sys/class/backlight/panel0-backlight/max_brightness", O_RDONLY);
        if (maxFd >= 0) {
            char mbuf[16] = {0};
            ssize_t n = read(maxFd, mbuf, sizeof(mbuf) - 1);
            close(maxFd);
            if (n > 0) {
                uint32_t parsed = static_cast<uint32_t>(atoi(mbuf));
                if (parsed > 0) {
                    maxBr = parsed;
                }
            }
        }
        brFd = open("/sys/class/backlight/panel0-backlight/brightness", O_WRONLY);
        if (brFd < 0) {
            brFd = open("/sys/class/backlight/backlight/brightness", O_WRONLY);
        }
        if (brFd < 0) {
            DISPLAY_LOGW("open panel0-backlight brightness failed errno=%{public}d", errno);
            return DISPLAY_SUCCESS;
        }
    }
    // OHOS DisplayPowerBrightness (highPrecisionMin=257, highPrecisionMax=65535) sends
    // 16-bit backlight levels [0, 65535]. Scale linearly across the full [0, maxBr] panel
    // range (e.g. 0..4095 on Pad 3 Pro KTZ8869) with no discontinuity at 255 during fade-out.
    constexpr uint32_t kMaxHighPrecisionBacklight = 65535;
    uint32_t hwLevel = 0;
    if (level > 0) {
        if (level >= kMaxHighPrecisionBacklight) {
            hwLevel = maxBr;
        } else {
            hwLevel = static_cast<uint32_t>(
                (static_cast<uint64_t>(level) * maxBr + (kMaxHighPrecisionBacklight / 2)) /
                kMaxHighPrecisionBacklight);
            if (hwLevel == 0) {
                hwLevel = 1;
            }
        }
    }
    int bytes = sprintf_s(buffer, sizeof(buffer), "%u\n", hwLevel);
    if (bytes > 0) {
        (void)write(brFd, buffer, bytes);
    }
    mBrightnessLevel = level;
    return DISPLAY_SUCCESS;
}

void DrmConnector::GetDisplayCap(DisplayCapability &cap)
{
    cap.phyHeight = mPhyHeight;
    cap.phyWidth = mPhyWidth;
    cap.type = mType;
    cap.name = mName;
    cap.supportLayers = mSupportLayers;
    cap.virtualDispCount = mVirtualDispCount;
    cap.supportWriteBack = mSupportWriteBack;
    cap.propertyCount = mPropertyCount;
}

void DrmConnector::ConvertTypeToName(uint32_t type, std::string &name)
{
    DISPLAY_LOGD("type %{public}d", type);
    switch (type) {
        case DISP_INTF_VGA:
            name = "VGA";
            break;
        case DISP_INTF_HDMI:
            name = "HDMI";
            break;
        case DISP_INTF_MIPI:
            name = "MIPI";
            break;
        default:
            name = "Unknown";
            break;
    }
}

void DrmConnector::ConvertToHdiType(uint32_t type, InterfaceType &hdiType)
{
    switch (type) {
        case DRM_MODE_CONNECTOR_VGA:
            hdiType = DISP_INTF_VGA;
            break;
        case DRM_MODE_CONNECTOR_DSI:
            hdiType = DISP_INTF_MIPI;
            break;
        case DRM_MODE_CONNECTOR_HDMIA:
        case DRM_MODE_CONNECTOR_HDMIB:
            hdiType = DISP_INTF_HDMI;
            break;
        case DRM_MODE_CONNECTOR_DisplayPort:
            hdiType = DISP_INTF_HDMI; //no DP
            break;
        default:
            hdiType = DISP_INTF_BUTT;
            break;
    }
}
int32_t DrmConnector::TryPickEncoder(IdMapPtr<DrmEncoder> &encoders, uint32_t encoderId, IdMapPtr<DrmCrtc> &crtcs,
    uint32_t &crtcId)
{
    int ret;
    auto encoderIter = encoders.find(encoderId);
    if (encoderIter == encoders.end()) {
        DISPLAY_LOGW("can not find encoder for id : %{public}d", encoderId);
        return DISPLAY_FAILURE;
    }

    auto &encoder = encoderIter->second;
    DISPLAY_LOGD("connector : %{public}d encoder : %{public}d", mId, encoder->GetId());
    ret = encoder->PickIdleCrtcId(crtcs, crtcId);
    DISPLAY_CHK_RETURN((ret == DISPLAY_SUCCESS), DISPLAY_SUCCESS,
        DISPLAY_LOGD("connector : %{public}d pick encoder : %{public}d", mId, encoder->GetId()));
    return DISPLAY_FAILURE;
}

int32_t DrmConnector::PickIdleCrtcId(IdMapPtr<DrmEncoder> &encoders, IdMapPtr<DrmCrtc> &crtcs, uint32_t &crtcId)
{
    DISPLAY_LOGD();
    DISPLAY_LOGD("encoder_id %{public}d", mEncoderId);
    int ret = TryPickEncoder(encoders, mEncoderId, crtcs, crtcId);
    DISPLAY_CHK_RETURN((ret == DISPLAY_SUCCESS), DISPLAY_SUCCESS,
        DISPLAY_LOGD("connector : %{public}d pick endcoder : %{public}d crtcId : %{public}d",
        mId, mEncoderId, crtcId));

    for (auto encoder : mPossibleEncoders) {
        ret = TryPickEncoder(encoders, encoder, crtcs, crtcId);
        DISPLAY_CHK_RETURN((ret == DISPLAY_SUCCESS), DISPLAY_SUCCESS,
            DISPLAY_LOGD("connector : %{public}d pick endcoder : %{public}d crtcId : %{public}d", mId, mEncoderId,
            crtcId));
    }

    DISPLAY_LOGW("can not pick a crtc for connector");
    return DISPLAY_FAILURE;
}

int32_t DrmConnector::UpdateModes()
{
    int drmFd = mDrmFdPtr->GetFd();
    drmModeConnectorPtr c = drmModeGetConnector(drmFd, mId);
    DISPLAY_CHK_RETURN((c == nullptr), DISPLAY_FAILURE, DISPLAY_LOGE("can not get connector"));
    mConnectState = c->connection;
    // init the modes
    InitModes(*c);
    drmModeFreeConnector(c);
    return DISPLAY_SUCCESS;
}

std::shared_ptr<DrmCrtc> DrmConnector::UpdateCrtcId(IdMapPtr<DrmEncoder> &encoders,
    IdMapPtr<DrmCrtc> &crtcs, bool plugIn, drmModeConnectorPtr c, int *crtc_id)
{
    std::shared_ptr<DrmCrtc> crtc = nullptr;
    int  encoderid = c->encoders[0];
    auto encoderIter = encoders.find(encoderid);
    if (encoderIter == encoders.end()) {
        DISPLAY_LOGW("can not find encoder for id : %{public}d", encoderid);
        return crtc;
    }

    auto &encoder = encoderIter->second;
    int possibleCrtcs = encoder->GetPossibleCrtcs();

    for (auto crtcIter = crtcs.begin(); crtcIter != crtcs.end(); ++crtcIter) {
        auto &posCrts = crtcIter->second;
        if ((1U << posCrts->GetPipe()) & static_cast<uint32_t>(possibleCrtcs)) {
            DISPLAY_LOGD("find crtc id %{public}d, pipe %{public}d", posCrts->GetId(), posCrts->GetPipe());
            crtc = posCrts;
            *crtc_id = posCrts->GetId();
            break;
        }
    }
    if (plugIn) {
        encoder->SetCrtcId(*crtc_id);
        mEncoderId = c->encoders[0];
    } else {
        *crtc_id = 0;
        mEncoderId = 0;
        encoder->SetCrtcId(0);
    }
    return crtc;
}

bool DrmConnector::RefreshFromDrm(bool &plugIn, uint32_t &staleCrtcId)
{
    staleCrtcId = 0;
    int drmFd = mDrmFdPtr->GetFd();
    drmModeConnectorPtr c = drmModeGetConnector(drmFd, mId);
    DISPLAY_CHK_RETURN((c == nullptr), false, DISPLAY_LOGE("can not get connector %{public}u", mId));

    if (mConnectState == c->connection) {
        DISPLAY_LOGD("connector %{public}u connect state unchanged (%{public}d)", mId, mConnectState);
        drmModeFreeConnector(c);
        return false;
    }

    plugIn = (c->connection == DRM_MODE_CONNECTED);
    mConnectState = c->connection;
    mPhyWidth = c->mmWidth;
    mPhyHeight = c->mmHeight;

    if (c->encoder_id != 0) {
        drmModeEncoderPtr enc = drmModeGetEncoder(drmFd, c->encoder_id);
        if (enc != nullptr) {
            staleCrtcId = enc->crtc_id;
            drmModeFreeEncoder(enc);
        }
    }

    if (plugIn) {
        if (c->encoder_id != 0) {
            mEncoderId = c->encoder_id;
        } else if (c->count_encoders > 0) {
            mEncoderId = c->encoders[0];
        }
        InitModes(*c);
        DISPLAY_LOGI("connector %{public}u (%{public}s) CONNECTED phy=%{public}ux%{public}u mm modes=%{public}zu staleCrtc=%{public}u",
            mId, mName.c_str(), mPhyWidth, mPhyHeight, mModes.size(), staleCrtcId);
    } else {
        mEncoderId = 0;
        mModes.clear();
        mPreferenceId = INVALID_MODE_ID;
        DISPLAY_LOGI("connector %{public}u (%{public}s) DISCONNECTED staleCrtc=%{public}u",
            mId, mName.c_str(), staleCrtcId);
    }

    drmModeFreeConnector(c);
    return true;
}

bool DrmConnector::HandleHotplug(IdMapPtr<DrmEncoder> &encoders, IdMapPtr<DrmCrtc> &crtcs, std::vector<std::shared_ptr<DrmPlane>> planes)
{
    DISPLAY_LOGD();
    int drmFd = mDrmFdPtr->GetFd();
    int ret;
    int crtc_id = 0;
    std::shared_ptr<DrmCrtc> crtc;
    uint32_t blob_id = 0;
    drmModeAtomicReq *pset = drmModeAtomicAlloc();
    DISPLAY_CHK_RETURN((pset == nullptr), false, DISPLAY_LOGE("drm atomic alloc failed errno %{public}d", errno));

    drmModeConnectorPtr c = drmModeGetConnector(drmFd, mId);
    DISPLAY_CHK_RETURN((c == nullptr), false, DISPLAY_LOGE("can not get connector"));
    if (mConnectState == c->connection) {
        DISPLAY_LOGD("mConnect State not changed");
        drmModeFreeConnector(c);
        return false;
    } else {
        bool plugIn = (c->connection == DRM_MODE_CONNECTED);
        crtc = UpdateCrtcId(encoders, crtcs, plugIn, c, &crtc_id);
        if (crtc == nullptr) {
            return false;
        }
        DISPLAY_LOGD("get crtc id %{public}d ", crtc_id);

        if (plugIn) {
            //Fixme: use the first mode.
            drmModeCreatePropertyBlob(drmFd, &c->modes[0], sizeof(c->modes[0]), &blob_id);
        } else {
            for (auto plane: planes) {
                plane->BindToPipe(0);
                ret = drmModeAtomicAddProperty(pset, plane->GetId(), plane->GetPropCrtcId(), 0);
                ret = drmModeAtomicAddProperty(pset, plane->GetId(), plane->GetPropFbId(), 0);
            }
        }
        // mDrmVsyncWorker->Init().EnableVsync(plugIn);
        ret = drmModeAtomicAddProperty(pset, GetId(), GetPropCrtcId(), crtc_id);
        DISPLAY_CHK_RETURN((ret < 0), false, DISPLAY_LOGE("can not add the crtc id: %{public}d prop errno: %{public}d", crtc_id, errno));
        ret = drmModeAtomicAddProperty(pset, crtc->GetId(), crtc->GetActivePropId(), (int)plugIn);
        DISPLAY_CHK_RETURN((ret < 0), false, DISPLAY_LOGE("can not add the active crtc id prop errno: %{public}d", errno));
        ret = drmModeAtomicAddProperty(pset, crtc->GetId(), crtc->GetModePropId(), blob_id);
        DISPLAY_CHK_RETURN((ret < 0), false, DISPLAY_LOGE("can not add the mode id prop errno: %{public}d", errno));

        ret = drmModeAtomicCommit(drmFd, pset, DRM_MODE_ATOMIC_ALLOW_MODESET, nullptr);
        DISPLAY_CHK_RETURN((ret < 0), false, DISPLAY_LOGE("%{public}s %{public}d commit failed %{public}d", plugIn ? "PowerOn" : "PowerOff", crtc_id, errno));
        drmModeAtomicFree(pset);

        mConnectState = c->connection;
        InitModes(*c);
        drmModeFreeConnector(c);
        return true;
    }
}

int32_t DrmConnector::GetDisplaySupportedModes(uint32_t *num, DisplayModeInfo *modes)
{
    DISPLAY_CHK_RETURN((num == nullptr), DISPLAY_NULL_PTR, DISPLAY_LOGE("num is nullptr"));
    *num = static_cast<int32_t>(mModes.size());
    if (modes != nullptr) {
        int i = 0;
        for (const auto &modeMap : mModes) {
            DrmMode mode = modeMap.second;
            mode.ConvertToHdiMode(*(modes + i));
            i++;
        }
    }
    return DISPLAY_SUCCESS;
}

int32_t DrmConnector::SetDpmsState(uint64_t dmps)
{
    DISPLAY_LOGD("dmps %{public}" PRIu64 "", dmps);
    int ret = drmModeConnectorSetProperty(mDrmFdPtr->GetFd(), mId, mPropDpmsId, dmps);
    DISPLAY_CHK_RETURN((ret != 0), DISPLAY_FAILURE, DISPLAY_LOGE("can not set dpms"));
    mDpmsState = dmps;
    return DISPLAY_SUCCESS;
}

bool DrmConnector::IsConnected()
{
    return (mConnectState == DRM_MODE_CONNECTED);
}

int32_t DrmConnector::GetModeFromId(int32_t id, DrmMode &mode)
{
    DISPLAY_LOGD();
    auto iter = mModes.find(id);
    if (iter == mModes.end()) {
        return DISPLAY_FAILURE;
    }
    mode = mModes[id];
    return DISPLAY_SUCCESS;
}

std::unique_ptr<DrmModeBlock> DrmConnector::GetModeBlockFromId(int32_t id)
{
    DISPLAY_LOGD("id %{public}d", id);
    auto iter = mModes.find(id);
    DISPLAY_CHK_RETURN((iter == mModes.end()), nullptr, DISPLAY_LOGE("can not the mode %{public}d", id));
    return std::make_unique<DrmModeBlock>(mModes[id], mDrmFdPtr->GetFd());
}

DrmModeBlock::DrmModeBlock(DrmMode &mode, int drmFd)
{
    DISPLAY_LOGD();
    mDrmFd = drmFd;
    Init(mode);
}

int32_t DrmModeBlock::Init(DrmMode &mode)
{
    int ret;
    DISPLAY_CHK_RETURN((mDrmFd < 0), DISPLAY_FAILURE, DISPLAY_LOGE("the drm fd is invalid"));
    drmModeModeInfo modeInfo = *(mode.GetModeInfoPtr());
    ret = drmModeCreatePropertyBlob(mDrmFd, static_cast<void *>(&modeInfo), sizeof(modeInfo), &mBlockId);
    DISPLAY_CHK_RETURN((ret != 0), DISPLAY_FAILURE, DISPLAY_LOGE("create property blob failed"));
    DISPLAY_LOGD("mBlockId %{public}d", mBlockId);
    return DISPLAY_SUCCESS;
}

DrmModeBlock::~DrmModeBlock()
{
    DISPLAY_LOGD("mBlockId %{public}d", mBlockId);
    if ((mBlockId != DRM_INVALID_ID) && (mDrmFd >= 0)) {
        int ret = drmModeDestroyPropertyBlob(mDrmFd, mBlockId);
        if (ret != 0) {
            DISPLAY_LOGE("destroy property blob failed errno %{public}d", errno);
        }
    } else {
        DISPLAY_LOGE("can not destruct the block id %{public}d drmFd %{public}d", mBlockId, mDrmFd);
    }
}
} // namespace OHOS
} // namespace HDI
} // namespace DISPLAY
