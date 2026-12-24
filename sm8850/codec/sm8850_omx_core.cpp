/*
 * Copyright (c) 2026 OnePlus Pad 3 Pro OpenHarmony Port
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

#include <cstring>
#include <OMX_Component.h>
#include <OMX_Core.h>
#include "hilog/log.h"
#include "sm8850_v4l2_component.h"

#ifdef LOG_DOMAIN
#undef LOG_DOMAIN
#endif
#define LOG_DOMAIN 0xD002517
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "SM8850_OMX_CORE"

namespace {
using OHOS::SM8850::Codec::CodecKind;
using OHOS::SM8850::Codec::Sm8850V4l2Component;

struct CompEntry {
    const char *name;
    const char *role;
    CodecKind kind;
};

constexpr CompEntry kComponents[] = {
    {"OMX.qcom.video_decoder.avc", "video_decoder.avc", CodecKind::DEC_AVC},
    {"OMX.qcom.video_decoder.hevc", "video_decoder.hevc", CodecKind::DEC_HEVC},
    {"OMX.qcom.video_encoder.avc", "video_encoder.avc", CodecKind::ENC_AVC},
    {"OMX.qcom.video_encoder.hevc", "video_encoder.hevc", CodecKind::ENC_HEVC},
};
constexpr size_t kComponentCount = sizeof(kComponents) / sizeof(kComponents[0]);
} // namespace

extern "C" {

OMX_API OMX_ERRORTYPE OMX_APIENTRY OMX_Init(void)
{
    HILOG_INFO(LOG_CORE, "SM8850 V4L2 OMX_Core initialized (%{public}zu components)", kComponentCount);
    return OMX_ErrorNone;
}

OMX_API OMX_ERRORTYPE OMX_APIENTRY OMX_Deinit(void)
{
    HILOG_INFO(LOG_CORE, "SM8850 V4L2 OMX_Core deinitialized");
    return OMX_ErrorNone;
}

OMX_API OMX_ERRORTYPE OMX_APIENTRY OMX_ComponentNameEnum(
    OMX_STRING cComponentName, OMX_U32 nNameLength, OMX_U32 nIndex)
{
    if (cComponentName == nullptr || nNameLength == 0) {
        return OMX_ErrorBadParameter;
    }
    if (nIndex >= kComponentCount) {
        return OMX_ErrorNoMore;
    }
    std::strncpy(cComponentName, kComponents[nIndex].name, nNameLength - 1);
    cComponentName[nNameLength - 1] = '\0';
    return OMX_ErrorNone;
}

OMX_API OMX_ERRORTYPE OMX_APIENTRY OMX_GetHandle(
    OMX_HANDLETYPE *pHandle, OMX_STRING cComponentName,
    OMX_PTR pAppData, OMX_CALLBACKTYPE *pCallBacks)
{
    if (pHandle == nullptr || cComponentName == nullptr || pCallBacks == nullptr) {
        return OMX_ErrorBadParameter;
    }
    for (size_t i = 0; i < kComponentCount; ++i) {
        if (std::strcmp(cComponentName, kComponents[i].name) == 0) {
            auto *comp = new Sm8850V4l2Component(kComponents[i].name, kComponents[i].kind);
            OMX_ERRORTYPE err = comp->Init(pAppData, pCallBacks);
            if (err != OMX_ErrorNone) {
                delete comp;
                return err;
            }
            *pHandle = comp->GetOmxComponent();
            return OMX_ErrorNone;
        }
    }
    HILOG_ERROR(LOG_CORE, "OMX_GetHandle: unknown component %{public}s", cComponentName);
    return OMX_ErrorComponentNotFound;
}

OMX_API OMX_ERRORTYPE OMX_APIENTRY OMX_FreeHandle(OMX_HANDLETYPE hComponent)
{
    if (hComponent == nullptr) {
        return OMX_ErrorBadParameter;
    }
    auto *comp = reinterpret_cast<OMX_COMPONENTTYPE *>(hComponent);
    if (comp->ComponentDeInit != nullptr) {
        return comp->ComponentDeInit(hComponent);
    }
    return OMX_ErrorNone;
}

OMX_API OMX_ERRORTYPE OMX_APIENTRY OMX_GetRolesOfComponent(
    OMX_STRING compName, OMX_U32 *pNumRoles, OMX_U8 **roles)
{
    if (compName == nullptr || pNumRoles == nullptr) {
        return OMX_ErrorBadParameter;
    }
    for (size_t i = 0; i < kComponentCount; ++i) {
        if (std::strcmp(compName, kComponents[i].name) == 0) {
            if (roles == nullptr) {
                *pNumRoles = 1;
                return OMX_ErrorNone;
            }
            if (*pNumRoles >= 1 && roles[0] != nullptr) {
                std::strncpy(reinterpret_cast<char *>(roles[0]), kComponents[i].role,
                             OMX_MAX_STRINGNAME_SIZE - 1);
                roles[0][OMX_MAX_STRINGNAME_SIZE - 1] = '\0';
                *pNumRoles = 1;
                return OMX_ErrorNone;
            }
            return OMX_ErrorBadParameter;
        }
    }
    return OMX_ErrorComponentNotFound;
}

} // extern "C"
