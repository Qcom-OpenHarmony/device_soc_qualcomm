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

#include "hdi_drm_layer.h"
#include <cinttypes>
#include <cerrno>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>
#include "display_log.h"
#include "drm_device.h"

namespace OHOS {
namespace HDI {
namespace DISPLAY {
namespace {
class AsyncGemReaper {
public:
    static AsyncGemReaper &Instance()
    {
        static AsyncGemReaper *inst = new AsyncGemReaper();
        return *inst;
    }

    void Enqueue(std::shared_ptr<DrmGemBuffer> buf)
    {
        if (buf == nullptr) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mMutex);
            mQueue.push_back(std::move(buf));
        }
        mCv.notify_one();
    }

    void EnqueueBatch(std::vector<std::shared_ptr<DrmGemBuffer>> &&bufs)
    {
        if (bufs.empty()) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mMutex);
            for (auto &b : bufs) {
                if (b != nullptr) {
                    mQueue.push_back(std::move(b));
                }
            }
            bufs.clear();
        }
        mCv.notify_one();
    }

private:
    AsyncGemReaper()
    {
        std::thread([this]() { WorkerLoop(); }).detach();
    }

    void WorkerLoop()
    {
        std::vector<std::shared_ptr<DrmGemBuffer>> batch;
        while (true) {
            {
                std::unique_lock<std::mutex> lock(mMutex);
                mCv.wait(lock, [this]() { return !mQueue.empty(); });
                batch.swap(mQueue);
            }
            // Destroy DrmGemBuffers (drmModeRmFB + DRM_IOCTL_GEM_CLOSE) off the commit thread.
            batch.clear();
        }
    }

    std::mutex mMutex;
    std::condition_variable mCv;
    std::vector<std::shared_ptr<DrmGemBuffer>> mQueue;
};
} // namespace

void HdiDrmLayer::DeferGemBufferFree(std::shared_ptr<DrmGemBuffer> buf)
{
    AsyncGemReaper::Instance().Enqueue(std::move(buf));
}

void HdiDrmLayer::DeferGemBuffersFree(std::vector<std::shared_ptr<DrmGemBuffer>> &&bufs)
{
    AsyncGemReaper::Instance().EnqueueBatch(std::move(bufs));
}

HdiDrmLayer::~HdiDrmLayer()
{
    std::vector<std::shared_ptr<DrmGemBuffer>> toFree;
    toFree.reserve(mGemCache.size() + 2);
    for (auto &entry : mGemCache) {
        if (entry.buffer != nullptr) {
            toFree.push_back(std::move(entry.buffer));
        }
    }
    mGemCache.clear();
    if (mCurrentBuffer != nullptr) {
        toFree.push_back(std::move(mCurrentBuffer));
    }
    if (mLastBuffer != nullptr) {
        toFree.push_back(std::move(mLastBuffer));
    }
    DeferGemBuffersFree(std::move(toFree));
}
DrmGemBuffer::DrmGemBuffer(int drmFd, HdiLayerBuffer &hdl) : mDrmFd(drmFd)
{
    DISPLAY_LOGD();
    Init(mDrmFd, hdl);
}

void DrmGemBuffer::Init(int drmFd, HdiLayerBuffer &hdl)
{
    int ret;
    const int MAX_COUNT = 4;
    uint32_t pitches[MAX_COUNT] = {0};
    uint32_t gemHandles[MAX_COUNT] = {0};
    uint32_t offsets[MAX_COUNT] = {0};
    uint32_t plane_cnt = 0;

    DISPLAY_LOGD("hdl %{public}" PRIx64 "", hdl.GetPhysicalAddr());
    DISPLAY_CHK_RETURN_NOT_VALUE((drmFd < 0), DISPLAY_LOGE("can not init drmfd %{public}d", drmFd));
    mDrmFormat = DrmDevice::ConvertToDrmFormat(static_cast<PixelFormat>(hdl.GetFormat()));
    ret = drmPrimeFDToHandle(drmFd, hdl.GetFb(), &mGemHandle);
    DISPLAY_CHK_RETURN_NOT_VALUE((ret != 0), DISPLAY_LOGE("can not get handle errno %{public}d", errno));

    DrmDevice::GetDrmBufferinfo(mDrmFormat, hdl.GetStride(), hdl.GetHeight(), &plane_cnt, pitches, offsets);
    for (uint32_t i = 0; i < plane_cnt; i++)
        gemHandles[i] = mGemHandle;

    ret = drmModeAddFB2(drmFd, hdl.GetWight(), hdl.GetHeight(), mDrmFormat, gemHandles, pitches, offsets, &mFdId, 0);
    DISPLAY_LOGD("mGemHandle %{public}d  mFdId %{public}d", mGemHandle, mFdId);
    DISPLAY_LOGD("w: %{public}d  h: %{public}d mDrmFormat : %{public}d gemHandles: %{public}d pitches: %{public}d "
        "offsets: %{public}d",
        hdl.GetWight(), hdl.GetHeight(), mDrmFormat, gemHandles[0], pitches[0], offsets[0]);
    DISPLAY_CHK_RETURN_NOT_VALUE((ret != 0), DISPLAY_LOGE("can not add fb errno %{public}d", errno));
}

DrmGemBuffer::~DrmGemBuffer()
{
    DISPLAY_LOGD();
    if (mFdId) {
        if (drmModeRmFB(mDrmFd, mFdId)) {
            DISPLAY_LOGE("can not free fdid %{public}d errno %{public}d", mFdId, errno);
        }
    }

    if (mGemHandle) {
        struct drm_gem_close gemClose = { 0 };
        gemClose.handle = mGemHandle;
        if (drmIoctl(mDrmFd, DRM_IOCTL_GEM_CLOSE, &gemClose)) {
            DISPLAY_LOGD("can not free gem handle %{public}d errno : %{public}d", mGemHandle, errno);
        }
    }
}

bool DrmGemBuffer::IsValid()
{
    DISPLAY_LOGD();
    return (mGemHandle != INVALID_DRM_ID) && (mFdId != INVALID_DRM_ID);
}

std::shared_ptr<DrmGemBuffer> HdiDrmLayer::GetGemBuffer(int drmFd)
{
    DISPLAY_LOGD();
    HdiLayerBuffer *cur = GetCurrentBuffer();
    if (cur == nullptr) {
        return nullptr;
    }

    struct stat st = {};
    if (cur->GetFb() >= 0 && fstat(cur->GetFb(), &st) == 0 && st.st_ino != 0) {
        for (auto it = mGemCache.begin(); it != mGemCache.end(); ++it) {
            if (it->dev == st.st_dev && it->ino == st.st_ino &&
                it->width == cur->GetWight() && it->height == cur->GetHeight() &&
                it->stride == cur->GetStride() && it->format == cur->GetFormat()) {
                if (it != mGemCache.begin()) {
                    GemCacheEntry hit = std::move(*it);
                    mGemCache.erase(it);
                    mGemCache.push_front(std::move(hit));
                }
                return mGemCache.front().buffer;
            }
        }
        auto ptr = std::make_shared<DrmGemBuffer>(drmFd, *cur);
        if (!ptr->IsValid()) {
            return nullptr;
        }
        GemCacheEntry entry;
        entry.dev = st.st_dev;
        entry.ino = st.st_ino;
        entry.width = cur->GetWight();
        entry.height = cur->GetHeight();
        entry.stride = cur->GetStride();
        entry.format = cur->GetFormat();
        entry.buffer = std::move(ptr);
        mGemCache.push_front(std::move(entry));
        if (mGemCache.size() > MAX_GEM_CACHE_SIZE) {
            DeferGemBufferFree(std::move(mGemCache.back().buffer));
            mGemCache.pop_back();
        }
        return mGemCache.front().buffer;
    }

    std::shared_ptr<DrmGemBuffer> ptr = std::make_shared<DrmGemBuffer>(drmFd, *cur);
    if (!ptr->IsValid()) {
        return nullptr;
    }
    DeferGemBufferFree(std::move(mLastBuffer));
    mLastBuffer = std::move(mCurrentBuffer);
    mCurrentBuffer = std::move(ptr);
    return mCurrentBuffer;
}
} // namespace OHOS
} // namespace HDI
} // namespace DISPLAY
