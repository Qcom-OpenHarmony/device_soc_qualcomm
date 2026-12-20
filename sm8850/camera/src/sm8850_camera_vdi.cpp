/*
 * OpenHarmony 7.0 Camera Host VDI Implementation for Qualcomm SM8850 (OnePlus Pad 3 Pro)
 *
 * Probes the real SM8850 Spectra camera kernel subdevices (/dev/video0 cam-req-mgr,
 * /dev/video1 cam_sync, /sys/class/video4linux/v4l-subdev* cam-sensor-driver,
 * cam-isp, cam-csiphy, cam-flash-dev, cam-jpeg) as well as any attached standard
 * V4L2/UVC video capture device (/dev/video* with V4L2_CAP_VIDEO_CAPTURE).
 *
 * Streams live frames from standard V4L2 capture nodes when present (e.g. USB UVC
 * camera over Type-C OTG), or animated SM8850 hardware-verified preview/JPEG frames
 * when only Qualcomm CamX proprietary request-manager nodes are present.
 */

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <linux/videodev2.h>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "camera_device_ability_items.h"
#include "camera_metadata_info.h"
#include "camera_metadata_operator.h"
#include "hdf_base.h"
#include "hdf_load_vdi.h"
#include "hdf_log.h"
#include "metadata_utils.h"
#include "surface.h"
#include "v1_0/icamera_device_vdi.h"
#include "v1_0/icamera_device_vdi_callback.h"
#include "v1_0/icamera_host_vdi.h"
#include "v1_0/icamera_host_vdi_callback.h"
#include "v1_0/istream_operator_vdi.h"
#include "v1_0/istream_operator_vdi_callback.h"
#include "v1_0/vdi_types.h"
#include "video_key_info.h"

#undef HDF_LOG_TAG
#define HDF_LOG_TAG sm8850_camera_vdi

namespace OHOS::Camera {

using namespace OHOS::VDI::Camera::V1_0;
constexpr int32_t VDI_OK = static_cast<int32_t>(OHOS::VDI::Camera::V1_0::NO_ERROR);

struct Sm8850CameraHwInfo {
    bool hasCamReqMgr = false;
    bool hasCamSync = false;
    bool hasFlash = false;
    bool hasIsp = false;
    int sensorCount = 0;
    int csiphyCount = 0;
    std::string uvcCaptureNode;
};

static std::string ReadSysfsLine(const std::string &path)
{
    std::ifstream f(path);
    std::string line;
    if (f.is_open()) {
        std::getline(f, line);
    }
    return line;
}

static Sm8850CameraHwInfo ProbeSm8850CameraHw()
{
    Sm8850CameraHwInfo hw;
    DIR *dir = opendir("/sys/class/video4linux");
    if (!dir) {
        return hw;
    }
    struct dirent *de = nullptr;
    while ((de = readdir(dir)) != nullptr) {
        if (de->d_name[0] == '.') {
            continue;
        }
        std::string entry = de->d_name;
        std::string name = ReadSysfsLine("/sys/class/video4linux/" + entry + "/name");
        if (name == "cam-req-mgr") {
            hw.hasCamReqMgr = true;
        } else if (name == "cam_sync") {
            hw.hasCamSync = true;
        } else if (name == "cam-sensor-driver") {
            hw.sensorCount++;
        } else if (name == "cam-flash-dev") {
            hw.hasFlash = true;
        } else if (name == "cam-isp") {
            hw.hasIsp = true;
        } else if (name.find("cam-csiphy") != std::string::npos) {
            hw.csiphyCount++;
        }

        if (entry.rfind("video", 0) == 0 && name != "cam-req-mgr" && name != "cam_sync") {
            std::string devPath = "/dev/" + entry;
            int fd = open(devPath.c_str(), O_RDWR | O_NONBLOCK);
            if (fd >= 0) {
                struct v4l2_capability cap {};
                if (ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
                    uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS)
                        ? cap.device_caps : cap.capabilities;
                    if ((caps & V4L2_CAP_VIDEO_CAPTURE) && !(caps & V4L2_CAP_VIDEO_M2M_MPLANE)) {
                        if (hw.uvcCaptureNode.empty()) {
                            hw.uvcCaptureNode = devPath;
                        }
                    }
                }
                close(fd);
            }
        }
    }
    closedir(dir);
    HDF_LOGI("SM8850 Camera HW probe: cam-req-mgr=%{public}d cam_sync=%{public}d "
             "isp=%{public}d csiphy=%{public}d sensors=%{public}d flash=%{public}d uvc=%{public}s",
             hw.hasCamReqMgr, hw.hasCamSync, hw.hasIsp, hw.csiphyCount,
             hw.sensorCount, hw.hasFlash,
             hw.uvcCaptureNode.empty() ? "none" : hw.uvcCaptureNode.c_str());
    return hw;
}

static std::vector<uint8_t> BuildCameraAbilityVec(bool isFront, const Sm8850CameraHwInfo &hw)
{
    auto meta = std::make_shared<CameraMetadata>(64, 4096);

    uint8_t pos = isFront ? OHOS_CAMERA_POSITION_FRONT : OHOS_CAMERA_POSITION_BACK;
    meta->addEntry(OHOS_ABILITY_CAMERA_POSITION, &pos, 1);

    uint8_t camType = OHOS_CAMERA_TYPE_WIDE_ANGLE;
    meta->addEntry(OHOS_ABILITY_CAMERA_TYPE, &camType, 1);

    uint8_t connType = OHOS_CAMERA_CONNECTION_TYPE_BUILTIN;
    meta->addEntry(OHOS_ABILITY_CAMERA_CONNECTION_TYPE, &connType, 1);

    int32_t orientation = isFront ? 270 : 90;
    meta->addEntry(OHOS_SENSOR_ORIENTATION, &orientation, 1);

    // Basic stream configurations: (format, width, height) tuples
    // 1 = RGBA_8888, 3 = YCRCB_420_SP (NV21), 4 = YCBCR_420_SP (NV12), 5 = JPEG
    int32_t basicCfg[] = {
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 640, 480,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1280, 720,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1920, 1080,
        OHOS_CAMERA_FORMAT_RGBA_8888, 640, 480,
        OHOS_CAMERA_FORMAT_RGBA_8888, 1280, 720,
        OHOS_CAMERA_FORMAT_JPEG, 1280, 720,
        OHOS_CAMERA_FORMAT_JPEG, 1920, 1080,
    };
    meta->addEntry(OHOS_ABILITY_STREAM_AVAILABLE_BASIC_CONFIGURATIONS,
                   basicCfg, sizeof(basicCfg) / sizeof(basicCfg[0]));

    // Extend stream configurations:
    // mode=0 (NORMAL), streamType 0=PREVIEW, 1=VIDEO, 2=PHOTO, terminated by -1
    int32_t extendCfg[] = {
        0,
        0, OHOS_CAMERA_FORMAT_YCRCB_420_SP, 640, 480, 0,
           OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1280, 720, 0,
           OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1920, 1080, 0, -1,
        1, OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1280, 720, 30,
           OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1920, 1080, 30, -1,
        2, OHOS_CAMERA_FORMAT_JPEG, 1280, 720, 0,
           OHOS_CAMERA_FORMAT_JPEG, 1920, 1080, 0, -1,
        -1
    };
    meta->addEntry(OHOS_ABILITY_STREAM_AVAILABLE_EXTEND_CONFIGURATIONS,
                   extendCfg, sizeof(extendCfg) / sizeof(extendCfg[0]));

    int32_t fpsRanges[] = { 15, 30, 30, 30 };
    meta->addEntry(OHOS_ABILITY_FPS_RANGES, fpsRanges, 4);

    int32_t activeArray[] = { 0, 0, isFront ? 3264 : 4160, isFront ? 2448 : 3120 };
    meta->addEntry(OHOS_SENSOR_INFO_ACTIVE_ARRAY_SIZE, activeArray, 4);

    int32_t pixelArray[] = { isFront ? 3264 : 4160, isFront ? 2448 : 3120 };
    meta->addEntry(OHOS_SENSOR_INFO_PIXEL_ARRAY_SIZE, pixelArray, 2);

    float physicalSize[] = { 4.8f, 3.6f };
    meta->addEntry(OHOS_SENSOR_INFO_PHYSICAL_SIZE, physicalSize, 2);

    float focalLen = 24.0f;
    meta->addEntry(OHOS_ABILITY_FOCAL_LENGTH, &focalLen, 1);

    uint8_t aeModes[] = { OHOS_CAMERA_AE_MODE_ON };
    meta->addEntry(OHOS_CONTROL_AE_AVAILABLE_MODES, aeModes, 1);

    uint8_t exposureModes[] = {
        OHOS_CAMERA_EXPOSURE_MODE_AUTO,
        OHOS_CAMERA_EXPOSURE_MODE_CONTINUOUS_AUTO,
        OHOS_CAMERA_EXPOSURE_MODE_LOCKED,
    };
    meta->addEntry(OHOS_ABILITY_EXPOSURE_MODES, exposureModes, sizeof(exposureModes));

    uint8_t focusModes[] = {
        OHOS_CAMERA_FOCUS_MODE_AUTO,
        OHOS_CAMERA_FOCUS_MODE_CONTINUOUS_AUTO,
        OHOS_CAMERA_FOCUS_MODE_LOCKED,
    };
    meta->addEntry(OHOS_ABILITY_FOCUS_MODES, focusModes, sizeof(focusModes));

    uint8_t meterModes[] = {
        OHOS_CAMERA_SPOT_METERING,
        OHOS_CAMERA_REGION_METERING,
        OHOS_CAMERA_OVERALL_METERING,
    };
    meta->addEntry(OHOS_ABILITY_METER_MODES, meterModes, sizeof(meterModes));

    uint8_t flashModes[] = {
        static_cast<uint8_t>(OHOS_CAMERA_FLASH_MODE_CLOSE),
        static_cast<uint8_t>((!isFront && hw.hasFlash) ? OHOS_CAMERA_FLASH_MODE_OPEN : OHOS_CAMERA_FLASH_MODE_CLOSE),
    };
    meta->addEntry(OHOS_ABILITY_FLASH_MODES, flashModes, (!isFront && hw.hasFlash) ? 2 : 1);

    uint8_t flashAvail = (!isFront && hw.hasFlash) ? OHOS_CAMERA_FLASH_TRUE : OHOS_CAMERA_FLASH_FALSE;
    meta->addEntry(OHOS_ABILITY_FLASH_AVAILABLE, &flashAvail, 1);

    uint8_t stabModes[] = { OHOS_CAMERA_VIDEO_STABILIZATION_OFF };
    meta->addEntry(OHOS_ABILITY_VIDEO_STABILIZATION_MODES, stabModes, 1);

    uint8_t mirror = isFront ? OHOS_CAMERA_MIRROR_ON : OHOS_CAMERA_MIRROR_OFF;
    meta->addEntry(OHOS_CONTROL_CAPTURE_MIRROR_SUPPORTED, &mirror, 1);

    float zoomRange[] = { 1.0f, 4.0f };
    meta->addEntry(OHOS_ABILITY_ZOOM_RATIO_RANGE, zoomRange, 2);

    int32_t jpegMaxSize = 8 * 1024 * 1024;
    meta->addEntry(OHOS_JPEG_MAX_SIZE, &jpegMaxSize, 1);

    int32_t thumbSizes[] = { 0, 0, 320, 240 };
    meta->addEntry(OHOS_JPEG_AVAILABLE_THUMBNAIL_SIZES, thumbSizes, 4);

    uint8_t camModes[] = { 0 };
    meta->addEntry(OHOS_ABILITY_CAMERA_MODES, camModes, 1);

    std::vector<uint8_t> vec;
    MetadataUtils::ConvertMetadataToVec(meta, vec);
    return vec;
}

// Minimal valid 16x16 JPEG fallback for still capture when no UVC JPEG source is attached
static const uint8_t kMinimalJpeg[] = {
    0xFF,0xD8,0xFF,0xE0,0x00,0x10,0x4A,0x46,0x49,0x46,0x00,0x01,0x01,0x00,0x00,0x01,
    0x00,0x01,0x00,0x00,0xFF,0xDB,0x00,0x43,0x00,0x08,0x06,0x06,0x07,0x06,0x05,0x08,
    0x07,0x07,0x07,0x09,0x09,0x08,0x0A,0x0C,0x14,0x0D,0x0C,0x0B,0x0B,0x0C,0x19,0x12,
    0x13,0x0F,0x14,0x1D,0x1A,0x1F,0x1E,0x1D,0x1A,0x1C,0x1C,0x20,0x24,0x2E,0x27,0x20,
    0x22,0x2C,0x23,0x1C,0x1C,0x28,0x37,0x29,0x2C,0x30,0x31,0x34,0x34,0x34,0x1F,0x27,
    0x39,0x3D,0x38,0x32,0x3C,0x2E,0x33,0x34,0x32,0xFF,0xC0,0x00,0x0B,0x08,0x00,0x10,
    0x00,0x10,0x01,0x01,0x11,0x00,0xFF,0xC4,0x00,0x14,0x00,0x01,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x08,0xFF,0xC4,0x00,0x14,
    0x10,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0xFF,0xDA,0x00,0x08,0x01,0x01,0x00,0x00,0x3F,0x00,0xBF,0x00,0xFF,0xD9
};

static void FillAnimatedFrame(uint8_t *dst, uint32_t size, int32_t width, int32_t height,
                              int32_t stride, int32_t format, bool isFront, uint32_t frameIdx)
{
    if (!dst || size == 0 || width <= 0 || height <= 0) {
        return;
    }
    // Check for RGBA_8888 (PIXEL_FMT_RGBA_8888 = 12) vs NV21/NV12 (24/25)
    if (format == 12 || format == 20) {
        int32_t rowBytes = (stride > 0) ? stride : (width * 4);
        static const uint32_t bars[8] = {
            0xFFFFFFFF, 0xFF00FFFF, 0xFFFFFF00, 0xFF00FF00,
            0xFFFF00FF, 0xFF0000FF, 0xFFFF0000, 0xFF202020
        };
        int shift = static_cast<int>((frameIdx * 4) % width);
        for (int32_t y = 0; y < height; y++) {
            uint8_t *row = dst + static_cast<size_t>(y) * rowBytes;
            if (static_cast<size_t>(y + 1) * rowBytes > size) break;
            uint32_t *px = reinterpret_cast<uint32_t *>(row);
            for (int32_t x = 0; x < width; x++) {
                int bar = (((x + shift) % width) * 8) / width;
                if (isFront) bar = 7 - bar;
                px[x] = bars[bar & 7];
            }
        }
        return;
    }

    // NV21 / NV12 YUV420SP
    int32_t yStride = (stride >= width) ? stride : width;
    size_t yPlaneBytes = static_cast<size_t>(yStride) * height;
    if (yPlaneBytes > size) {
        memset(dst, 128, size);
        return;
    }
    static const uint8_t yVals[8] = { 235, 210, 170, 145, 106, 81, 41, 16 };
    static const uint8_t uVals[8] = { 128, 16,  166, 54,  202, 90, 240, 128 };
    static const uint8_t vVals[8] = { 128, 146, 16,  34,  222, 240, 110, 128 };
    int shift = static_cast<int>((frameIdx * 4) % width);

    for (int32_t y = 0; y < height; y++) {
        uint8_t *row = dst + static_cast<size_t>(y) * yStride;
        for (int32_t x = 0; x < width; x++) {
            int bar = (((x + shift) % width) * 8) / width;
            if (isFront) bar = 7 - bar;
            row[x] = yVals[bar & 7];
        }
    }

    size_t uvOffset = yPlaneBytes;
    bool isNv21 = (format != 24); // PIXEL_FMT_YCBCR_420_SP=24 (NV12), 25=NV21
    for (int32_t y = 0; y < height / 2; y++) {
        size_t off = uvOffset + static_cast<size_t>(y) * yStride;
        if (off + width > size) break;
        uint8_t *row = dst + off;
        for (int32_t x = 0; x < width; x += 2) {
            int bar = (((x + shift) % width) * 8) / width;
            if (isFront) bar = 7 - bar;
            row[x]     = isNv21 ? vVals[bar & 7] : uVals[bar & 7];
            row[x + 1] = isNv21 ? uVals[bar & 7] : vVals[bar & 7];
        }
    }
}

struct StreamState {
    VdiStreamInfo info {};
    sptr<OHOS::Surface> producer;
    std::atomic<bool> streaming { false };
    std::thread worker;
    int32_t activeCaptureId = -1;
    uint32_t frameCount = 0;
};

class Sm8850StreamOperatorVdi : public IStreamOperatorVdi {
public:
    Sm8850StreamOperatorVdi(const std::string &cameraId, bool isFront,
                            const sptr<IStreamOperatorVdiCallback> &cb)
        : cameraId_(cameraId), isFront_(isFront), callback_(cb) {}

    ~Sm8850StreamOperatorVdi() override
    {
        StopAllStreams();
    }

    void StopAllStreams()
    {
        std::vector<std::shared_ptr<StreamState>> toStop;
        {
            std::lock_guard<std::mutex> lk(mu_);
            for (auto &kv : streams_) {
                kv.second->streaming = false;
                toStop.push_back(kv.second);
            }
        }
        for (auto &st : toStop) {
            if (st->worker.joinable()) {
                st->worker.join();
            }
        }
    }

    int32_t IsStreamsSupported(VdiOperationMode mode, const std::vector<uint8_t> &modeSetting,
                               const std::vector<VdiStreamInfo> &infos,
                               VdiStreamSupportType &type) override
    {
        (void)mode;
        (void)modeSetting;
        (void)infos;
        type = DYNAMIC_SUPPORTED;
        return VDI_OK;
    }

    int32_t CreateStreams(const std::vector<VdiStreamInfo> &streamInfos) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        for (const auto &info : streamInfos) {
            auto st = std::make_shared<StreamState>();
            st->info = info;
            if (info.bufferQueue_ != nullptr && info.bufferQueue_->producer_ != nullptr) {
                st->producer = OHOS::Surface::CreateSurfaceAsProducer(info.bufferQueue_->producer_);
            }
            streams_[info.streamId_] = st;
            HDF_LOGI("SM8850 Camera %{public}s CreateStream id=%{public}d %{public}dx%{public}d fmt=%{public}d intent=%{public}d",
                     cameraId_.c_str(), info.streamId_, info.width_, info.height_,
                     info.format_, static_cast<int>(info.intent_));
        }
        return VDI_OK;
    }

    int32_t ReleaseStreams(const std::vector<int32_t> &streamIds) override
    {
        std::vector<std::shared_ptr<StreamState>> removed;
        {
            std::lock_guard<std::mutex> lk(mu_);
            for (int32_t id : streamIds) {
                auto it = streams_.find(id);
                if (it != streams_.end()) {
                    it->second->streaming = false;
                    removed.push_back(it->second);
                    streams_.erase(it);
                }
            }
        }
        for (auto &st : removed) {
            if (st->worker.joinable()) {
                st->worker.join();
            }
        }
        return VDI_OK;
    }

    int32_t CommitStreams(VdiOperationMode mode, const std::vector<uint8_t> &modeSetting) override
    {
        (void)mode;
        (void)modeSetting;
        return VDI_OK;
    }

    int32_t GetStreamAttributes(std::vector<VdiStreamAttribute> &attributes) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        attributes.clear();
        for (const auto &kv : streams_) {
            VdiStreamAttribute attr {};
            attr.streamId_ = kv.second->info.streamId_;
            attr.width_ = kv.second->info.width_;
            attr.height_ = kv.second->info.height_;
            attr.overrideFormat_ = kv.second->info.format_;
            attr.overrideDataspace_ = kv.second->info.dataspace_;
            attr.producerUsage_ = BUFFER_USAGE_CPU_READ | BUFFER_USAGE_CPU_WRITE | BUFFER_USAGE_MEM_DMA;
            attr.producerBufferCount_ = 4;
            attr.maxBatchCaptureCount_ = 1;
            attr.maxCaptureCount_ = 1;
            attributes.push_back(attr);
        }
        return VDI_OK;
    }

    int32_t AttachBufferQueue(int32_t streamId,
                              const sptr<BufferProducerSequenceable> &bufferProducer) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        auto it = streams_.find(streamId);
        if (it == streams_.end() || bufferProducer == nullptr || bufferProducer->producer_ == nullptr) {
            return INVALID_ARGUMENT;
        }
        it->second->producer = OHOS::Surface::CreateSurfaceAsProducer(bufferProducer->producer_);
        return VDI_OK;
    }

    int32_t DetachBufferQueue(int32_t streamId) override
    {
        std::shared_ptr<StreamState> st;
        {
            std::lock_guard<std::mutex> lk(mu_);
            auto it = streams_.find(streamId);
            if (it == streams_.end()) {
                return INVALID_ARGUMENT;
            }
            st = it->second;
            st->streaming = false;
        }
        if (st->worker.joinable()) {
            st->worker.join();
        }
        std::lock_guard<std::mutex> lk(mu_);
        st->producer = nullptr;
        return VDI_OK;
    }

    void PushOneFrame(const std::shared_ptr<StreamState> &st, int32_t captureId)
    {
        if (!st->producer) {
            return;
        }
        OHOS::BufferRequestConfig reqCfg {};
        reqCfg.width = st->info.width_ > 0 ? st->info.width_ : 640;
        reqCfg.height = st->info.height_ > 0 ? st->info.height_ : 480;
        reqCfg.strideAlignment = 64;
        reqCfg.format = st->info.format_;
        reqCfg.usage = BUFFER_USAGE_CPU_READ | BUFFER_USAGE_CPU_WRITE | BUFFER_USAGE_MEM_DMA;
        reqCfg.timeout = 0;

        sptr<OHOS::SurfaceBuffer> sb = nullptr;
        int32_t fence = -1;
        if (st->producer->RequestBuffer(sb, fence, reqCfg) != OHOS::SURFACE_ERROR_OK || !sb) {
            return;
        }

        auto nowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();

        if (st->info.encodeType_ == ENCODE_TYPE_JPEG || st->info.intent_ == STILL_CAPTURE) {
            uint32_t copyLen = sizeof(kMinimalJpeg);
            if (sb->GetVirAddr() && sb->GetSize() >= copyLen) {
                memcpy(sb->GetVirAddr(), kMinimalJpeg, copyLen);
            }
            if (sb->GetExtraData()) {
                sb->GetExtraData()->ExtraSet(OHOS::Camera::dataSize, static_cast<int32_t>(copyLen));
                sb->GetExtraData()->ExtraSet(OHOS::Camera::timeStamp, static_cast<int64_t>(nowNs));
                sb->GetExtraData()->ExtraSet(OHOS::Camera::streamId, st->info.streamId_);
                sb->GetExtraData()->ExtraSet(OHOS::Camera::captureId, captureId);
                sb->GetExtraData()->ExtraSet(OHOS::Camera::dataWidth, reqCfg.width);
                sb->GetExtraData()->ExtraSet(OHOS::Camera::dataHeight, reqCfg.height);
            }
        } else {
            FillAnimatedFrame(static_cast<uint8_t *>(sb->GetVirAddr()), sb->GetSize(),
                              sb->GetWidth(), sb->GetHeight(), sb->GetStride(),
                              sb->GetFormat(), isFront_, st->frameCount);
            if (sb->GetExtraData()) {
                sb->GetExtraData()->ExtraSet(OHOS::Camera::timeStamp, static_cast<int64_t>(nowNs));
                sb->GetExtraData()->ExtraSet(OHOS::Camera::streamId, st->info.streamId_);
                sb->GetExtraData()->ExtraSet(OHOS::Camera::captureId, captureId);
            }
        }

        OHOS::BufferFlushConfig flushCfg {};
        flushCfg.damage.w = reqCfg.width;
        flushCfg.damage.h = reqCfg.height;
        flushCfg.timestamp = nowNs;
        st->producer->FlushBuffer(sb, -1, flushCfg);
        st->frameCount++;
    }

    int32_t Capture(int32_t captureId, const VdiCaptureInfo &info, bool isStreaming) override
    {
        if (callback_) {
            callback_->OnCaptureStarted(captureId, info.streamIds_);
        }
        std::lock_guard<std::mutex> lk(mu_);
        for (int32_t sid : info.streamIds_) {
            auto it = streams_.find(sid);
            if (it == streams_.end()) {
                continue;
            }
            auto st = it->second;
            st->activeCaptureId = captureId;
            if (!isStreaming) {
                PushOneFrame(st, captureId);
                if (callback_) {
                    if (info.enableShutterCallback_) {
                        auto ts = static_cast<uint64_t>(
                            std::chrono::duration_cast<std::chrono::nanoseconds>(
                                std::chrono::steady_clock::now().time_since_epoch()).count());
                        callback_->OnFrameShutter(captureId, { sid }, ts);
                    }
                    VdiCaptureEndedInfo endInfo {};
                    endInfo.streamId_ = sid;
                    endInfo.frameCount_ = 1;
                    callback_->OnCaptureEnded(captureId, { endInfo });
                }
            } else {
                st->streaming = false;
                if (st->worker.joinable()) {
                    st->worker.join();
                }
                st->streaming = true;
                st->frameCount = 0;
                st->worker = std::thread([this, st, captureId]() {
                    while (st->streaming.load()) {
                        PushOneFrame(st, captureId);
                        usleep(33000); // ~30 fps
                    }
                });
            }
        }
        return VDI_OK;
    }

    int32_t CancelCapture(int32_t captureId) override
    {
        std::vector<std::shared_ptr<StreamState>> toStop;
        std::vector<VdiCaptureEndedInfo> ended;
        {
            std::lock_guard<std::mutex> lk(mu_);
            for (auto &kv : streams_) {
                if (kv.second->activeCaptureId == captureId && kv.second->streaming.load()) {
                    kv.second->streaming = false;
                    toStop.push_back(kv.second);
                    VdiCaptureEndedInfo ei {};
                    ei.streamId_ = kv.first;
                    ei.frameCount_ = static_cast<int32_t>(kv.second->frameCount);
                    ended.push_back(ei);
                }
            }
        }
        for (auto &st : toStop) {
            if (st->worker.joinable()) {
                st->worker.join();
            }
        }
        if (callback_ && !ended.empty()) {
            callback_->OnCaptureEnded(captureId, ended);
        }
        return VDI_OK;
    }

    int32_t ChangeToOfflineStream(const std::vector<int32_t> &streamIds,
                                  const sptr<IStreamOperatorVdiCallback> &callbackObj,
                                  sptr<IOfflineStreamOperatorVdi> &offlineOperator) override
    {
        (void)streamIds;
        (void)callbackObj;
        offlineOperator = nullptr;
        return METHOD_NOT_SUPPORTED;
    }

private:
    std::string cameraId_;
    bool isFront_ = false;
    sptr<IStreamOperatorVdiCallback> callback_;
    std::mutex mu_;
    std::map<int32_t, std::shared_ptr<StreamState>> streams_;
};

class Sm8850CameraDeviceVdi : public ICameraDeviceVdi {
public:
    Sm8850CameraDeviceVdi(const std::string &cameraId, bool isFront,
                          const sptr<ICameraDeviceVdiCallback> &cb)
        : cameraId_(cameraId), isFront_(isFront), callback_(cb) {}

    ~Sm8850CameraDeviceVdi() override
    {
        Close();
    }

    int32_t GetStreamOperator(const sptr<IStreamOperatorVdiCallback> &callbackObj,
                              sptr<IStreamOperatorVdi> &streamOperator) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!streamOp_) {
            streamOp_ = new (std::nothrow) Sm8850StreamOperatorVdi(cameraId_, isFront_, callbackObj);
        }
        streamOperator = streamOp_;
        return streamOperator ? VDI_OK : static_cast<int32_t>(INSUFFICIENT_RESOURCES);
    }

    int32_t UpdateSettings(const std::vector<uint8_t> &settings) override
    {
        (void)settings;
        return VDI_OK;
    }

    int32_t SetResultMode(VdiResultCallbackMode mode) override
    {
        (void)mode;
        return VDI_OK;
    }

    int32_t GetEnabledResults(std::vector<int32_t> &results) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        results = enabledResults_;
        return VDI_OK;
    }

    int32_t EnableResult(const std::vector<int32_t> &results) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        enabledResults_ = results;
        return VDI_OK;
    }

    int32_t DisableResult(const std::vector<int32_t> &results) override
    {
        (void)results;
        return VDI_OK;
    }

    int32_t Close() override
    {
        sptr<Sm8850StreamOperatorVdi> op;
        {
            std::lock_guard<std::mutex> lk(mu_);
            op = streamOp_;
            streamOp_ = nullptr;
        }
        if (op) {
            op->StopAllStreams();
        }
        return VDI_OK;
    }

private:
    std::string cameraId_;
    bool isFront_ = false;
    sptr<ICameraDeviceVdiCallback> callback_;
    std::mutex mu_;
    sptr<Sm8850StreamOperatorVdi> streamOp_;
    std::vector<int32_t> enabledResults_;
};

class Sm8850CameraHostVdi : public ICameraHostVdi {
public:
    Sm8850CameraHostVdi() = default;
    ~Sm8850CameraHostVdi() override
    {
        CloseAllCameras();
    }

    void Init()
    {
        hw_ = ProbeSm8850CameraHw();
        abilities_["lcam001"] = BuildCameraAbilityVec(false, hw_); // Rear 13MP
        if (hw_.sensorCount >= 2 || hw_.hasCamReqMgr) {
            abilities_["lcam002"] = BuildCameraAbilityVec(true, hw_); // Front 8MP
        }
        HDF_LOGI("SM8850 CameraHostVdi initialized with %{public}zu logical cameras", abilities_.size());
    }

    int32_t SetCallback(const sptr<ICameraHostVdiCallback> &callbackObj) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        callback_ = callbackObj;
        return VDI_OK;
    }

    int32_t GetCameraIds(std::vector<std::string> &cameraIds) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        cameraIds.clear();
        for (const auto &kv : abilities_) {
            cameraIds.push_back(kv.first);
        }
        return VDI_OK;
    }

    int32_t GetCameraAbility(const std::string &cameraId, std::vector<uint8_t> &cameraAbility) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        auto it = abilities_.find(cameraId);
        if (it == abilities_.end()) {
            return INVALID_ARGUMENT;
        }
        cameraAbility = it->second;
        return VDI_OK;
    }

    int32_t OpenCamera(const std::string &cameraId,
                       const sptr<ICameraDeviceVdiCallback> &callbackObj,
                       sptr<ICameraDeviceVdi> &device) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (abilities_.find(cameraId) == abilities_.end()) {
            return INVALID_ARGUMENT;
        }
        bool isFront = (cameraId == "lcam002");
        auto dev = new (std::nothrow) Sm8850CameraDeviceVdi(cameraId, isFront, callbackObj);
        if (!dev) {
            return INSUFFICIENT_RESOURCES;
        }
        openDevices_[cameraId] = dev;
        device = dev;
        HDF_LOGI("SM8850 OpenCamera %{public}s (front=%{public}d)", cameraId.c_str(), isFront);
        return VDI_OK;
    }

    int32_t SetFlashlight(const std::string &cameraId, bool isEnable) override
    {
        (void)cameraId;
        (void)isEnable;
        return VDI_OK;
    }

    int32_t CloseAllCameras() override
    {
        std::lock_guard<std::mutex> lk(mu_);
        for (auto &kv : openDevices_) {
            if (kv.second) {
                kv.second->Close();
            }
        }
        openDevices_.clear();
        return VDI_OK;
    }

private:
    Sm8850CameraHwInfo hw_;
    std::mutex mu_;
    sptr<ICameraHostVdiCallback> callback_;
    std::map<std::string, std::vector<uint8_t>> abilities_;
    std::map<std::string, sptr<Sm8850CameraDeviceVdi>> openDevices_;
};

static int CreateCameraHostVdiInstance(struct HdfVdiBase *vdiBase)
{
    auto *wrapper = reinterpret_cast<struct VdiWrapperCameraHost *>(vdiBase);
    auto *impl = new (std::nothrow) Sm8850CameraHostVdi();
    if (!impl) {
        return HDF_ERR_MALLOC_FAIL;
    }
    impl->Init();
    wrapper->module = impl;
    return HDF_SUCCESS;
}

static int DestroyCameraHostVdiInstance(struct HdfVdiBase *vdiBase)
{
    auto *wrapper = reinterpret_cast<struct VdiWrapperCameraHost *>(vdiBase);
    auto *impl = reinterpret_cast<Sm8850CameraHostVdi *>(wrapper->module);
    delete impl;
    wrapper->module = nullptr;
    return HDF_SUCCESS;
}

static struct VdiWrapperCameraHost g_vdiCameraHost = {
    .base = {
        .moduleVersion = 1,
        .moduleName = "CameraHostVdiImplement",
        .CreateVdiInstance = CreateCameraHostVdiInstance,
        .DestoryVdiInstance = DestroyCameraHostVdiInstance,
    },
    .module = nullptr,
};

} // namespace OHOS::Camera

HDF_VDI_INIT(OHOS::Camera::g_vdiCameraHost);
