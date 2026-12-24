/*
 * OpenHarmony 7.0 Sensor VDI Implementation for Qualcomm SM8850 (ADSP SEE / QRTR)
 * Target: OnePlus Pad 3 Pro (OPD2513 / SM8850P)
 *
 * Talks directly to Qualcomm Sensing Hub (SNS_CLIENT_SVC, QRTR service 400)
 * over AF_QIPCRTR using QMI + Protobuf (sns_client / sns_suid / sns_std_sensor).
 */

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <map>
#include <mutex>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <vector>

#include <linux/qrtr.h>

#include "hdf_base.h"
#include "hdf_load_vdi.h"
#include "hdf_log.h"
#include "isensor_callback_vdi.h"
#include "isensor_interface_vdi.h"
#include "sensor_type.h"

#define HDF_LOG_TAG sm8850_sensor_vdi

namespace OHOS {
namespace HDI {
namespace Sensor {
namespace V1_1 {

namespace {

constexpr uint32_t SNS_CLIENT_SVC_ID = 400;
constexpr uint16_t QMI_SNS_CLIENT_REQ_V01 = 0x0020;
constexpr uint16_t QMI_SNS_CLIENT_REPORT_IND_V01 = 0x0021;

constexpr uint64_t SUID_LOOKUP_LO = 0xababababababababULL;
constexpr uint64_t SUID_LOOKUP_HI = 0xababababababababULL;

constexpr uint32_t SNS_CLIENT_MSGID_DISABLE_REQ = 10;
constexpr uint32_t SNS_SUID_MSGID_SUID_REQ = 512;
constexpr uint32_t SNS_STD_SENSOR_MSGID_CONFIG = 513;
constexpr uint32_t SNS_STD_SENSOR_MSGID_ON_CHANGE_CONFIG = 514;
constexpr uint32_t SNS_STD_SENSOR_MSGID_EVENT = 1025;
constexpr uint32_t SNS_PROXIMITY_MSGID_EVENT = 769;
constexpr uint32_t SNS_HALL_MSGID_EVENT = 770;

enum class EventKind {
    VEC3,        // 3 floats (accel, gyro, mag)
    GRAVITY3,    // first 3 floats of 6-float gravity event
    LINACCEL3,   // floats [3..5] of 6-float gravity event
    QUAT4,       // 4 floats (rotv, game_rv, geomag_rv)
    LIGHT1,      // first float (lux) of ambient_light event
    PROX1,       // proximity near/far -> 0.0f / 5.0f
    HALL1,       // hall open/close -> 0.0f / 1.0f
};

struct SensorDesc {
    int32_t typeId;
    const char *name;
    const char *vendor;
    const char *qshDataType;
    float maxRange;
    float accuracy;
    float power;
    int64_t minDelayNs;
    int64_t maxDelayNs;
    bool onChange;
    EventKind kind;
    bool rotateLandscape; // portrait-native -> landscape (+90 deg: x'=-y, y'=x)
};

// Verified physical + ADSP fusion sensors on OnePlus Pad 3 Pro (SM8850P)
// Note: OH7 screen_sensor_connector.cpp maps raw BMI3x0 axes directly
// (landscape upright: raw_x≈+9.8, raw_y≈0 -> degree=270 -> Rotation 0°).
// Keeping rotateLandscape=false aligns all 4 orientations (0/90/180/270).
const SensorDesc g_sensorTable[] = {
    {
        SENSOR_TYPE_ACCELEROMETER, "BMI3x0 Accelerometer", "Bosch", "accel",
        156.9064f, 0.004788f, 0.25f, 2500000LL, 200000000LL, false, EventKind::VEC3, false
    },
    {
        SENSOR_TYPE_GYROSCOPE, "BMI3x0 Gyroscope", "Bosch", "gyro",
        34.9066f, 0.001065f, 0.70f, 2500000LL, 200000000LL, false, EventKind::VEC3, false
    },
    {
        SENSOR_TYPE_MAGNETIC_FIELD, "AK09919 Magnetometer", "AKM", "mag",
        4912.0f, 0.15f, 1.10f, 10000000LL, 200000000LL, false, EventKind::VEC3, false
    },
    {
        SENSOR_TYPE_AMBIENT_LIGHT, "STK36C01 Ambient Light", "Sensortek", "ambient_light",
        65535.0f, 0.1f, 0.15f, 0LL, 0LL, true, EventKind::LIGHT1, false
    },
    {
        SENSOR_TYPE_PROXIMITY, "STK36C01 Proximity", "Sensortek", "proximity",
        5.0f, 1.0f, 0.20f, 0LL, 0LL, true, EventKind::PROX1, false
    },
    {
        SENSOR_TYPE_HALL, "BU52053NVX Hall", "ROHM", "hall",
        1.0f, 1.0f, 0.05f, 0LL, 0LL, true, EventKind::HALL1, false
    },
    {
        SENSOR_TYPE_GRAVITY, "QTI ADSP Gravity", "Qualcomm", "gravity",
        19.6133f, 0.01f, 0.30f, 5000000LL, 200000000LL, false, EventKind::GRAVITY3, false
    },
    {
        SENSOR_TYPE_LINEAR_ACCELERATION, "QTI ADSP Linear Acceleration", "Qualcomm", "gravity",
        156.9064f, 0.01f, 0.30f, 5000000LL, 200000000LL, false, EventKind::LINACCEL3, false
    },
    {
        SENSOR_TYPE_ROTATION_VECTOR, "QTI ADSP Rotation Vector", "Qualcomm", "rotv",
        1.0f, 0.001f, 0.50f, 5000000LL, 200000000LL, false, EventKind::QUAT4, false
    },
    {
        SENSOR_TYPE_GAME_ROTATION_VECTOR, "QTI ADSP Game Rotation Vector", "Qualcomm", "game_rv",
        1.0f, 0.001f, 0.40f, 5000000LL, 200000000LL, false, EventKind::QUAT4, false
    },
    {
        SENSOR_TYPE_GEOMAGNETIC_ROTATION_VECTOR, "QTI ADSP Geomagnetic RV", "Qualcomm", "geomag_rv",
        1.0f, 0.001f, 0.40f, 10000000LL, 200000000LL, false, EventKind::QUAT4, false
    },
};

const SensorDesc *FindDesc(int32_t sensorId)
{
    for (const auto &d : g_sensorTable) {
        if (d.typeId == sensorId) {
            return &d;
        }
    }
    return nullptr;
}

int64_t GetBoottimeNs()
{
    struct timespec ts {};
    clock_gettime(CLOCK_BOOTTIME, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

size_t PbEncodeVarint(uint8_t *p, uint64_t v)
{
    size_t n = 0;
    do {
        p[n] = static_cast<uint8_t>((v & 0x7fU) | (v > 0x7fU ? 0x80U : 0U));
        v >>= 7;
        n++;
    } while (v != 0);
    return n;
}

uint64_t PbDecodeVarint(const uint8_t *b, size_t len, size_t &pos)
{
    uint64_t v = 0;
    int shift = 0;
    while (pos < len) {
        uint8_t c = b[pos++];
        v |= static_cast<uint64_t>(c & 0x7fU) << shift;
        if ((c & 0x80U) == 0) {
            break;
        }
        shift += 7;
        if (shift >= 64) {
            break;
        }
    }
    return v;
}

void PbSkipField(const uint8_t *b, size_t len, size_t &pos, int wt)
{
    if (wt == 0) {
        (void)PbDecodeVarint(b, len, pos);
    } else if (wt == 1) {
        pos = (pos + 8 <= len) ? pos + 8 : len;
    } else if (wt == 2) {
        uint64_t l = PbDecodeVarint(b, len, pos);
        pos = (pos + l <= len) ? pos + static_cast<size_t>(l) : len;
    } else if (wt == 5) {
        pos = (pos + 4 <= len) ? pos + 4 : len;
    } else {
        pos = len;
    }
}

bool QrtrLookupService(int fd, uint32_t svc, uint32_t &outNode, uint32_t &outPort)
{
    struct qrtr_ctrl_pkt pkt {};
    pkt.cmd = QRTR_TYPE_NEW_LOOKUP;
    pkt.server.service = svc;

    struct sockaddr_qrtr sq {};
    socklen_t sl = sizeof(sq);
    if (getsockname(fd, reinterpret_cast<struct sockaddr *>(&sq), &sl) < 0) {
        sq.sq_family = AF_QIPCRTR;
        sq.sq_node = 1;
    }
    sq.sq_port = QRTR_PORT_CTRL;

    if (sendto(fd, &pkt, sizeof(pkt), 0, reinterpret_cast<struct sockaddr *>(&sq), sizeof(sq)) < 0) {
        return false;
    }

    struct pollfd pfd { fd, POLLIN, 0 };
    bool found = false;
    while (poll(&pfd, 1, 500) > 0) {
        struct qrtr_ctrl_pkt rp {};
        struct sockaddr_qrtr src {};
        socklen_t slen = sizeof(src);
        ssize_t n = recvfrom(fd, &rp, sizeof(rp), 0, reinterpret_cast<struct sockaddr *>(&src), &slen);
        if (n < 20) {
            continue;
        }
        if (rp.cmd == QRTR_TYPE_NEW_SERVER) {
            if (rp.server.service == 0 && rp.server.node == 0 && rp.server.port == 0) {
                break;
            }
            if (rp.server.service == svc && (rp.server.node != 0 || rp.server.port != 0)) {
                outNode = rp.server.node;
                outPort = rp.server.port;
                found = true;
            }
        }
    }
    return found;
}

bool SendQmiSnsReq(int fd, const struct sockaddr_qrtr &dst, uint16_t txn,
                   uint64_t suidLo, uint64_t suidHi, uint32_t msgId,
                   const uint8_t *payload, size_t plen, bool wakeup = false)
{
    uint8_t suidBuf[24];
    size_t sl = 0;
    suidBuf[sl++] = (1U << 3) | 1U;
    std::memcpy(suidBuf + sl, &suidLo, 8);
    sl += 8;
    suidBuf[sl++] = (2U << 3) | 1U;
    std::memcpy(suidBuf + sl, &suidHi, 8);
    sl += 8;

    // susp_config { client_proc_type = APSS (1), delivery_type = WAKEUP (0) | NO_WAKEUP (1) }
    // Only true wakeup sensors (e.g. magnetic cover HALL) should request SNS_CLIENT_DELIVERY_WAKEUP;
    // continuous non-wakeup sensors (accel/gyro/mag/light/fusion) must use NO_WAKEUP so ADSP SEE
    // stops firing smp2p_sleepstate wakeup interrupts that abort Linux S3 deep sleep.
    const uint8_t sc[4] = { 0x08, 0x01, 0x10, static_cast<uint8_t>(wakeup ? 0x00 : 0x01) };

    uint8_t stdReq[160];
    size_t rl = 0;
    if (payload != nullptr && plen > 0 && plen < 140) {
        stdReq[rl++] = (2U << 3) | 2U;
        rl += PbEncodeVarint(stdReq + rl, plen);
        std::memcpy(stdReq + rl, payload, plen);
        rl += plen;
    }

    uint8_t pb[256];
    size_t n = 0;
    pb[n++] = (1U << 3) | 2U;
    n += PbEncodeVarint(pb + n, sl);
    std::memcpy(pb + n, suidBuf, sl);
    n += sl;

    pb[n++] = (2U << 3) | 5U;
    std::memcpy(pb + n, &msgId, 4);
    n += 4;

    pb[n++] = (3U << 3) | 2U;
    n += PbEncodeVarint(pb + n, sizeof(sc));
    std::memcpy(pb + n, sc, sizeof(sc));
    n += sizeof(sc);

    pb[n++] = (4U << 3) | 2U;
    n += PbEncodeVarint(pb + n, rl);
    std::memcpy(pb + n, stdReq, rl);
    n += rl;

    uint8_t qmi[512];
    size_t q = 0;
    qmi[q++] = 0x00; // QMI_REQUEST
    std::memcpy(qmi + q, &txn, 2);
    q += 2;
    uint16_t qmid = QMI_SNS_CLIENT_REQ_V01;
    std::memcpy(qmi + q, &qmid, 2);
    q += 2;
    uint16_t tlvTotal = static_cast<uint16_t>(3 + 2 + n);
    std::memcpy(qmi + q, &tlvTotal, 2);
    q += 2;

    qmi[q++] = 0x01; // TLV payload
    uint16_t tlvLen = static_cast<uint16_t>(2 + n);
    std::memcpy(qmi + q, &tlvLen, 2);
    q += 2;
    uint16_t arrLen = static_cast<uint16_t>(n);
    std::memcpy(qmi + q, &arrLen, 2);
    q += 2;
    std::memcpy(qmi + q, pb, n);
    q += n;

    return sendto(fd, qmi, q, 0, reinterpret_cast<const struct sockaddr *>(&dst), sizeof(dst)) >= 0;
}

bool QuerySuid(int fd, const struct sockaddr_qrtr &dst, const char *dataType,
               uint64_t &outLo, uint64_t &outHi)
{
    uint8_t inner[96];
    size_t il = 0;
    size_t dl = std::strlen(dataType);
    if (dl > 64) {
        return false;
    }
    inner[il++] = (1U << 3) | 2U;
    il += PbEncodeVarint(inner + il, dl);
    std::memcpy(inner + il, dataType, dl);
    il += dl;
    // default_only = true (field 3 = 1)
    inner[il++] = (3U << 3) | 0U;
    inner[il++] = 1;

    if (!SendQmiSnsReq(fd, dst, 1, SUID_LOOKUP_LO, SUID_LOOKUP_HI, SNS_SUID_MSGID_SUID_REQ, inner, il)) {
        return false;
    }

    struct pollfd pfd { fd, POLLIN, 0 };
    for (int tries = 0; tries < 8 && poll(&pfd, 1, 300) > 0; tries++) {
        uint8_t rx[2048];
        ssize_t r = recv(fd, rx, sizeof(rx), 0);
        if (r < 7) {
            continue;
        }
        uint16_t rmid = static_cast<uint16_t>(rx[3] | (rx[4] << 8));
        if (rx[0] != 4 || rmid != QMI_SNS_CLIENT_REPORT_IND_V01) {
            continue;
        }
        // Locate sns_suid_event suid field: 0x12 0x12 0x09 <8B lo> 0x11 <8B hi>
        for (ssize_t i = 7; i + 20 <= r; i++) {
            if (rx[i] == 0x12 && rx[i + 1] == 0x12 && rx[i + 2] == 0x09 && rx[i + 11] == 0x11) {
                std::memcpy(&outLo, rx + i + 3, 8);
                std::memcpy(&outHi, rx + i + 12, 8);
                return true;
            }
        }
        // Received an IND with 0 SUIDs
        return false;
    }
    return false;
}

struct ActiveStream {
    int fd = -1;
    struct sockaddr_qrtr dst {};
    uint64_t suidLo = 0;
    uint64_t suidHi = 0;
    uint16_t txn = 2;
    float sampleRateHz = 50.0f;
    int32_t mode = SENSOR_MODE_REALTIME;
    bool running = false;
    std::thread worker;
};

} // namespace

class Sm8850SensorVdi : public ISensorInterfaceVdi {
public:
    Sm8850SensorVdi() = default;
    ~Sm8850SensorVdi() override
    {
        std::vector<int32_t> ids;
        {
            std::lock_guard<std::mutex> lk(mutex_);
            for (const auto &kv : streams_) {
                ids.push_back(kv.first);
            }
        }
        for (int32_t id : ids) {
            Disable(id);
        }
    }

    int32_t Init() override
    {
        HDF_LOGI("%{public}s: SM8850 ADSP SEE Sensor VDI initialized (%{public}zu sensors)",
                 __func__, sizeof(g_sensorTable) / sizeof(g_sensorTable[0]));
        return HDF_SUCCESS;
    }

    int32_t GetAllSensorInfo(std::vector<HdfSensorInformationVdi> &info) override
    {
        info.clear();
        for (const auto &d : g_sensorTable) {
            HdfSensorInformationVdi item {};
            item.sensorName = d.name;
            item.vendorName = d.vendor;
            item.firmwareVersion = "1.0.0";
            item.hardwareVersion = "SM8850-ADSP";
            item.sensorTypeId = d.typeId;
            item.sensorId = d.typeId;
            item.sensorHandle.deviceId = DEFAULT_DEVICE_ID;
            item.sensorHandle.sensorType = d.typeId;
            item.sensorHandle.sensorId = DEFAULT_SENSOR_ID;
            item.sensorHandle.location = DEFAULT_LOCATION;
            item.maxRange = d.maxRange;
            item.accuracy = d.accuracy;
            item.power = d.power;
            item.minDelay = d.minDelayNs;
            item.maxDelay = d.maxDelayNs;
            item.fifoMaxEventCount = 64;
            item.reserved = 0;
            info.push_back(std::move(item));
        }
        HDF_LOGI("%{public}s: reported %{public}zu sensors", __func__, info.size());
        return HDF_SUCCESS;
    }

    int32_t GetDeviceSensorInfo(int32_t deviceId, std::vector<HdfSensorInformationVdi> &info) override
    {
        (void)deviceId;
        return GetAllSensorInfo(info);
    }

    int32_t GetSdcSensorInfo(std::vector<SdcSensorInfoVdi> &sdcSensorInfo) override
    {
        sdcSensorInfo.clear();
        return HDF_SUCCESS;
    }

    int32_t SetBatch(int32_t sensorId, int64_t samplingInterval, int64_t reportInterval) override
    {
        (void)reportInterval;
        const SensorDesc *desc = FindDesc(sensorId);
        if (desc == nullptr) {
            return HDF_ERR_INVALID_PARAM;
        }
        float hz = 50.0f;
        if (samplingInterval > 0) {
            hz = static_cast<float>(1e9 / static_cast<double>(samplingInterval));
            if (hz < 5.0f) {
                hz = 5.0f;
            }
            if (hz > 200.0f) {
                hz = 200.0f;
            }
        }
        std::lock_guard<std::mutex> lk(mutex_);
        configuredRateHz_[sensorId] = hz;
        auto it = streams_.find(sensorId);
        if (it != streams_.end() && it->second != nullptr && it->second->running && !desc->onChange) {
            it->second->sampleRateHz = hz;
            SendRateConfig(*it->second, *desc);
        }
        return HDF_SUCCESS;
    }

    int32_t SetBatch(SensorHandle sensorHandle, int64_t samplingInterval, int64_t reportInterval) override
    {
        return SetBatch(sensorHandle.sensorType, samplingInterval, reportInterval);
    }

    int32_t SetSaBatch(int32_t sensorId, int64_t samplingInterval, int64_t reportInterval) override
    {
        return SetBatch(sensorId, samplingInterval, reportInterval);
    }

    int32_t SetSaBatch(SensorHandle sensorHandle, int64_t samplingInterval, int64_t reportInterval) override
    {
        return SetBatch(sensorHandle.sensorType, samplingInterval, reportInterval);
    }

    int32_t SetMode(int32_t sensorId, int32_t mode) override
    {
        (void)sensorId;
        (void)mode;
        return HDF_SUCCESS;
    }

    int32_t SetMode(SensorHandle sensorHandle, int32_t mode) override
    {
        return SetMode(sensorHandle.sensorType, mode);
    }

    int32_t SetOption(int32_t sensorId, uint32_t option) override
    {
        (void)sensorId;
        (void)option;
        return HDF_SUCCESS;
    }

    int32_t SetOption(SensorHandle sensorHandle, uint32_t option) override
    {
        return SetOption(sensorHandle.sensorType, option);
    }

    int32_t Register(int32_t groupId, const sptr<ISensorCallbackVdi> &callbackObj) override
    {
        if (callbackObj == nullptr) {
            return HDF_ERR_INVALID_PARAM;
        }
        std::lock_guard<std::mutex> lk(cbMutex_);
        callbacks_[groupId] = callbackObj;
        HDF_LOGI("%{public}s: registered callback for groupId=%{public}d", __func__, groupId);
        return HDF_SUCCESS;
    }

    int32_t Unregister(int32_t groupId, const sptr<ISensorCallbackVdi> &callbackObj) override
    {
        (void)callbackObj;
        std::lock_guard<std::mutex> lk(cbMutex_);
        callbacks_.erase(groupId);
        return HDF_SUCCESS;
    }

    int32_t Enable(int32_t sensorId) override
    {
        const SensorDesc *desc = FindDesc(sensorId);
        if (desc == nullptr) {
            HDF_LOGE("%{public}s: unknown sensorId=%{public}d", __func__, sensorId);
            return HDF_ERR_INVALID_PARAM;
        }

        std::lock_guard<std::mutex> lk(mutex_);
        if (streams_.find(sensorId) != streams_.end()) {
            return HDF_SUCCESS;
        }

        int fd = socket(AF_QIPCRTR, SOCK_DGRAM | SOCK_CLOEXEC, 0);
        if (fd < 0) {
            HDF_LOGE("%{public}s: socket(AF_QIPCRTR) failed: errno=%{public}d", __func__, errno);
            return HDF_FAILURE;
        }

        uint32_t node = 0;
        uint32_t port = 0;
        if (!QrtrLookupService(fd, SNS_CLIENT_SVC_ID, node, port)) {
            HDF_LOGE("%{public}s: QRTR lookup for SNS_CLIENT_SVC (400) failed", __func__);
            close(fd);
            return HDF_FAILURE;
        }

        auto st = std::make_unique<ActiveStream>();
        st->fd = fd;
        st->dst.sq_family = AF_QIPCRTR;
        st->dst.sq_node = node;
        st->dst.sq_port = port;
        st->mode = desc->onChange ? SENSOR_MODE_ON_CHANGE : SENSOR_MODE_REALTIME;

        auto rit = configuredRateHz_.find(sensorId);
        st->sampleRateHz = (rit != configuredRateHz_.end()) ? rit->second : 50.0f;

        bool suidOk = false;
        for (int attempt = 0; attempt < 3; attempt++) {
            if (QuerySuid(st->fd, st->dst, desc->qshDataType, st->suidLo, st->suidHi)) {
                suidOk = true;
                break;
            }
            usleep(100000);
        }
        if (!suidOk) {
            HDF_LOGE("%{public}s: SUID not found for %{public}s (sensorId=%{public}d)",
                     __func__, desc->qshDataType, sensorId);
            close(st->fd);
            return HDF_FAILURE;
        }

        if (!SendRateConfig(*st, *desc)) {
            HDF_LOGE("%{public}s: failed to send config for %{public}s", __func__, desc->qshDataType);
            close(st->fd);
            return HDF_FAILURE;
        }

        st->running = true;
        ActiveStream *raw = st.get();
        st->worker = std::thread([this, raw, desc]() {
            StreamLoop(raw, *desc);
        });
        streams_[sensorId] = std::move(st);
        HDF_LOGI("%{public}s: enabled sensorId=%{public}d (%{public}s @ %.1fHz)",
                 __func__, sensorId, desc->qshDataType, raw->sampleRateHz);
        return HDF_SUCCESS;
    }

    int32_t Enable(SensorHandle sensorHandle) override
    {
        return Enable(sensorHandle.sensorType);
    }

    int32_t Disable(int32_t sensorId) override
    {
        std::unique_ptr<ActiveStream> st;
        {
            std::lock_guard<std::mutex> lk(mutex_);
            auto it = streams_.find(sensorId);
            if (it == streams_.end()) {
                return HDF_SUCCESS;
            }
            st = std::move(it->second);
            streams_.erase(it);
        }

        if (st != nullptr) {
            st->running = false;
            if (st->fd >= 0) {
                (void)SendQmiSnsReq(st->fd, st->dst, st->txn++, st->suidLo, st->suidHi,
                                    SNS_CLIENT_MSGID_DISABLE_REQ, nullptr, 0);
            }
            if (st->worker.joinable()) {
                st->worker.join();
            }
            if (st->fd >= 0) {
                close(st->fd);
                st->fd = -1;
            }
            HDF_LOGI("%{public}s: disabled sensorId=%{public}d", __func__, sensorId);
        }
        return HDF_SUCCESS;
    }

    int32_t Disable(SensorHandle sensorHandle) override
    {
        return Disable(sensorHandle.sensorType);
    }

private:
    bool SendRateConfig(ActiveStream &st, const SensorDesc &desc)
    {
        const bool wakeup = (desc.kind == EventKind::HALL1);
        if (desc.onChange) {
            return SendQmiSnsReq(st.fd, st.dst, st.txn++, st.suidLo, st.suidHi,
                                 SNS_STD_SENSOR_MSGID_ON_CHANGE_CONFIG, nullptr, 0, wakeup);
        }
        uint8_t cfg[5];
        cfg[0] = (1U << 3) | 5U;
        std::memcpy(cfg + 1, &st.sampleRateHz, 4);
        return SendQmiSnsReq(st.fd, st.dst, st.txn++, st.suidLo, st.suidHi,
                             SNS_STD_SENSOR_MSGID_CONFIG, cfg, sizeof(cfg), wakeup);
    }

    void ReportFloats(const SensorDesc &desc, const float *vals, size_t count)
    {
        HdfSensorEventsVdi ev {};
        ev.sensorId = desc.typeId;
        ev.deviceSensorInfo.deviceId = DEFAULT_DEVICE_ID;
        ev.deviceSensorInfo.sensorType = desc.typeId;
        ev.deviceSensorInfo.sensorId = DEFAULT_SENSOR_ID;
        ev.deviceSensorInfo.location = DEFAULT_LOCATION;
        ev.version = 1;
        ev.timestamp = GetBoottimeNs();
        ev.option = SENSOR_HIGH_ACCURACY;
        ev.mode = desc.onChange ? SENSOR_MODE_ON_CHANGE : SENSOR_MODE_REALTIME;
        ev.dataLen = static_cast<uint32_t>(count * sizeof(float));
        ev.data.resize(ev.dataLen);
        std::memcpy(ev.data.data(), vals, ev.dataLen);

        sptr<ISensorCallbackVdi> cb;
        {
            std::lock_guard<std::mutex> lk(cbMutex_);
            auto it = callbacks_.find(TRADITIONAL_SENSOR_TYPE);
            if (it != callbacks_.end()) {
                cb = it->second;
            }
        }
        if (cb != nullptr) {
            cb->OnDataEventVdi(ev);
        }
    }

    void ParseAndDispatchEvent(const SensorDesc &desc, uint32_t emid, const uint8_t *sb, size_t el)
    {
        if (desc.kind == EventKind::PROX1 && emid == SNS_PROXIMITY_MSGID_EVENT) {
            // sns_proximity_event: field 1 (varint enum: 0=FAR, 1=NEAR)
            uint64_t proxType = 0;
            size_t sp = 0;
            while (sp < el) {
                uint64_t st = PbDecodeVarint(sb, el, sp);
                int fn = static_cast<int>(st >> 3);
                int wt = static_cast<int>(st & 7);
                if (fn == 1 && wt == 0) {
                    proxType = PbDecodeVarint(sb, el, sp);
                } else {
                    PbSkipField(sb, el, sp, wt);
                }
            }
            float dist = (proxType == 1) ? 0.0f : 5.0f;
            ReportFloats(desc, &dist, 1);
            return;
        }

        if (desc.kind == EventKind::HALL1 && emid == SNS_HALL_MSGID_EVENT) {
            // sns_hall_event (mid=770): field 1 (varint enum: 0=FAR/OPEN, 1=NEAR/CLOSED)
            uint64_t hallState = 0;
            size_t sp = 0;
            while (sp < el) {
                uint64_t st = PbDecodeVarint(sb, el, sp);
                int fn = static_cast<int>(st >> 3);
                int wt = static_cast<int>(st & 7);
                if (fn == 1 && wt == 0) {
                    hallState = PbDecodeVarint(sb, el, sp);
                } else {
                    PbSkipField(sb, el, sp, wt);
                }
            }
            float out = (hallState != 0) ? 1.0f : 0.0f;
            ReportFloats(desc, &out, 1);
            return;
        }

        if (emid != SNS_STD_SENSOR_MSGID_EVENT) {
            return;
        }

        float raw[8] = {0};
        size_t nv = 0;
        size_t sp = 0;
        while (sp < el) {
            uint64_t st = PbDecodeVarint(sb, el, sp);
            int fn = static_cast<int>(st >> 3);
            int wt = static_cast<int>(st & 7);
            if (fn == 1 && wt == 5 && sp + 4 <= el) {
                if (nv < 8) {
                    std::memcpy(&raw[nv++], sb + sp, 4);
                }
                sp += 4;
            } else if (fn == 1 && wt == 2) {
                uint64_t pl = PbDecodeVarint(sb, el, sp);
                size_t end = (sp + pl <= el) ? (sp + static_cast<size_t>(pl)) : el;
                while (sp + 4 <= end) {
                    if (nv < 8) {
                        std::memcpy(&raw[nv++], sb + sp, 4);
                    }
                    sp += 4;
                }
                sp = end;
            } else {
                PbSkipField(sb, el, sp, wt);
            }
        }

        auto maybeRotate3 = [&](float out[3], float x, float y, float z) {
            if (desc.rotateLandscape) {
                out[0] = -y;
                out[1] = x;
                out[2] = z;
            } else {
                // OH7 screen_sensor_connector.cpp maps (x=+9.8,y=0)->0° and (x=-9.8,y=0)->180°
                // correctly on raw BMI3x0 axes, while portrait (90°/270°) has Y inverted.
                out[0] = x;
                out[1] = -y;
                out[2] = z;
            }
        };

        switch (desc.kind) {
            case EventKind::VEC3:
                if (nv >= 3) {
                    float out[3];
                    maybeRotate3(out, raw[0], raw[1], raw[2]);
                    ReportFloats(desc, out, 3);
                }
                break;
            case EventKind::GRAVITY3:
                if (nv >= 3) {
                    float out[3];
                    maybeRotate3(out, raw[0], raw[1], raw[2]);
                    ReportFloats(desc, out, 3);
                }
                break;
            case EventKind::LINACCEL3:
                if (nv >= 6) {
                    float out[3];
                    maybeRotate3(out, raw[3], raw[4], raw[5]);
                    ReportFloats(desc, out, 3);
                }
                break;
            case EventKind::QUAT4:
                if (nv >= 4) {
                    if (desc.rotateLandscape) {
                        // Rotate body frame by +90 deg around Z: q_EB = q_ES * (0, 0, -sqrt(2)/2, sqrt(2)/2)
                        constexpr float kInvSqrt2 = 0.70710678f;
                        float out[4] = {
                            kInvSqrt2 * (raw[0] - raw[1]),
                            kInvSqrt2 * (raw[0] + raw[1]),
                            kInvSqrt2 * (raw[2] - raw[3]),
                            kInvSqrt2 * (raw[3] + raw[2]),
                        };
                        ReportFloats(desc, out, 4);
                    } else {
                        ReportFloats(desc, raw, 4);
                    }
                }
                break;
            case EventKind::LIGHT1:
                if (nv >= 1) {
                    // AmbientLightData expects 3 floats: {intensity, colorTemperature, infraredLuminance}
                    float out[3] = {
                        raw[0] < 0.0f ? 0.0f : raw[0],
                        0.0f,
                        0.0f,
                    };
                    ReportFloats(desc, out, 3);
                }
                break;
            default:
                break;
        }
    }

    void ParseIndication(const SensorDesc &desc, const uint8_t *rx, size_t r)
    {
        size_t off = 7;
        while (off + 3 <= r) {
            uint8_t t = rx[off];
            uint16_t tl = static_cast<uint16_t>(rx[off + 1] | (rx[off + 2] << 8));
            off += 3;
            if (off + tl > r) {
                break;
            }
            if (t == 0x02 && tl >= 2) {
                uint16_t alen = static_cast<uint16_t>(rx[off] | (rx[off + 1] << 8));
                if (2U + alen <= tl) {
                    const uint8_t *pb = rx + off + 2;
                    size_t p = 0;
                    while (p < alen) {
                        uint64_t tag = PbDecodeVarint(pb, alen, p);
                        int fn = static_cast<int>(tag >> 3);
                        int wt = static_cast<int>(tag & 7);
                        if (fn == 2 && wt == 2) {
                            uint64_t l = PbDecodeVarint(pb, alen, p);
                            size_t end = (p + l <= alen) ? (p + static_cast<size_t>(l)) : alen;
                            const uint8_t *eb = pb + p;
                            size_t elen = end - p;
                            size_t ep = 0;
                            uint32_t emid = 0;
                            const uint8_t *payloadPtr = nullptr;
                            size_t payloadLen = 0;
                            while (ep < elen) {
                                uint64_t et = PbDecodeVarint(eb, elen, ep);
                                int efn = static_cast<int>(et >> 3);
                                int ewt = static_cast<int>(et & 7);
                                if (efn == 1 && ewt == 5 && ep + 4 <= elen) {
                                    std::memcpy(&emid, eb + ep, 4);
                                    ep += 4;
                                } else if (efn == 3 && ewt == 2) {
                                    uint64_t pl = PbDecodeVarint(eb, elen, ep);
                                    size_t pend = (ep + pl <= elen) ? (ep + static_cast<size_t>(pl)) : elen;
                                    payloadPtr = eb + ep;
                                    payloadLen = pend - ep;
                                    ep = pend;
                                } else {
                                    PbSkipField(eb, elen, ep, ewt);
                                }
                            }
                            if (payloadPtr != nullptr) {
                                ParseAndDispatchEvent(desc, emid, payloadPtr, payloadLen);
                            }
                            p = end;
                        } else {
                            PbSkipField(pb, alen, p, wt);
                        }
                    }
                }
            }
            off += tl;
        }
    }

    void StreamLoop(ActiveStream *st, const SensorDesc &desc)
    {
        uint8_t rx[4096];
        while (st->running) {
            struct pollfd pfd { st->fd, POLLIN, 0 };
            int pr = poll(&pfd, 1, 100);
            if (pr <= 0) {
                continue;
            }
            if ((pfd.revents & POLLIN) == 0) {
                continue;
            }
            ssize_t r = recv(st->fd, rx, sizeof(rx), 0);
            if (r < 7) {
                continue;
            }
            uint16_t rmid = static_cast<uint16_t>(rx[3] | (rx[4] << 8));
            if (rx[0] == 4 && rmid == QMI_SNS_CLIENT_REPORT_IND_V01) {
                ParseIndication(desc, rx, static_cast<size_t>(r));
            }
        }
    }

    std::mutex mutex_;
    std::mutex cbMutex_;
    std::unordered_map<int32_t, std::unique_ptr<ActiveStream>> streams_;
    std::unordered_map<int32_t, float> configuredRateHz_;
    std::unordered_map<int32_t, sptr<ISensorCallbackVdi>> callbacks_;
};

static int32_t CreateSensorVdiInstance(struct HdfVdiBase *vdiBase)
{
    if (vdiBase == nullptr) {
        return HDF_FAILURE;
    }
    auto *sensorVdi = reinterpret_cast<struct WrapperSensorVdi *>(vdiBase);
    sensorVdi->sensorModule = new Sm8850SensorVdi();
    return (sensorVdi->sensorModule != nullptr) ? HDF_SUCCESS : HDF_FAILURE;
}

static int32_t DestorySensorVdiInstance(struct HdfVdiBase *vdiBase)
{
    if (vdiBase == nullptr) {
        return HDF_FAILURE;
    }
    auto *sensorVdi = reinterpret_cast<struct WrapperSensorVdi *>(vdiBase);
    delete sensorVdi->sensorModule;
    sensorVdi->sensorModule = nullptr;
    return HDF_SUCCESS;
}

static struct WrapperSensorVdi g_sensorVdi = {
    .base = {
        .moduleVersion = 1,
        .moduleName = "sensor_Service",
        .CreateVdiInstance = CreateSensorVdiInstance,
        .DestoryVdiInstance = DestorySensorVdiInstance,
    },
    .sensorModule = nullptr,
};

extern "C" HDF_VDI_INIT(g_sensorVdi);

} // namespace V1_1
} // namespace Sensor
} // namespace HDI
} // namespace OHOS
