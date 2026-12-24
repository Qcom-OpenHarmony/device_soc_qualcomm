/*
 * OpenHarmony 7.0 Camera Host VDI Implementation for Qualcomm SM8850 (OnePlus Pad 3 Pro)
 *
 * Drives BOTH physical cameras natively through Qualcomm Spectra CamX kernel drivers:
 *   - Rear Camera  (lcam001): SmartSens SC1320CS 13MP (I2C 0x6c, CSIPHY4, 2104x1560 @ 30fps)
 *   - Front Camera (lcam002): SmartSens SC820CS  8MP  (I2C 0x20, CSIPHY5, 1632x1224 @ 30fps)
 *
 * Pipeline: Sensor (4-lane MIPI RAW10) -> CSIPHY -> IFE-LITE RDI0 (PLAIN8 BGGR)
 *           -> 4-buffer DMA-BUF ring (CAM_ACQUIRE_HW v2 / in_port_info_v3 / BW_CONFIG_V2)
 *           -> Real-time Hardware AE + Gray-World AWB + Bilinear BGGR Demosaic + sRGB Gamma
 *           -> RGBA_8888 / NV21 / NV12 preview + Baseline JPEG still capture.
 */

#ifndef __DECLARE_FLEX_ARRAY
#define __DECLARE_FLEX_ARRAY(TYPE, NAME) \
    struct { struct {} __empty_##NAME; TYPE NAME[]; }
#endif
#ifndef BIT
#define BIT(n) (1U << (n))
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <fstream>
#include <linux/dma-buf.h>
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

#include <media/cam_cpas.h>
#include <media/cam_defs.h>
#include <media/cam_isp.h>
#include <media/cam_isp_ife.h>
#include <media/cam_req_mgr.h>
#include <media/cam_sensor.h>
#include <media/cam_sync.h>

#include "sm8850_jpeg_enc.h"
#include "sm8850_sensor_tables.h"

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

namespace {

constexpr uint32_t kI2cTypeByte = 1;
constexpr uint32_t kI2cTypeWord = 2;
constexpr uint16_t kPwrMclk  = 0;
constexpr uint16_t kPwrVio   = 1;
constexpr uint16_t kPwrVana  = 2;
constexpr uint16_t kPwrVdig  = 3;
constexpr uint16_t kPwrReset = 8;

struct Sm8850CameraHwInfo {
    bool hasCamReqMgr = false;
    bool hasCamSync = false;
    bool hasFlash = false;
    bool hasIsp = false;
    int sensorCount = 0;
    int csiphyCount = 0;
    std::string crmNode = "/dev/video0";
    std::string syncNode = "/dev/video1";
    std::string ispNode;
    std::string rearCsiphyNode;
    std::string frontCsiphyNode;
    std::string rearSensorNode;
    std::string frontSensorNode;
    std::string flashLedPath;
    int flashMaxBrightness = 255;
};

static bool WriteSysfsInt(const std::string &path, int value)
{
    int fd = open(path.c_str(), O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        HDF_LOGE("SM8850 open %{public}s failed: %{public}s", path.c_str(), strerror(errno));
        return false;
    }
    char buf[32];
    int len = snprintf(buf, sizeof(buf), "%d\n", value);
    ssize_t n = write(fd, buf, static_cast<size_t>(len));
    int savedErrno = errno;
    close(fd);
    if (n < 0) {
        HDF_LOGE("SM8850 write %{public}s=%{public}d failed: %{public}s",
                 path.c_str(), value, strerror(savedErrno));
        return false;
    }
    return true;
}

static std::string ReadSysfsLine(const std::string &path)
{
    std::ifstream f(path);
    std::string line;
    if (f.is_open()) {
        std::getline(f, line);
    }
    return line;
}

static void ProbeFlashLed(Sm8850CameraHwInfo &hw)
{
    static const char *const kCandidates[] = {
        "/sys/class/leds/white:flash-1",
        "/sys/class/leds/yellow:flash-0",
        "/sys/class/leds/amber:flash-2",
    };
    for (const char *dir : kCandidates) {
        std::string bPath = std::string(dir) + "/brightness";
        if (access(bPath.c_str(), F_OK) == 0) {
            hw.flashLedPath = bPath;
            std::string maxStr = ReadSysfsLine(std::string(dir) + "/max_brightness");
            if (!maxStr.empty()) {
                int m = atoi(maxStr.c_str());
                if (m > 0) {
                    hw.flashMaxBrightness = m;
                }
            }
            hw.hasFlash = true;
            break;
        }
    }
}

static int ReadCellIndex(const std::string &sysDir)
{
    int fd = open((sysDir + "/device/of_node/cell-index").c_str(), O_RDONLY);
    if (fd < 0) {
        return -1;
    }
    uint8_t b[4] = {0, 0, 0, 0};
    ssize_t n = read(fd, b, 4);
    close(fd);
    if (n != 4) {
        return -1;
    }
    return static_cast<int>((static_cast<uint32_t>(b[0]) << 24) |
                            (static_cast<uint32_t>(b[1]) << 16) |
                            (static_cast<uint32_t>(b[2]) << 8)  |
                            static_cast<uint32_t>(b[3]));
}

static Sm8850CameraHwInfo ProbeSm8850CameraHw()
{
    Sm8850CameraHwInfo hw;
    std::vector<std::pair<int, std::string>> sensorNodes;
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
        std::string sysDir = "/sys/class/video4linux/" + entry;
        std::string devPath = "/dev/" + entry;
        std::string name = ReadSysfsLine(sysDir + "/name");
        if (name == "cam-req-mgr") {
            hw.hasCamReqMgr = true;
            hw.crmNode = devPath;
        } else if (name == "cam_sync") {
            hw.hasCamSync = true;
            hw.syncNode = devPath;
        } else if (name == "cam-isp") {
            hw.hasIsp = true;
            hw.ispNode = devPath;
        } else if (name == "cam-flash-dev") {
            hw.hasFlash = true;
        } else if (name == "cam-csiphy-driver4") {
            hw.csiphyCount++;
            hw.rearCsiphyNode = devPath;
        } else if (name == "cam-csiphy-driver5") {
            hw.csiphyCount++;
            hw.frontCsiphyNode = devPath;
        } else if (name.find("cam-csiphy") != std::string::npos) {
            hw.csiphyCount++;
        } else if (name == "cam-sensor-driver") {
            hw.sensorCount++;
            int cellIdx = ReadCellIndex(sysDir);
            if (cellIdx == 0) {
                hw.rearSensorNode = devPath;
            } else if (cellIdx == 1) {
                hw.frontSensorNode = devPath;
            }
            int num = -1;
            if (sscanf(entry.c_str(), "v4l-subdev%d", &num) == 1) {
                sensorNodes.push_back({num, devPath});
            }
        }
    }
    closedir(dir);

    std::sort(sensorNodes.begin(), sensorNodes.end());
    if (hw.rearSensorNode.empty() && !sensorNodes.empty()) {
        hw.rearSensorNode = sensorNodes[0].second;
    }
    if (hw.frontSensorNode.empty() && sensorNodes.size() >= 2) {
        hw.frontSensorNode = sensorNodes[1].second;
    }

    ProbeFlashLed(hw);

    HDF_LOGI("SM8850 Camera HW probe: crm=%{public}s sync=%{public}s isp=%{public}s "
             "rear=(%{public}s,%{public}s) front=(%{public}s,%{public}s) flash=%{public}d led=%{public}s max=%{public}d",
             hw.crmNode.c_str(), hw.syncNode.c_str(), hw.ispNode.c_str(),
             hw.rearSensorNode.c_str(), hw.rearCsiphyNode.c_str(),
             hw.frontSensorNode.c_str(), hw.frontCsiphyNode.c_str(),
             hw.hasFlash, hw.flashLedPath.c_str(), hw.flashMaxBrightness);
    return hw;
}

static int DoCamIoctl(int fd, uint32_t op, void *data, uint32_t size)
{
    struct cam_control ctrl {};
    ctrl.op_code = op;
    ctrl.size = size;
    ctrl.handle_type = CAM_HANDLE_USER_POINTER;
    ctrl.handle = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(data));
    return ioctl(fd, VIDIOC_CAM_CONTROL, &ctrl);
}

static int DoSyncIoctl(int fd, uint32_t op, void *data, uint32_t size)
{
    struct cam_private_ioctl_arg arg {};
    arg.id = op;
    arg.size = size;
    arg.ioctl_ptr = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(data));
    return ioctl(fd, CAM_PRIVATE_IOCTL_CMD, &arg);
}

struct CamBuf {
    int32_t fd = -1;
    int32_t handle = 0;
    void *ptr = nullptr;
    size_t size = 0;
};

static bool AllocCamBuf(int crmFd, size_t size, uint32_t flags, int32_t mmuHdl, CamBuf &out)
{
    out = CamBuf {};
    struct cam_mem_mgr_alloc_cmd_v2 cmd {};
    cmd.len = size;
    cmd.align = 4096;
    cmd.flags = flags;
    if (mmuHdl > 0) {
        cmd.num_hdl = 1;
        cmd.mmu_hdls[0] = mmuHdl;
    }
    if (DoCamIoctl(crmFd, CAM_REQ_MGR_ALLOC_BUF_V2, &cmd, sizeof(cmd)) < 0) {
        struct cam_mem_mgr_alloc_cmd cmd1 {};
        cmd1.len = size;
        cmd1.align = 4096;
        cmd1.flags = flags;
        if (mmuHdl > 0) {
            cmd1.num_hdl = 1;
            cmd1.mmu_hdls[0] = mmuHdl;
        }
        if (DoCamIoctl(crmFd, CAM_REQ_MGR_ALLOC_BUF, &cmd1, sizeof(cmd1)) < 0) {
            return false;
        }
        out.fd = cmd1.out.fd;
        out.handle = cmd1.out.buf_handle;
    } else {
        out.fd = cmd.out.fd;
        out.handle = cmd.out.buf_handle;
    }
    out.size = size;
    out.ptr = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, out.fd, 0);
    if (out.ptr == MAP_FAILED) {
        out.ptr = nullptr;
        close(out.fd);
        out.fd = -1;
        return false;
    }
    memset(out.ptr, 0, size);
    return true;
}

static void FreeCamBuf(int crmFd, CamBuf &b)
{
    if (b.ptr && b.ptr != MAP_FAILED) {
        munmap(b.ptr, b.size);
    }
    if (b.fd >= 0) {
        close(b.fd);
    }
    if (b.handle > 0 && crmFd >= 0) {
        struct cam_mem_mgr_release_cmd rel {};
        rel.buf_handle = b.handle;
        DoCamIoctl(crmFd, CAM_REQ_MGR_RELEASE_BUF, &rel, sizeof(rel));
    }
    b = CamBuf {};
}

static int32_t CreateSyncObj(int syncFd, const char *name)
{
    struct cam_sync_info info {};
    snprintf(info.name, sizeof(info.name), "%s", name);
    if (DoSyncIoctl(syncFd, CAM_SYNC_CREATE, &info, sizeof(info)) < 0) {
        return -1;
    }
    return info.sync_obj;
}

static int WaitSyncObj(int syncFd, int32_t obj, uint64_t timeoutMs)
{
    struct cam_sync_wait w {};
    w.sync_obj = obj;
    w.timeout_ms = timeoutMs;
    return DoSyncIoctl(syncFd, CAM_SYNC_WAIT, &w, sizeof(w));
}

static void DestroySyncObj(int syncFd, int32_t obj)
{
    if (obj <= 0 || syncFd < 0) {
        return;
    }
    struct cam_sync_info info {};
    info.sync_obj = obj;
    DoSyncIoctl(syncFd, CAM_SYNC_DESTROY, &info, sizeof(info));
}

static bool ProbeSensorHw(int crmFd, int sensorFd, uint16_t slaveAddr,
                          uint16_t chipId, uint32_t mclkHz)
{
    CamBuf pktBuf, cmd0, cmd1;
    uint32_t fl = CAM_MEM_FLAG_KMD_ACCESS | CAM_MEM_FLAG_UMD_ACCESS | CAM_MEM_FLAG_CMD_BUF_TYPE;
    if (!AllocCamBuf(crmFd, 4096, fl, 0, pktBuf) ||
        !AllocCamBuf(crmFd, 4096, fl, 0, cmd0) ||
        !AllocCamBuf(crmFd, 4096, fl, 0, cmd1)) {
        FreeCamBuf(crmFd, cmd1);
        FreeCamBuf(crmFd, cmd0);
        FreeCamBuf(crmFd, pktBuf);
        return false;
    }

    uint8_t *p = static_cast<uint8_t *>(cmd0.ptr);
    auto *i2c = reinterpret_cast<struct cam_cmd_i2c_info *>(p);
    i2c->slave_addr = slaveAddr;
    i2c->i2c_freq_mode = 1;
    i2c->cmd_type = CAMERA_SENSOR_CMD_TYPE_I2C_INFO;

    auto *pr = reinterpret_cast<struct cam_cmd_probe_v2 *>(p + sizeof(*i2c));
    pr->data_type = kI2cTypeWord;
    pr->addr_type = kI2cTypeWord;
    pr->op_code = 0;
    pr->cmd_type = CAMERA_SENSOR_CMD_TYPE_PROBE;
    pr->reg_addr = 0x3107;
    pr->expected_data = chipId;
    pr->data_mask = 0;
    pr->camera_id = (slaveAddr == 0x6c) ? 0 : 1;
    snprintf(pr->sensor_name, sizeof(pr->sensor_name), "%s",
             (slaveAddr == 0x6c) ? "sc1320cs" : "sc820cs");
    uint32_t cmd0Len = static_cast<uint32_t>(sizeof(*i2c) + 2 * sizeof(*pr));

    p = static_cast<uint8_t *>(cmd1.ptr);
    auto *pup = reinterpret_cast<struct cam_cmd_power *>(p);
    pup->count = 5;
    pup->cmd_type = CAMERA_SENSOR_CMD_TYPE_PWR_UP;
    pup->power_settings[0].power_seq_type = kPwrReset; pup->power_settings[0].config_val_low = 0;
    pup->power_settings[1].power_seq_type = kPwrVio;   pup->power_settings[1].config_val_low = 1;
    pup->power_settings[2].power_seq_type = kPwrVana;  pup->power_settings[2].config_val_low = 1;
    pup->power_settings[3].power_seq_type = kPwrVdig;  pup->power_settings[3].config_val_low = 1;
    pup->power_settings[4].power_seq_type = kPwrMclk;  pup->power_settings[4].config_val_low = mclkHz;
    p += sizeof(struct cam_cmd_power) + 4 * sizeof(struct cam_power_settings);

    auto *w1 = reinterpret_cast<struct cam_cmd_unconditional_wait *>(p);
    w1->delay = 5; w1->op_code = CAMERA_SENSOR_WAIT_OP_SW_UCND; w1->cmd_type = CAMERA_SENSOR_CMD_TYPE_WAIT;
    p += sizeof(*w1);

    auto *pup2 = reinterpret_cast<struct cam_cmd_power *>(p);
    pup2->count = 1;
    pup2->cmd_type = CAMERA_SENSOR_CMD_TYPE_PWR_UP;
    pup2->power_settings[0].power_seq_type = kPwrReset; pup2->power_settings[0].config_val_low = 1;
    p += sizeof(struct cam_cmd_power);

    auto *w2 = reinterpret_cast<struct cam_cmd_unconditional_wait *>(p);
    w2->delay = 10; w2->op_code = CAMERA_SENSOR_WAIT_OP_SW_UCND; w2->cmd_type = CAMERA_SENSOR_CMD_TYPE_WAIT;
    p += sizeof(*w2);

    auto *pdn = reinterpret_cast<struct cam_cmd_power *>(p);
    pdn->count = 5;
    pdn->cmd_type = CAMERA_SENSOR_CMD_TYPE_PWR_DOWN;
    pdn->power_settings[0].power_seq_type = kPwrReset; pdn->power_settings[0].config_val_low = 0;
    pdn->power_settings[1].power_seq_type = kPwrMclk;  pdn->power_settings[1].config_val_low = 0;
    pdn->power_settings[2].power_seq_type = kPwrVdig;  pdn->power_settings[2].config_val_low = 0;
    pdn->power_settings[3].power_seq_type = kPwrVana;  pdn->power_settings[3].config_val_low = 0;
    pdn->power_settings[4].power_seq_type = kPwrVio;   pdn->power_settings[4].config_val_low = 0;
    p += sizeof(struct cam_cmd_power) + 4 * sizeof(struct cam_power_settings);
    uint32_t cmd1Len = static_cast<uint32_t>(p - static_cast<uint8_t *>(cmd1.ptr));

    auto *pkt = reinterpret_cast<struct cam_packet *>(pktBuf.ptr);
    pkt->header.op_code = CAM_SENSOR_PACKET_OPCODE_SENSOR_PROBE_V2;
    pkt->header.size = offsetof(struct cam_packet, payload) + 2 * sizeof(struct cam_cmd_buf_desc);
    pkt->num_cmd_buf = 2;
    pkt->cmd_buf_offset = 0;
    auto *desc = reinterpret_cast<struct cam_cmd_buf_desc *>(pkt->payload);
    desc[0].mem_handle = cmd0.handle; desc[0].size = cmd0.size; desc[0].length = cmd0Len;
    desc[0].type = CAM_CMD_BUF_I2C; desc[0].meta_data = CAM_SENSOR_PACKET_I2C_COMMANDS;
    desc[1].mem_handle = cmd1.handle; desc[1].size = cmd1.size; desc[1].length = cmd1Len;
    desc[1].type = CAM_CMD_BUF_I2C; desc[1].meta_data = CAM_SENSOR_PACKET_I2C_COMMANDS;

    struct cam_control pctrl {};
    pctrl.op_code = CAM_SENSOR_PROBE_CMD;
    pctrl.size = 0;
    pctrl.handle_type = CAM_HANDLE_MEM_HANDLE;
    pctrl.handle = static_cast<uint64_t>(static_cast<uint32_t>(pktBuf.handle));
    int rc = ioctl(sensorFd, VIDIOC_CAM_CONTROL, &pctrl);

    FreeCamBuf(crmFd, cmd1);
    FreeCamBuf(crmFd, cmd0);
    FreeCamBuf(crmFd, pktBuf);
    return rc == 0;
}

static bool SendSensorRegs(int crmFd, int sensorFd, int32_t sessionHdl, int32_t devHdl,
                           uint32_t opcode, const Sm8850RegSetting *regs, size_t count)
{
    CamBuf pktBuf, cmdBuf;
    uint32_t fl = CAM_MEM_FLAG_KMD_ACCESS | CAM_MEM_FLAG_UMD_ACCESS | CAM_MEM_FLAG_CMD_BUF_TYPE;
    if (!AllocCamBuf(crmFd, 4096, fl, 0, pktBuf) ||
        !AllocCamBuf(crmFd, 16384, fl, 0, cmdBuf)) {
        FreeCamBuf(crmFd, cmdBuf);
        FreeCamBuf(crmFd, pktBuf);
        return false;
    }

    uint8_t *p = static_cast<uint8_t *>(cmdBuf.ptr);
    size_t i = 0;
    while (i < count) {
        size_t j = i;
        while (j < count && (j == i || regs[j - 1].delay_us == 0) && (j - i) < 100) {
            j++;
            if (regs[j - 1].delay_us > 0) {
                break;
            }
        }
        size_t n = j - i;
        auto *wr = reinterpret_cast<struct cam_cmd_i2c_random_wr *>(p);
        wr->header.count = static_cast<uint16_t>(n);
        wr->header.op_code = CAMERA_SENSOR_I2C_OP_RNDM_WR;
        wr->header.cmd_type = CAMERA_SENSOR_CMD_TYPE_I2C_RNDM_WR;
        wr->header.data_type = kI2cTypeByte;
        wr->header.addr_type = kI2cTypeWord;
        for (size_t k = 0; k < n; k++) {
            wr->random_wr_payload[k].reg_addr = regs[i + k].addr;
            wr->random_wr_payload[k].reg_data = regs[i + k].val;
        }
        p += sizeof(struct i2c_rdwr_header) + n * sizeof(struct i2c_random_wr_payload);
        if (regs[j - 1].delay_us > 0) {
            auto *wt = reinterpret_cast<struct cam_cmd_unconditional_wait *>(p);
            wt->delay = (regs[j - 1].delay_us + 999) / 1000;
            wt->op_code = CAMERA_SENSOR_WAIT_OP_SW_UCND;
            wt->cmd_type = CAMERA_SENSOR_CMD_TYPE_WAIT;
            p += sizeof(*wt);
        }
        i = j;
    }
    uint32_t cmdLen = static_cast<uint32_t>(p - static_cast<uint8_t *>(cmdBuf.ptr));

    auto *pkt = reinterpret_cast<struct cam_packet *>(pktBuf.ptr);
    pkt->header.op_code = opcode;
    pkt->header.request_id = 0;
    pkt->header.size = offsetof(struct cam_packet, payload) + sizeof(struct cam_cmd_buf_desc);
    pkt->num_cmd_buf = 1;
    pkt->cmd_buf_offset = 0;
    auto *desc = reinterpret_cast<struct cam_cmd_buf_desc *>(pkt->payload);
    desc[0].mem_handle = cmdBuf.handle;
    desc[0].size = cmdBuf.size;
    desc[0].length = cmdLen;
    desc[0].type = CAM_CMD_BUF_I2C;
    desc[0].meta_data = CAM_SENSOR_PACKET_I2C_COMMANDS;

    struct cam_config_dev_cmd cfg {};
    cfg.session_handle = sessionHdl;
    cfg.dev_handle = devHdl;
    cfg.packet_handle = pktBuf.handle;
    int rc = DoCamIoctl(sensorFd, CAM_CONFIG_DEV, &cfg, sizeof(cfg));

    FreeCamBuf(crmFd, cmdBuf);
    FreeCamBuf(crmFd, pktBuf);
    return rc == 0;
}

static bool ConfigCsiphy(int crmFd, int csiphyFd, int32_t sessionHdl, int32_t devHdl,
                         uint16_t laneCnt, uint16_t laneAssign, uint64_t dataRate)
{
    CamBuf pktBuf, cmdBuf;
    uint32_t fl = CAM_MEM_FLAG_KMD_ACCESS | CAM_MEM_FLAG_UMD_ACCESS | CAM_MEM_FLAG_CMD_BUF_TYPE;
    if (!AllocCamBuf(crmFd, 4096, fl, 0, pktBuf) ||
        !AllocCamBuf(crmFd, 4096, fl, 0, cmdBuf)) {
        FreeCamBuf(crmFd, cmdBuf);
        FreeCamBuf(crmFd, pktBuf);
        return false;
    }

    auto *info = reinterpret_cast<struct cam_csiphy_info *>(cmdBuf.ptr);
    info->lane_cnt = laneCnt;
    info->lane_assign = laneAssign;
    info->settle_time = 0;
    info->data_rate = dataRate;
    info->secure_mode = 0;
    info->mipi_flags = 0;

    auto *pkt = reinterpret_cast<struct cam_packet *>(pktBuf.ptr);
    pkt->header.op_code = 0;
    pkt->header.size = offsetof(struct cam_packet, payload) + sizeof(struct cam_cmd_buf_desc);
    pkt->num_cmd_buf = 1;
    pkt->cmd_buf_offset = 0;
    auto *desc = reinterpret_cast<struct cam_cmd_buf_desc *>(pkt->payload);
    desc[0].mem_handle = cmdBuf.handle;
    desc[0].size = cmdBuf.size;
    desc[0].length = sizeof(*info);
    desc[0].type = CAM_CMD_BUF_GENERIC;
    desc[0].meta_data = CAM_CSIPHY_PACKET_META_LANE_INFO;

    struct cam_config_dev_cmd cfg {};
    cfg.session_handle = sessionHdl;
    cfg.dev_handle = devHdl;
    cfg.packet_handle = pktBuf.handle;
    int rc = DoCamIoctl(csiphyFd, CAM_CONFIG_DEV, &cfg, sizeof(cfg));

    FreeCamBuf(crmFd, cmdBuf);
    FreeCamBuf(crmFd, pktBuf);
    return rc == 0;
}

static bool SendIspPacket(int crmFd, int ispFd, int32_t sessionHdl, int32_t devHdl,
                          int32_t cdmMmu, uint32_t opCode, uint64_t reqId,
                          int32_t imgHdl, int32_t syncObj,
                          uint32_t width, uint32_t height, uint32_t stride,
                          CamBuf &outPkt, CamBuf &outKmd, CamBuf *outInitBlob)
{
    uint32_t pktFl = CAM_MEM_FLAG_KMD_ACCESS | CAM_MEM_FLAG_UMD_ACCESS;
    uint32_t kmdFl = CAM_MEM_FLAG_HW_READ_WRITE | CAM_MEM_FLAG_KMD_ACCESS |
                     CAM_MEM_FLAG_UMD_ACCESS | CAM_MEM_FLAG_CMD_BUF_TYPE;
    if (!AllocCamBuf(crmFd, 4096, pktFl, 0, outPkt) ||
        !AllocCamBuf(crmFd, 8192, kmdFl, cdmMmu, outKmd)) {
        FreeCamBuf(crmFd, outKmd);
        FreeCamBuf(crmFd, outPkt);
        return false;
    }

    bool isInit = (opCode == 0);
    auto *pkt = reinterpret_cast<struct cam_packet *>(outPkt.ptr);
    pkt->header.op_code = opCode;
    pkt->header.request_id = reqId;
    pkt->num_cmd_buf = isInit ? 2 : 1;
    pkt->kmd_cmd_buf_index = 0;
    pkt->kmd_cmd_buf_offset = 0;
    pkt->cmd_buf_offset = 0;

    uint8_t *base = reinterpret_cast<uint8_t *>(pkt->payload);
    auto *desc = reinterpret_cast<struct cam_cmd_buf_desc *>(base);
    desc[0].mem_handle = outKmd.handle;
    desc[0].offset = 0;
    desc[0].size = outKmd.size;
    desc[0].length = 0;
    desc[0].type = CAM_CMD_BUF_GENERIC;
    desc[0].meta_data = CAM_ISP_PACKET_META_BASE;

    if (isInit && outInitBlob) {
        if (!AllocCamBuf(crmFd, 4096, pktFl | CAM_MEM_FLAG_CMD_BUF_TYPE, 0, *outInitBlob)) {
            return false;
        }
        uint8_t *bp = static_cast<uint8_t *>(outInitBlob->ptr);

        uint32_t clkSz = sizeof(struct cam_isp_clock_config);
        uint32_t clkHdr = (CAM_ISP_GENERIC_BLOB_TYPE_CLOCK_CONFIG << CAM_GENERIC_BLOB_CMDBUFFER_TYPE_SHIFT) |
                          (clkSz << CAM_GENERIC_BLOB_CMDBUFFER_SIZE_SHIFT);
        memcpy(bp, &clkHdr, 4); bp += 4;
        struct cam_isp_clock_config clk {};
        clk.usage_type = 0;
        clk.num_rdi = 1;
        clk.left_pix_hz = 400000000ULL;
        clk.rdi_hz[0] = 400000000ULL;
        memcpy(bp, &clk, clkSz);
        bp += (clkSz + 3) & ~3u;

        uint32_t bwSz = sizeof(struct cam_isp_bw_config_v2);
        uint32_t bwHdr = (CAM_ISP_GENERIC_BLOB_TYPE_BW_CONFIG_V2 << CAM_GENERIC_BLOB_CMDBUFFER_TYPE_SHIFT) |
                         (bwSz << CAM_GENERIC_BLOB_CMDBUFFER_SIZE_SHIFT);
        memcpy(bp, &bwHdr, 4); bp += 4;
        struct cam_isp_bw_config_v2 bw2 {};
        bw2.usage_type = 0;
        bw2.num_paths = 1;
        bw2.axi_path[0].usage_data = 0;
        bw2.axi_path[0].transac_type = CAM_AXI_TRANSACTION_WRITE;
        bw2.axi_path[0].path_data_type = CAM_AXI_PATH_DATA_IFE_RDI0;
        bw2.axi_path[0].camnoc_bw = 600000000ULL;
        bw2.axi_path[0].mnoc_ab_bw = 600000000ULL;
        bw2.axi_path[0].mnoc_ib_bw = 600000000ULL;
        memcpy(bp, &bw2, bwSz);
        bp += (bwSz + 3) & ~3u;

        uint32_t csidSz = sizeof(struct cam_isp_csid_clock_config);
        uint32_t csidHdr = (CAM_ISP_GENERIC_BLOB_TYPE_CSID_CLOCK_CONFIG << CAM_GENERIC_BLOB_CMDBUFFER_TYPE_SHIFT) |
                           (csidSz << CAM_GENERIC_BLOB_CMDBUFFER_SIZE_SHIFT);
        memcpy(bp, &csidHdr, 4); bp += 4;
        struct cam_isp_csid_clock_config csidClk {};
        csidClk.csid_clock = 400000000ULL;
        memcpy(bp, &csidClk, csidSz);
        bp += (csidSz + 3) & ~3u;

        desc[1].mem_handle = outInitBlob->handle;
        desc[1].offset = 0;
        desc[1].size = outInitBlob->size;
        desc[1].length = static_cast<uint32_t>(bp - static_cast<uint8_t *>(outInitBlob->ptr));
        desc[1].type = CAM_CMD_BUF_GENERIC;
        desc[1].meta_data = CAM_ISP_PACKET_META_GENERIC_BLOB_COMMON;
    }

    uint32_t curOff = pkt->num_cmd_buf * sizeof(struct cam_cmd_buf_desc);
    if (imgHdl > 0) {
        pkt->num_io_configs = 1;
        pkt->io_configs_offset = curOff;
        auto *io = reinterpret_cast<struct cam_buf_io_cfg *>(base + curOff);
        io->mem_handle[0] = imgHdl;
        io->planes[0].width = width;
        io->planes[0].height = height;
        io->planes[0].plane_stride = stride;
        io->planes[0].slice_height = height;
        io->format = CAM_FORMAT_MIPI_RAW_10;
        io->color_space = CAM_COLOR_SPACE_BASE;
        io->resource_type = CAM_ISP_IFE_OUT_RES_RDI_0;
        io->fence = syncObj;
        io->direction = CAM_BUF_OUTPUT;
        io->flag = 1; // CAM_ISP_MULTI_CTXT0_MASK
        curOff += sizeof(struct cam_buf_io_cfg);
    }
    pkt->header.size = offsetof(struct cam_packet, payload) + curOff;

    struct cam_config_dev_cmd cfg {};
    cfg.session_handle = sessionHdl;
    cfg.dev_handle = devHdl;
    cfg.packet_handle = outPkt.handle;
    return DoCamIoctl(ispFd, CAM_CONFIG_DEV, &cfg, sizeof(cfg)) == 0;
}

static std::mutex g_spectraHwMutex;

class Sm8850SpectraCamera {
public:
    Sm8850SpectraCamera(bool isFront, const Sm8850CameraHwInfo &hw)
        : isFront_(isFront), hw_(hw)
    {
        srcW_ = isFront_ ? 1632 : 2104;
        srcH_ = isFront_ ? 1224 : 1560;
        srcStride_ = (srcW_ + 15u) & ~15u;
        maxExpLines_ = isFront_ ? 2480 : 3180;
        expLines_ = isFront_ ? 1600 : 2200;
        analogGain_ = 2.0f;
        for (int i = 0; i < 256; i++) {
            float v = std::pow(static_cast<float>(i) / 255.0f, 1.0f / 2.2f) * 255.0f;
            gammaLut_[i] = static_cast<uint8_t>(std::max(0.0f, std::min(255.0f, v + 0.5f)));
        }
    }

    ~Sm8850SpectraCamera()
    {
        Stop();
    }

    bool Start()
    {
        std::lock_guard<std::mutex> hwLk(g_spectraHwMutex);
        if (running_.load()) {
            return true;
        }
        const std::string &sensorPath = isFront_ ? hw_.frontSensorNode : hw_.rearSensorNode;
        const std::string &csiphyPath = isFront_ ? hw_.frontCsiphyNode : hw_.rearCsiphyNode;
        if (hw_.ispNode.empty() || sensorPath.empty() || csiphyPath.empty()) {
            HDF_LOGE("SM8850 Spectra missing subdevs for %{public}s", isFront_ ? "front" : "rear");
            return false;
        }

        crmFd_ = open(hw_.crmNode.c_str(), O_RDWR);
        syncFd_ = open(hw_.syncNode.c_str(), O_RDWR);
        ispFd_ = open(hw_.ispNode.c_str(), O_RDWR);
        csiphyFd_ = open(csiphyPath.c_str(), O_RDWR);
        sensorFd_ = open(sensorPath.c_str(), O_RDWR);
        if (crmFd_ < 0 || syncFd_ < 0 || ispFd_ < 0 || csiphyFd_ < 0 || sensorFd_ < 0) {
            HDF_LOGE("SM8850 Spectra open failed errno=%{public}d", errno);
            CleanupLocked();
            return false;
        }

        struct cam_query_cap_cmd qcap {};
        struct cam_isp_query_cap_cmd ispCap {};
        qcap.size = sizeof(ispCap);
        qcap.handle_type = CAM_HANDLE_USER_POINTER;
        qcap.caps_handle = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(&ispCap));
        if (DoCamIoctl(ispFd_, CAM_QUERY_CAP, &qcap, sizeof(qcap)) < 0) {
            CleanupLocked();
            return false;
        }
        imgMmu_ = ispCap.device_iommu.non_secure;
        cdmMmu_ = ispCap.cdm_iommu.non_secure;

        struct cam_req_mgr_session_info sess {};
        if (DoCamIoctl(crmFd_, CAM_REQ_MGR_CREATE_SESSION, &sess, sizeof(sess)) < 0) {
            CleanupLocked();
            return false;
        }
        sessionHdl_ = sess.session_hdl;

        uint16_t slaveAddr = isFront_ ? 0x20 : 0x6c;
        uint16_t chipId = isFront_ ? 0xd154 : 0xc658;
        struct cam_sensor_acquire_dev sAcq {};
        sAcq.session_handle = sessionHdl_;
        if (DoCamIoctl(sensorFd_, CAM_ACQUIRE_DEV, &sAcq, sizeof(sAcq)) < 0) {
            if (!ProbeSensorHw(crmFd_, sensorFd_, slaveAddr, chipId, 24000000)) {
                if (!ProbeSensorHw(crmFd_, sensorFd_, slaveAddr, chipId, 19200000)) {
                    HDF_LOGE("SM8850 Sensor probe failed for %{public}s", isFront_ ? "front" : "rear");
                    CleanupLocked();
                    return false;
                }
            }
            memset(&sAcq, 0, sizeof(sAcq));
            sAcq.session_handle = sessionHdl_;
            if (DoCamIoctl(sensorFd_, CAM_ACQUIRE_DEV, &sAcq, sizeof(sAcq)) < 0) {
                CleanupLocked();
                return false;
            }
        }
        sensorHdl_ = sAcq.device_handle;

        struct cam_csiphy_acquire_dev_info phyInfo {};
        phyInfo.combo_mode = 0;
        struct cam_sensor_acquire_dev pAcq {};
        pAcq.session_handle = sessionHdl_;
        pAcq.handle_type = CAM_HANDLE_USER_POINTER;
        pAcq.info_handle = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(&phyInfo));
        if (DoCamIoctl(csiphyFd_, CAM_ACQUIRE_DEV, &pAcq, sizeof(pAcq)) < 0) {
            CleanupLocked();
            return false;
        }
        csiphyHdl_ = pAcq.device_handle;

        struct cam_acquire_dev_cmd ispDevAcq {};
        ispDevAcq.session_handle = sessionHdl_;
        ispDevAcq.handle_type = CAM_HANDLE_USER_POINTER;
        ispDevAcq.num_resources = CAM_API_COMPAT_CONSTANT;
        if (DoCamIoctl(ispFd_, CAM_ACQUIRE_DEV, &ispDevAcq, sizeof(ispDevAcq)) < 0) {
            CleanupLocked();
            return false;
        }
        ispHdl_ = ispDevAcq.dev_handle;

        size_t hwBlobSz = offsetof(struct cam_isp_acquire_hw_info, data) + sizeof(struct cam_isp_in_port_info_v3);
        std::vector<uint8_t> hwBlob(hwBlobSz, 0);
        auto *hwInfo = reinterpret_cast<struct cam_isp_acquire_hw_info *>(hwBlob.data());
        hwInfo->common_info_version = 0x3000;
        hwInfo->num_inputs = 1;
        hwInfo->input_info_version = 0x3000;
        hwInfo->input_info_size = sizeof(struct cam_isp_in_port_info_v3);

        auto *in = reinterpret_cast<struct cam_isp_in_port_info_v3 *>(&hwInfo->data);
        in->phy_info.res_type = isFront_ ? CAM_ISP_IFE_IN_RES_PHY_5 : CAM_ISP_IFE_IN_RES_PHY_4;
        in->phy_info.lane_type = CAM_ISP_LANE_TYPE_DPHY;
        in->phy_info.lane_num = 4;
        in->phy_info.lane_cfg = 0x3210;
        in->csid_info.vc[0] = 0;
        in->csid_info.dt[0] = 0x2b;
        in->csid_info.num_valid_vc_dt = 1;
        in->csid_info.format = CAM_FORMAT_MIPI_RAW_10;
        in->csid_info.width = srcW_;
        in->csid_info.height = srcH_;
        in->num_contexts = 1;
        in->num_out_res = 1;
        in->data[0].res_type = CAM_ISP_IFE_OUT_RES_RDI_0;
        in->data[0].format = CAM_FORMAT_MIPI_RAW_10;
        in->data[0].width = (srcW_ * 4) / 5; // PLAIN_128 -> exact srcW_/16 128-bit words for 1B/px PLAIN8
        in->data[0].height = srcH_;
        in->data[0].comp_grp_id = 0;
        in->data[0].wm_mode = 0;
        in->data[0].context_id = 1;
        in->data[0].param_mask = 0;

        struct cam_acquire_hw_cmd_v2 acqHw {};
        acqHw.struct_version = 2;
        acqHw.session_handle = sessionHdl_;
        acqHw.dev_handle = ispHdl_;
        acqHw.handle_type = CAM_HANDLE_USER_POINTER;
        acqHw.data_size = static_cast<uint32_t>(hwBlobSz);
        acqHw.resource_hdl = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(hwBlob.data()));
        if (DoCamIoctl(ispFd_, CAM_ACQUIRE_HW, &acqHw, sizeof(acqHw)) < 0) {
            CleanupLocked();
            return false;
        }
        hwAcquired_ = true;

        struct cam_req_mgr_link_info link {};
        link.session_hdl = sessionHdl_;
        link.num_devices = 1;
        link.dev_hdls[0] = ispHdl_;
        if (DoCamIoctl(crmFd_, CAM_REQ_MGR_LINK, &link, sizeof(link)) < 0) {
            CleanupLocked();
            return false;
        }
        linkHdl_ = link.link_hdl;

        const Sm8850RegSetting *initRegs = isFront_ ? kSc820csInitRegs : kSc1320csInitRegs;
        size_t initCnt = isFront_ ? (sizeof(kSc820csInitRegs) / sizeof(Sm8850RegSetting))
                                  : (sizeof(kSc1320csInitRegs) / sizeof(Sm8850RegSetting));
        const Sm8850RegSetting *modeRegs = isFront_ ? kSc820csMode1Regs : kSc1320csMode1Regs;
        size_t modeCnt = isFront_ ? (sizeof(kSc820csMode1Regs) / sizeof(Sm8850RegSetting))
                                  : (sizeof(kSc1320csMode1Regs) / sizeof(Sm8850RegSetting));
        const Sm8850RegSetting *onRegs = isFront_ ? kSc820csStreamOnRegs : kSc1320csStreamOnRegs;
        size_t onCnt = isFront_ ? (sizeof(kSc820csStreamOnRegs) / sizeof(Sm8850RegSetting))
                                : (sizeof(kSc1320csStreamOnRegs) / sizeof(Sm8850RegSetting));
        const Sm8850RegSetting *offRegs = isFront_ ? kSc820csStreamOffRegs : kSc1320csStreamOffRegs;
        size_t offCnt = isFront_ ? (sizeof(kSc820csStreamOffRegs) / sizeof(Sm8850RegSetting))
                                 : (sizeof(kSc1320csStreamOffRegs) / sizeof(Sm8850RegSetting));

        std::vector<Sm8850RegSetting> combined;
        combined.reserve(initCnt + modeCnt + 8);
        combined.insert(combined.end(), initRegs, initRegs + initCnt);
        combined.insert(combined.end(), modeRegs, modeRegs + modeCnt);
        AppendExposureGainRegs(combined, expLines_, analogGain_);

        if (!SendSensorRegs(crmFd_, sensorFd_, sessionHdl_, sensorHdl_,
                            CAM_SENSOR_PACKET_OPCODE_SENSOR_INITIAL_CONFIG, combined.data(), combined.size()) ||
            !SendSensorRegs(crmFd_, sensorFd_, sessionHdl_, sensorHdl_,
                            CAM_SENSOR_PACKET_OPCODE_SENSOR_STREAMON, onRegs, onCnt) ||
            !SendSensorRegs(crmFd_, sensorFd_, sessionHdl_, sensorHdl_,
                            CAM_SENSOR_PACKET_OPCODE_SENSOR_STREAMOFF, offRegs, offCnt)) {
            CleanupLocked();
            return false;
        }

        uint64_t dataRate = isFront_ ? 736000000ULL : 1200000000ULL;
        if (!ConfigCsiphy(crmFd_, csiphyFd_, sessionHdl_, csiphyHdl_, 4, 0x3210, dataRate)) {
            CleanupLocked();
            return false;
        }

        if (!SendIspPacket(crmFd_, ispFd_, sessionHdl_, ispHdl_, cdmMmu_, 0, 0,
                           0, 0, srcW_, srcH_, srcStride_, initPkt_, initKmd_, &initBlob_)) {
            CleanupLocked();
            return false;
        }

        imgBytes_ = static_cast<size_t>(srcStride_) * srcH_;
        size_t allocBytes = (imgBytes_ + 65536u + 4095u) & ~4095u;
        uint32_t imgFl = CAM_MEM_FLAG_HW_READ_WRITE | CAM_MEM_FLAG_KMD_ACCESS |
                         CAM_MEM_FLAG_UMD_ACCESS | CAM_MEM_FLAG_CACHE;
        nextReqId_ = 1;
        for (int i = 0; i < kRingCount; i++) {
            if (!AllocCamBuf(crmFd_, allocBytes, imgFl, imgMmu_, imgs_[i])) {
                CleanupLocked();
                return false;
            }
            if (!QueueRingSlotLocked(i)) {
                CleanupLocked();
                return false;
            }
        }

        struct cam_start_stop_dev_cmd st {};
        st.session_handle = sessionHdl_;
        st.dev_handle = ispHdl_;
        if (DoCamIoctl(ispFd_, CAM_START_DEV, &st, sizeof(st)) < 0) {
            CleanupLocked();
            return false;
        }
        ispStarted_ = true;

        struct cam_req_mgr_link_control lc {};
        lc.ops = CAM_REQ_MGR_LINK_ACTIVATE;
        lc.session_hdl = sessionHdl_;
        lc.num_links = 1;
        lc.link_hdls[0] = linkHdl_;
        if (DoCamIoctl(crmFd_, CAM_REQ_MGR_LINK_CONTROL, &lc, sizeof(lc)) < 0) {
            CleanupLocked();
            return false;
        }
        linkActivated_ = true;

        st.dev_handle = csiphyHdl_;
        if (DoCamIoctl(csiphyFd_, CAM_START_DEV, &st, sizeof(st)) < 0) {
            CleanupLocked();
            return false;
        }
        csiphyStarted_ = true;

        st.dev_handle = sensorHdl_;
        if (DoCamIoctl(sensorFd_, CAM_START_DEV, &st, sizeof(st)) < 0) {
            CleanupLocked();
            return false;
        }
        sensorStarted_ = true;

        latestRaw_.resize(imgBytes_, 16);
        running_.store(true);
        captureThread_ = std::thread(&Sm8850SpectraCamera::CaptureLoop, this);
        HDF_LOGI("SM8850 Spectra %{public}s started (%{public}ux%{public}u stride=%{public}u)",
                 isFront_ ? "FRONT SC820CS" : "REAR SC1320CS", srcW_, srcH_, srcStride_);
        return true;
    }

    void Stop()
    {
        running_.store(false);
        frameCv_.notify_all();
        if (captureThread_.joinable()) {
            captureThread_.join();
        }
        std::lock_guard<std::mutex> hwLk(g_spectraHwMutex);
        CleanupLocked();
    }

    bool GetLatestFrameCopy(std::vector<uint8_t> &rawOut, uint64_t &seqOut,
                            float &awbR, float &awbB, float &swGain, int timeoutMs)
    {
        std::unique_lock<std::mutex> lk(frameMu_);
        if (frameSeq_ == seqOut && timeoutMs > 0) {
            frameCv_.wait_for(lk, std::chrono::milliseconds(timeoutMs),
                              [&]() { return !running_.load() || frameSeq_ != seqOut; });
        }
        if (frameSeq_ == 0 || latestRaw_.size() != imgBytes_) {
            return false;
        }
        rawOut = latestRaw_;
        seqOut = frameSeq_;
        awbR = awbR_;
        awbB = awbB_;
        swGain = swGain_;
        return true;
    }

    uint32_t SrcWidth() const { return srcW_; }
    uint32_t SrcHeight() const { return srcH_; }
    uint32_t SrcStride() const { return srcStride_; }
    const uint8_t *GammaLut() const { return gammaLut_; }

    void SetAeBias(float ev)
    {
        float clamped = std::max(-2.0f, std::min(2.0f, ev));
        aeBiasScale_.store(std::pow(2.0f, clamped));
    }

    void SetZoomRatio(float ratio)
    {
        zoomRatio_.store(std::max(1.0f, std::min(4.0f, ratio)));
    }

    void DemosaicToBuffer(const uint8_t *raw, uint8_t *dst, uint32_t dstSize,
                          int32_t dstW, int32_t dstH, int32_t dstStride, int32_t format,
                          float awbR, float awbB, float swGain, bool mirrorX) const
    {
        if (!raw || !dst || dstW <= 0 || dstH <= 0 || dstSize == 0) {
            return;
        }
        // Aspect-preserving center crop from srcW_ x srcH_ (4:3) to dstW x dstH, with digital zoom
        int cropW = static_cast<int>(srcW_);
        int cropH = static_cast<int>(srcH_);
        if (static_cast<int64_t>(srcW_) * dstH > static_cast<int64_t>(dstW) * srcH_) {
            cropW = static_cast<int>((static_cast<int64_t>(srcH_) * dstW) / dstH) & ~1;
        } else {
            cropH = static_cast<int>((static_cast<int64_t>(srcW_) * dstH) / dstW) & ~1;
        }
        float z = zoomRatio_.load();
        if (z > 1.01f) {
            cropW = static_cast<int>(cropW / z) & ~1;
            cropH = static_cast<int>(cropH / z) & ~1;
        }
        cropW = std::max(8, std::min(static_cast<int>(srcW_), cropW));
        cropH = std::max(8, std::min(static_cast<int>(srcH_), cropH));
        int offX = ((static_cast<int>(srcW_) - cropW) / 2) & ~1;
        int offY = ((static_cast<int>(srcH_) - cropH) / 2) & ~1;

        const int gR = static_cast<int>(awbR * swGain * 256.0f);
        const int gG = static_cast<int>(1.0f * swGain * 256.0f);
        const int gB = static_cast<int>(awbB * swGain * 256.0f);
        const int stride = static_cast<int>(srcStride_);
        const int maxY = static_cast<int>(srcH_) - 2;
        const int maxX = static_cast<int>(srcW_) - 2;

        auto sampleRgb = [&](int sx, int sy, uint8_t &outR, uint8_t &outG, uint8_t &outB) {
            int bx = std::min(maxX, std::max(0, sx & ~1));
            int by = std::min(maxY, std::max(0, sy & ~1));
            const uint8_t *r0 = raw + by * stride + bx;
            const uint8_t *r1 = r0 + stride;
            // BGGR 2x2 cell: (0,0)=B, (0,1)=Gb, (1,0)=Gr, (1,1)=R
            int b = std::max(0, static_cast<int>(r0[0]) - 16);
            int g = std::max(0, ((static_cast<int>(r0[1]) + static_cast<int>(r1[0])) >> 1) - 16);
            int r = std::max(0, static_cast<int>(r1[1]) - 16);
            int rr = std::min(255, (r * gR) >> 8);
            int gg = std::min(255, (g * gG) >> 8);
            int bb = std::min(255, (b * gB) >> 8);
            outR = gammaLut_[rr];
            outG = gammaLut_[gg];
            outB = gammaLut_[bb];
        };

        // Precompute X map
        std::vector<int> xMap(static_cast<size_t>(dstW));
        for (int x = 0; x < dstW; x++) {
            int dx = mirrorX ? (dstW - 1 - x) : x;
            xMap[x] = offX + (dx * cropW) / dstW;
        }

        if (format == 12 || format == 20) {
            // PIXEL_FMT_RGBA_8888 (12) / BGRA_8888 (20)
            bool isBgra = (format == 20);
            int rowBytes = (dstStride >= dstW * 4) ? dstStride : (dstW * 4);
            for (int y = 0; y < dstH; y++) {
                if (static_cast<size_t>(y + 1) * rowBytes > dstSize) break;
                int sy = offY + (y * cropH) / dstH;
                uint8_t *row = dst + static_cast<size_t>(y) * rowBytes;
                for (int x = 0; x < dstW; x++) {
                    uint8_t r, g, b;
                    sampleRgb(xMap[x], sy, r, g, b);
                    row[x * 4 + 0] = isBgra ? b : r;
                    row[x * 4 + 1] = g;
                    row[x * 4 + 2] = isBgra ? r : b;
                    row[x * 4 + 3] = 0xFF;
                }
            }
            return;
        }

        // RGB24 internal format (format == -1) for JPEG encoder
        if (format == -1) {
            for (int y = 0; y < dstH; y++) {
                int sy = offY + (y * cropH) / dstH;
                uint8_t *row = dst + static_cast<size_t>(y) * dstW * 3;
                for (int x = 0; x < dstW; x++) {
                    sampleRgb(xMap[x], sy, row[x * 3 + 0], row[x * 3 + 1], row[x * 3 + 2]);
                }
            }
            return;
        }

        // NV21 (25) / NV12 (24) YUV420SP
        int yStride = (dstStride >= dstW) ? dstStride : dstW;
        size_t yPlaneBytes = static_cast<size_t>(yStride) * dstH;
        if (yPlaneBytes > dstSize) {
            return;
        }
        bool isNv21 = (format != 24);
        for (int y = 0; y < dstH; y++) {
            int sy = offY + (y * cropH) / dstH;
            uint8_t *yRow = dst + static_cast<size_t>(y) * yStride;
            uint8_t *uvRow = ((y & 1) == 0 && (yPlaneBytes + static_cast<size_t>(y / 2 + 1) * yStride <= dstSize))
                                 ? (dst + yPlaneBytes + static_cast<size_t>(y / 2) * yStride)
                                 : nullptr;
            for (int x = 0; x < dstW; x++) {
                uint8_t r, g, b;
                sampleRgb(xMap[x], sy, r, g, b);
                int yv = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16;
                yRow[x] = static_cast<uint8_t>(std::max(0, std::min(255, yv)));
                if (uvRow && (x & 1) == 0 && (x + 1) < dstW) {
                    int u = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128;
                    int v = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128;
                    u = std::max(0, std::min(255, u));
                    v = std::max(0, std::min(255, v));
                    uvRow[x]     = static_cast<uint8_t>(isNv21 ? v : u);
                    uvRow[x + 1] = static_cast<uint8_t>(isNv21 ? u : v);
                }
            }
        }
    }

private:
    static constexpr int kRingCount = 4;

    void AppendExposureGainRegs(std::vector<Sm8850RegSetting> &out, int lines, float gain) const
    {
        int exp2 = std::max(16, std::min(maxExpLines_ * 2, lines * 2));
        out.push_back({0x3e00, static_cast<uint8_t>((exp2 >> 12) & 0x0f), 0});
        out.push_back({0x3e01, static_cast<uint8_t>((exp2 >> 4) & 0xff), 0});
        out.push_back({0x3e02, static_cast<uint8_t>((exp2 << 4) & 0xf0), 0});

        int gainQ10 = static_cast<int>(std::max(1.0f, std::min(16.0f, gain)) * 1024.0f);
        uint8_t coarse = 0x00;
        int base = 0x400;
        if (gainQ10 >= 0x4000) {
            coarse = 0x0f; base = 0x4000;
        } else if (gainQ10 >= 0x2000) {
            coarse = 0x0b; base = 0x2000;
        } else if (gainQ10 >= 0x1000) {
            coarse = 0x09; base = 0x1000;
        } else if (gainQ10 >= 0x0800) {
            coarse = 0x08; base = 0x0800;
        }
        int fine = (gainQ10 << 7) / base;
        fine = std::max(0x80, std::min(0xff, fine));

        out.push_back({0x3e06, 0x00, 0});
        if (isFront_) {
            // SC820CS: 0x3e08 = coarse, 0x3e07 = fine
            out.push_back({0x3e08, coarse, 0});
            out.push_back({0x3e07, static_cast<uint8_t>(fine), 0});
        } else {
            // SC1320CS: 0x3e09 = coarse, 0x3e07 = fine
            out.push_back({0x3e09, coarse, 0});
            out.push_back({0x3e07, static_cast<uint8_t>(fine), 0});
        }
    }

    bool QueueRingSlotLocked(int slot)
    {
        DestroySyncObj(syncFd_, fences_[slot]);
        fences_[slot] = -1;
        FreeCamBuf(crmFd_, pkts_[slot]);
        FreeCamBuf(crmFd_, kmds_[slot]);

        char nm[32];
        snprintf(nm, sizeof(nm), "rdi_s%d_%llu", slot, static_cast<unsigned long long>(nextReqId_));
        fences_[slot] = CreateSyncObj(syncFd_, nm);
        if (fences_[slot] <= 0) {
            return false;
        }
        struct cam_req_mgr_sched_request sreq {};
        sreq.session_hdl = sessionHdl_;
        sreq.link_hdl = linkHdl_;
        sreq.bubble_enable = 0;
        sreq.sync_mode = CAM_REQ_MGR_SYNC_MODE_NO_SYNC;
        sreq.req_id = nextReqId_;
        if (DoCamIoctl(crmFd_, CAM_REQ_MGR_SCHED_REQ, &sreq, sizeof(sreq)) < 0) {
            return false;
        }
        if (!SendIspPacket(crmFd_, ispFd_, sessionHdl_, ispHdl_, cdmMmu_, 1, nextReqId_,
                           imgs_[slot].handle, fences_[slot], srcW_, srcH_, srcStride_,
                           pkts_[slot], kmds_[slot], nullptr)) {
            return false;
        }
        nextReqId_++;
        return true;
    }

    void RunAeAwb(const uint8_t *raw)
    {
        double sumR = 0, sumG = 0, sumB = 0;
        int cnt = 0;
        for (uint32_t y = srcH_ / 8; y < (srcH_ * 7) / 8; y += 16) {
            uint32_t by = y & ~1u;
            const uint8_t *r0 = raw + by * srcStride_;
            const uint8_t *r1 = r0 + srcStride_;
            for (uint32_t x = srcW_ / 8; x < (srcW_ * 7) / 8; x += 16) {
                uint32_t bx = x & ~1u;
                sumB += std::max(0, static_cast<int>(r0[bx]) - 16);
                sumG += std::max(0, ((static_cast<int>(r0[bx + 1]) + static_cast<int>(r1[bx])) >> 1) - 16);
                sumR += std::max(0, static_cast<int>(r1[bx + 1]) - 16);
                cnt++;
            }
        }
        if (cnt <= 0) {
            return;
        }
        float meanR = static_cast<float>(sumR / cnt);
        float meanG = static_cast<float>(sumG / cnt);
        float meanB = static_cast<float>(sumB / cnt);
        float luma = 0.299f * meanR + 0.587f * meanG + 0.114f * meanB;

        // Smoothed Gray-World AWB (avoid wild swings in near-black frames)
        if (meanG > 1.5f) {
            float targetR = std::max(0.85f, std::min(2.20f, meanG / std::max(0.5f, meanR)));
            float targetB = std::max(0.85f, std::min(2.20f, meanG / std::max(0.5f, meanB)));
            awbR_ = awbR_ * 0.75f + targetR * 0.25f;
            awbB_ = awbB_ * 0.75f + targetB * 0.25f;
        }

        // Hardware AE targeting linear mean luma ~78 (~150 after gamma 2.2), modulated by EV bias
        float kTargetLuma = std::max(18.0f, std::min(190.0f, 78.0f * aeBiasScale_.load()));
        float ratio = kTargetLuma / std::max(1.5f, luma);
        // Damped proportional step to avoid oscillation
        float step = 1.0f + (std::max(0.45f, std::min(2.2f, ratio)) - 1.0f) * 0.45f;
        float curTotal = static_cast<float>(expLines_) * analogGain_;
        float newTotal = std::max(32.0f, std::min(static_cast<float>(maxExpLines_) * 16.0f, curTotal * step));

        int newExp = static_cast<int>(std::min(static_cast<float>(maxExpLines_), newTotal));
        newExp = std::max(32, newExp);
        float newGain = std::max(1.0f, std::min(16.0f, newTotal / static_cast<float>(newExp)));

        // Digital boost when sensor hardware AE is maxed out in dark rooms
        float swTarget = 1.0f;
        if (newExp >= maxExpLines_ && newGain >= 15.5f && luma < 45.0f) {
            swTarget = std::max(1.0f, std::min(3.5f, 55.0f / std::max(4.0f, luma)));
        }
        swGain_ = swGain_ * 0.75f + swTarget * 0.25f;

        if (std::abs(newExp - expLines_) > std::max(8, expLines_ / 20) ||
            std::fabs(newGain - analogGain_) > analogGain_ * 0.05f) {
            expLines_ = newExp;
            analogGain_ = newGain;
            std::vector<Sm8850RegSetting> aeRegs;
            aeRegs.reserve(8);
            AppendExposureGainRegs(aeRegs, expLines_, analogGain_);
            SendSensorRegs(crmFd_, sensorFd_, sessionHdl_, sensorHdl_,
                           CAM_SENSOR_PACKET_OPCODE_SENSOR_CONFIG, aeRegs.data(), aeRegs.size());
        }
    }

    void CaptureLoop()
    {
        int slot = 0;
        uint64_t aeCounter = 0;
        while (running_.load()) {
            int rc = WaitSyncObj(syncFd_, fences_[slot], 500);
            if (!running_.load()) {
                break;
            }
            if (rc == 0) {
                struct dma_buf_sync ds { DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ };
                ioctl(imgs_[slot].fd, DMA_BUF_IOCTL_SYNC, &ds);
                const uint8_t *raw = static_cast<const uint8_t *>(imgs_[slot].ptr);

                if ((aeCounter++ % 3) == 0) {
                    RunAeAwb(raw);
                }
                {
                    std::lock_guard<std::mutex> lk(frameMu_);
                    memcpy(latestRaw_.data(), raw, imgBytes_);
                    frameSeq_++;
                }
                frameCv_.notify_all();

                ds.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
                ioctl(imgs_[slot].fd, DMA_BUF_IOCTL_SYNC, &ds);

                if (!QueueRingSlotLocked(slot)) {
                    HDF_LOGW("SM8850 Spectra re-queue slot %{public}d failed", slot);
                }
                slot = (slot + 1) % kRingCount;
            } else {
                // Retry next wait cleanly
                usleep(5000);
            }
        }
    }

    void CleanupLocked()
    {
        struct cam_start_stop_dev_cmd st {};
        st.session_handle = sessionHdl_;
        if (sensorStarted_ && sensorFd_ >= 0 && sensorHdl_ > 0) {
            st.dev_handle = sensorHdl_;
            DoCamIoctl(sensorFd_, CAM_STOP_DEV, &st, sizeof(st));
        }
        sensorStarted_ = false;
        if (csiphyStarted_ && csiphyFd_ >= 0 && csiphyHdl_ > 0) {
            st.dev_handle = csiphyHdl_;
            DoCamIoctl(csiphyFd_, CAM_STOP_DEV, &st, sizeof(st));
        }
        csiphyStarted_ = false;
        if (ispStarted_ && ispFd_ >= 0 && ispHdl_ > 0) {
            st.dev_handle = ispHdl_;
            DoCamIoctl(ispFd_, CAM_STOP_DEV, &st, sizeof(st));
        }
        ispStarted_ = false;

        if (linkActivated_ && crmFd_ >= 0 && linkHdl_ > 0) {
            struct cam_req_mgr_link_control lc {};
            lc.ops = CAM_REQ_MGR_LINK_DEACTIVATE;
            lc.session_hdl = sessionHdl_;
            lc.num_links = 1;
            lc.link_hdls[0] = linkHdl_;
            DoCamIoctl(crmFd_, CAM_REQ_MGR_LINK_CONTROL, &lc, sizeof(lc));
        }
        linkActivated_ = false;
        if (linkHdl_ > 0 && crmFd_ >= 0) {
            struct cam_req_mgr_unlink_info ulink {};
            ulink.session_hdl = sessionHdl_;
            ulink.link_hdl = linkHdl_;
            DoCamIoctl(crmFd_, CAM_REQ_MGR_UNLINK, &ulink, sizeof(ulink));
        }
        linkHdl_ = 0;

        if (hwAcquired_ && ispFd_ >= 0 && ispHdl_ > 0) {
            struct cam_release_hw_cmd_v1 relHw {};
            relHw.struct_version = 1;
            relHw.session_handle = sessionHdl_;
            relHw.dev_handle = ispHdl_;
            DoCamIoctl(ispFd_, CAM_RELEASE_HW, &relHw, sizeof(relHw));
        }
        hwAcquired_ = false;

        struct cam_release_dev_cmd rel {};
        rel.session_handle = sessionHdl_;
        if (ispHdl_ > 0 && ispFd_ >= 0) {
            rel.dev_handle = ispHdl_;
            DoCamIoctl(ispFd_, CAM_RELEASE_DEV, &rel, sizeof(rel));
        }
        ispHdl_ = 0;
        if (csiphyHdl_ > 0 && csiphyFd_ >= 0) {
            rel.dev_handle = csiphyHdl_;
            DoCamIoctl(csiphyFd_, CAM_RELEASE_DEV, &rel, sizeof(rel));
        }
        csiphyHdl_ = 0;
        if (sensorHdl_ > 0 && sensorFd_ >= 0) {
            rel.dev_handle = sensorHdl_;
            DoCamIoctl(sensorFd_, CAM_RELEASE_DEV, &rel, sizeof(rel));
        }
        sensorHdl_ = 0;

        for (int i = 0; i < kRingCount; i++) {
            DestroySyncObj(syncFd_, fences_[i]);
            fences_[i] = -1;
            FreeCamBuf(crmFd_, imgs_[i]);
            FreeCamBuf(crmFd_, pkts_[i]);
            FreeCamBuf(crmFd_, kmds_[i]);
        }
        FreeCamBuf(crmFd_, initPkt_);
        FreeCamBuf(crmFd_, initKmd_);
        FreeCamBuf(crmFd_, initBlob_);

        if (sessionHdl_ > 0 && crmFd_ >= 0) {
            struct cam_req_mgr_session_info sess {};
            sess.session_hdl = sessionHdl_;
            DoCamIoctl(crmFd_, CAM_REQ_MGR_DESTROY_SESSION, &sess, sizeof(sess));
        }
        sessionHdl_ = 0;

        if (sensorFd_ >= 0) { close(sensorFd_); sensorFd_ = -1; }
        if (csiphyFd_ >= 0) { close(csiphyFd_); csiphyFd_ = -1; }
        if (ispFd_ >= 0) { close(ispFd_); ispFd_ = -1; }
        if (syncFd_ >= 0) { close(syncFd_); syncFd_ = -1; }
        if (crmFd_ >= 0) { close(crmFd_); crmFd_ = -1; }
    }

    bool isFront_ = false;
    Sm8850CameraHwInfo hw_;
    uint32_t srcW_ = 1632;
    uint32_t srcH_ = 1224;
    uint32_t srcStride_ = 1632;
    size_t imgBytes_ = 0;
    int maxExpLines_ = 2480;
    int expLines_ = 1600;
    float analogGain_ = 2.0f;
    float awbR_ = 1.20f;
    float awbB_ = 1.35f;
    float swGain_ = 1.0f;
    std::atomic<float> aeBiasScale_ { 1.0f };
    std::atomic<float> zoomRatio_ { 1.0f };
    uint8_t gammaLut_[256] {};

    int crmFd_ = -1;
    int syncFd_ = -1;
    int ispFd_ = -1;
    int csiphyFd_ = -1;
    int sensorFd_ = -1;
    int32_t imgMmu_ = 0;
    int32_t cdmMmu_ = 0;
    int32_t sessionHdl_ = 0;
    int32_t sensorHdl_ = 0;
    int32_t csiphyHdl_ = 0;
    int32_t ispHdl_ = 0;
    int32_t linkHdl_ = 0;
    bool hwAcquired_ = false;
    bool ispStarted_ = false;
    bool linkActivated_ = false;
    bool csiphyStarted_ = false;
    bool sensorStarted_ = false;
    uint64_t nextReqId_ = 1;

    CamBuf initPkt_, initKmd_, initBlob_;
    CamBuf imgs_[kRingCount], pkts_[kRingCount], kmds_[kRingCount];
    int32_t fences_[kRingCount] = {-1, -1, -1, -1};

    std::atomic<bool> running_ {false};
    std::thread captureThread_;
    std::mutex frameMu_;
    std::condition_variable frameCv_;
    std::vector<uint8_t> latestRaw_;
    uint64_t frameSeq_ = 0;
};

static std::vector<uint8_t> BuildCameraAbilityVec(bool isFront, const Sm8850CameraHwInfo &hw)
{
    auto meta = std::make_shared<CameraMetadata>(128, 8192);

    uint8_t pos = isFront ? OHOS_CAMERA_POSITION_FRONT : OHOS_CAMERA_POSITION_BACK;
    meta->addEntry(OHOS_ABILITY_CAMERA_POSITION, &pos, 1);

    uint8_t camType = OHOS_CAMERA_TYPE_WIDE_ANGLE;
    meta->addEntry(OHOS_ABILITY_CAMERA_TYPE, &camType, 1);

    uint8_t connType = OHOS_CAMERA_CONNECTION_TYPE_BUILTIN;
    meta->addEntry(OHOS_ABILITY_CAMERA_CONNECTION_TYPE, &connType, 1);

    // Standard OHOS sensor orientation: rear = 90 deg, front = 270 deg
    // Matches CameraApp GetPreviewRotation(270) in landscape -> 0 deg (GRAPHIC_ROTATE_NONE / GRAPHIC_FLIP_H)
    int32_t orientation = isFront ? 270 : 90;
    meta->addEntry(OHOS_SENSOR_ORIENTATION, &orientation, 1);

    int32_t basicCfg[] = {
        OHOS_CAMERA_FORMAT_RGBA_8888, 640, 360,
        OHOS_CAMERA_FORMAT_RGBA_8888, 640, 480,
        OHOS_CAMERA_FORMAT_RGBA_8888, 1088, 1088,
        OHOS_CAMERA_FORMAT_RGBA_8888, 1280, 592,
        OHOS_CAMERA_FORMAT_RGBA_8888, 1280, 720,
        OHOS_CAMERA_FORMAT_RGBA_8888, 1280, 960,
        OHOS_CAMERA_FORMAT_RGBA_8888, 1600, 1200,
        OHOS_CAMERA_FORMAT_RGBA_8888, 1920, 1080,
        OHOS_CAMERA_FORMAT_RGBA_8888, 2336, 1080,
        OHOS_CAMERA_FORMAT_RGBA_8888, 3840, 2160,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 640, 360,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 640, 480,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1088, 1088,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1280, 592,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1280, 720,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1280, 960,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1600, 1200,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 1920, 1080,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 2336, 1080,
        OHOS_CAMERA_FORMAT_YCRCB_420_SP, 3840, 2160,
        OHOS_CAMERA_FORMAT_JPEG, 640, 360,
        OHOS_CAMERA_FORMAT_JPEG, 640, 480,
        OHOS_CAMERA_FORMAT_JPEG, 1280, 720,
        OHOS_CAMERA_FORMAT_JPEG, 1280, 960,
        OHOS_CAMERA_FORMAT_JPEG, 1600, 1200,
        OHOS_CAMERA_FORMAT_JPEG, 1920, 1080,
        OHOS_CAMERA_FORMAT_JPEG, 2336, 1080,
        OHOS_CAMERA_FORMAT_JPEG, 3072, 3072,
        OHOS_CAMERA_FORMAT_JPEG, 3120, 3120,
        OHOS_CAMERA_FORMAT_JPEG, 3264, 2448,
        OHOS_CAMERA_FORMAT_JPEG, 3840, 2160,
        OHOS_CAMERA_FORMAT_JPEG, 4096, 1888,
        OHOS_CAMERA_FORMAT_JPEG, 4096, 2304,
        OHOS_CAMERA_FORMAT_JPEG, 4096, 3072,
        OHOS_CAMERA_FORMAT_JPEG, 4160, 1920,
    };
    meta->addEntry(OHOS_ABILITY_STREAM_AVAILABLE_BASIC_CONFIGURATIONS,
                   basicCfg, sizeof(basicCfg) / sizeof(basicCfg[0]));

    int32_t fpsRanges[] = { 15, 30, 30, 30 };
    meta->addEntry(OHOS_ABILITY_FPS_RANGES, fpsRanges, 4);

    int32_t activeArray[] = { 0, 0, isFront ? 3264 : 4208, isFront ? 2448 : 3120 };
    meta->addEntry(OHOS_SENSOR_INFO_ACTIVE_ARRAY_SIZE, activeArray, 4);

    int32_t pixelArray[] = { isFront ? 3264 : 4208, isFront ? 2448 : 3120 };
    meta->addEntry(OHOS_SENSOR_INFO_PIXEL_ARRAY_SIZE, pixelArray, 2);

    float physicalSize[] = { 4.8f, 3.6f };
    meta->addEntry(OHOS_SENSOR_INFO_PHYSICAL_SIZE, physicalSize, 2);

    float focalLen = 24.0f;
    meta->addEntry(OHOS_ABILITY_FOCAL_LENGTH, &focalLen, 1);

    int32_t eqFocus[] = { 100, 24 };
    meta->addEntry(OHOS_ABILITY_EQUIVALENT_FOCUS, eqFocus, 2);

    uint8_t aeModes[] = { OHOS_CAMERA_AE_MODE_ON };
    meta->addEntry(OHOS_CONTROL_AE_AVAILABLE_MODES, aeModes, 1);

    int32_t aeCompRange[] = { -6, 6 };
    meta->addEntry(OHOS_ABILITY_AE_COMPENSATION_RANGE, aeCompRange, 2);

    camera_rational_t aeCompStep = { 1, 3 };
    meta->addEntry(OHOS_ABILITY_AE_COMPENSATION_STEP, &aeCompStep, 1);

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
    meta->addEntry(OHOS_CONTROL_AF_AVAILABLE_MODES, focusModes, sizeof(focusModes));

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

    int32_t sceneZoomCap[] = {
        0, 100, 400,
        1, 100, 400,
        2, 100, 400,
    };
    meta->addEntry(OHOS_ABILITY_SCENE_ZOOM_CAP, sceneZoomCap, sizeof(sceneZoomCap) / sizeof(sceneZoomCap[0]));

    int32_t jpegMaxSize = 16 * 1024 * 1024;
    meta->addEntry(OHOS_JPEG_MAX_SIZE, &jpegMaxSize, 1);

    int32_t thumbSizes[] = { 0, 0, 320, 240 };
    meta->addEntry(OHOS_JPEG_AVAILABLE_THUMBNAIL_SIZES, thumbSizes, 4);

    std::vector<uint8_t> vec;
    MetadataUtils::ConvertMetadataToVec(meta, vec);
    return vec;
}

} // namespace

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
                            const Sm8850CameraHwInfo &hw,
                            const sptr<IStreamOperatorVdiCallback> &cb)
        : cameraId_(cameraId), isFront_(isFront), hw_(hw), callback_(cb) {}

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
        std::lock_guard<std::mutex> slk(spectraMu_);
        if (spectra_) {
            spectra_->Stop();
            spectra_.reset();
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
        bool anyRemaining = false;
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
            anyRemaining = !streams_.empty();
        }
        for (auto &st : removed) {
            if (st->worker.joinable()) {
                st->worker.join();
            }
        }
        if (!anyRemaining) {
            std::lock_guard<std::mutex> slk(spectraMu_);
            if (spectra_) {
                spectra_->Stop();
                spectra_.reset();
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
            attr.overrideFormat_ = (kv.second->info.intent_ == PREVIEW) ? 12 : kv.second->info.format_;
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

    void SetAeBias(float ev)
    {
        aeBiasEv_.store(ev);
        std::lock_guard<std::mutex> slk(spectraMu_);
        if (spectra_) {
            spectra_->SetAeBias(ev);
        }
    }

    void SetZoomRatio(float z)
    {
        zoomRatio_.store(z);
        std::lock_guard<std::mutex> slk(spectraMu_);
        if (spectra_) {
            spectra_->SetZoomRatio(z);
        }
    }

    std::shared_ptr<Sm8850SpectraCamera> EnsureSpectraStarted()
    {
        std::lock_guard<std::mutex> slk(spectraMu_);
        if (!spectra_) {
            auto cam = std::make_shared<Sm8850SpectraCamera>(isFront_, hw_);
            cam->SetAeBias(aeBiasEv_.load());
            cam->SetZoomRatio(zoomRatio_.load());
            if (cam->Start()) {
                spectra_ = cam;
            } else {
                HDF_LOGE("SM8850 Spectra failed to start for %{public}s", cameraId_.c_str());
            }
        }
        return spectra_;
    }

    static void RotateRgb24(const std::vector<uint8_t> &src, int srcW, int srcH,
                            int rotCwDeg, std::vector<uint8_t> &dst, int &dstW, int &dstH)
    {
        int deg = ((rotCwDeg % 360) + 360) % 360;
        if (deg == 90) {
            dstW = srcH;
            dstH = srcW;
            dst.resize(src.size());
            for (int y = 0; y < srcH; y++) {
                const uint8_t *sRow = src.data() + static_cast<size_t>(y) * srcW * 3;
                int dx = srcH - 1 - y;
                for (int x = 0; x < srcW; x++) {
                    uint8_t *dPx = dst.data() + (static_cast<size_t>(x) * dstW + dx) * 3;
                    dPx[0] = sRow[x * 3 + 0];
                    dPx[1] = sRow[x * 3 + 1];
                    dPx[2] = sRow[x * 3 + 2];
                }
            }
        } else if (deg == 270) {
            dstW = srcH;
            dstH = srcW;
            dst.resize(src.size());
            for (int y = 0; y < srcH; y++) {
                const uint8_t *sRow = src.data() + static_cast<size_t>(y) * srcW * 3;
                int dx = y;
                for (int x = 0; x < srcW; x++) {
                    int dy = srcW - 1 - x;
                    uint8_t *dPx = dst.data() + (static_cast<size_t>(dy) * dstW + dx) * 3;
                    dPx[0] = sRow[x * 3 + 0];
                    dPx[1] = sRow[x * 3 + 1];
                    dPx[2] = sRow[x * 3 + 2];
                }
            }
        } else if (deg == 180) {
            dstW = srcW;
            dstH = srcH;
            dst.resize(src.size());
            for (int y = 0; y < srcH; y++) {
                const uint8_t *sRow = src.data() + static_cast<size_t>(y) * srcW * 3;
                uint8_t *dRow = dst.data() + static_cast<size_t>(srcH - 1 - y) * srcW * 3;
                for (int x = 0; x < srcW; x++) {
                    int dx = srcW - 1 - x;
                    dRow[dx * 3 + 0] = sRow[x * 3 + 0];
                    dRow[dx * 3 + 1] = sRow[x * 3 + 1];
                    dRow[dx * 3 + 2] = sRow[x * 3 + 2];
                }
            }
        } else {
            dstW = srcW;
            dstH = srcH;
            dst = src;
        }
    }

    void PushOneFrame(const std::shared_ptr<StreamState> &st, int32_t captureId,
                      const std::shared_ptr<Sm8850SpectraCamera> &cam, uint64_t &lastSeq,
                      int32_t jpegRotation = 0, bool captureMirror = false, int jpegQuality = 88)
    {
        if (!st->producer) {
            return;
        }
        bool isJpeg = (st->info.encodeType_ == ENCODE_TYPE_JPEG || st->info.intent_ == STILL_CAPTURE);

        std::vector<uint8_t> raw;
        float awbR = 1.2f, awbB = 1.35f, swGain = 1.0f;
        bool hasRealFrame = false;
        if (cam) {
            hasRealFrame = cam->GetLatestFrameCopy(raw, lastSeq, awbR, awbB, swGain, isJpeg ? 1000 : 120);
        }
        if (!hasRealFrame) {
            return;
        }

        OHOS::BufferRequestConfig reqCfg {};
        reqCfg.width = st->info.width_ > 0 ? st->info.width_ : 1280;
        reqCfg.height = st->info.height_ > 0 ? st->info.height_ : 720;
        reqCfg.strideAlignment = 64;
        reqCfg.format = isJpeg ? st->info.format_ : 12; // PIXEL_FMT_RGBA_8888 for direct Turnip RenderService sampling
        reqCfg.usage = BUFFER_USAGE_CPU_READ | BUFFER_USAGE_CPU_WRITE | BUFFER_USAGE_MEM_DMA;
        reqCfg.timeout = 0;

        sptr<OHOS::SurfaceBuffer> sb = nullptr;
        int32_t fence = -1;
        OHOS::GSError reqErr = st->producer->RequestBuffer(sb, fence, reqCfg);
        if (reqErr != OHOS::SURFACE_ERROR_OK || !sb) {
            HDF_LOGE("SM8850 Camera %{public}s RequestBuffer failed err=%{public}d fmt=%{public}d %{public}dx%{public}d isJpeg=%{public}d",
                     cameraId_.c_str(), static_cast<int>(reqErr), reqCfg.format, reqCfg.width, reqCfg.height, isJpeg);
            return;
        }

        auto nowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();

        if (isJpeg) {
            int jw = reqCfg.width;
            int jh = reqCfg.height;
            std::vector<uint8_t> rgb24(static_cast<size_t>(jw) * jh * 3);
            cam->DemosaicToBuffer(raw.data(), rgb24.data(), static_cast<uint32_t>(rgb24.size()),
                                  jw, jh, jw * 3, -1, awbR, awbB, swGain, captureMirror);
            std::vector<uint8_t> rotRgb;
            const uint8_t *encPtr = rgb24.data();
            int outW = jw;
            int outH = jh;
            int normRot = ((jpegRotation % 360) + 360) % 360;
            if (normRot != 0) {
                RotateRgb24(rgb24, jw, jh, normRot, rotRgb, outW, outH);
                encPtr = rotRgb.data();
            }
            std::vector<uint8_t> jpeg;
            Sm8850JpegEncoder::EncodeRgb24(encPtr, outW, outH, jpeg, jpegQuality);
            uint32_t copyLen = static_cast<uint32_t>(std::min(jpeg.size(), static_cast<size_t>(sb->GetSize())));
            if (sb->GetVirAddr() && copyLen > 0) {
                memcpy(sb->GetVirAddr(), jpeg.data(), copyLen);
            }
            int64_t imgId = nextImageId_.fetch_add(1);
            if (sb->GetExtraData()) {
                sb->GetExtraData()->ExtraSet(OHOS::Camera::dataSize, static_cast<int32_t>(copyLen));
                sb->GetExtraData()->ExtraSet(OHOS::Camera::timeStamp, static_cast<int64_t>(nowNs));
                sb->GetExtraData()->ExtraSet(OHOS::Camera::streamId, st->info.streamId_);
                sb->GetExtraData()->ExtraSet(OHOS::Camera::captureId, captureId);
                sb->GetExtraData()->ExtraSet(OHOS::Camera::dataWidth, outW);
                sb->GetExtraData()->ExtraSet(OHOS::Camera::dataHeight, outH);
                sb->GetExtraData()->ExtraSet(OHOS::Camera::deferredImageFormat, static_cast<int32_t>(1)); // PhotoFormat::JPG
                sb->GetExtraData()->ExtraSet(OHOS::Camera::isDegradedImage, static_cast<int32_t>(0));
                sb->GetExtraData()->ExtraSet(OHOS::Camera::imageCount, static_cast<int32_t>(1));
                sb->GetExtraData()->ExtraSet(OHOS::Camera::imageId, imgId);
                sb->GetExtraData()->ExtraSet(OHOS::Camera::burstSequenceId, static_cast<int32_t>(-1));
                sb->GetExtraData()->ExtraSet(OHOS::Camera::deferredProcessingType, static_cast<int32_t>(0));
            }
            HDF_LOGI("SM8850 Camera %{public}s captured JPEG %{public}dx%{public}d rot=%{public}d mirror=%{public}d (%{public}u bytes, buf=%{public}u)",
                     cameraId_.c_str(), outW, outH, normRot, captureMirror, copyLen, sb->GetSize());
        } else {
            cam->DemosaicToBuffer(raw.data(), static_cast<uint8_t *>(sb->GetVirAddr()), sb->GetSize(),
                                  sb->GetWidth(), sb->GetHeight(), sb->GetStride(), sb->GetFormat(),
                                  awbR, awbB, swGain, isFront_);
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
        int32_t jpegRotation = 0;
        bool captureMirror = isFront_;
        int jpegQuality = 88;
        if (!isStreaming && !info.captureSetting_.empty()) {
            std::shared_ptr<CameraMetadata> meta;
            MetadataUtils::ConvertVecToMetadata(info.captureSetting_, meta);
            if (meta && meta->get()) {
                camera_metadata_item_t item {};
                if (FindCameraMetadataItem(meta->get(), OHOS_JPEG_ORIENTATION, &item) == CAM_META_SUCCESS && item.count > 0) {
                    jpegRotation = item.data.i32[0];
                }
                if (isFront_ &&
                    FindCameraMetadataItem(meta->get(), OHOS_CONTROL_CAPTURE_MIRROR, &item) == CAM_META_SUCCESS &&
                    item.count > 0) {
                    captureMirror = (item.data.u8[0] == OHOS_CAMERA_MIRROR_ON);
                }
                if (FindCameraMetadataItem(meta->get(), OHOS_JPEG_QUALITY, &item) == CAM_META_SUCCESS && item.count > 0) {
                    uint8_t q = item.data.u8[0];
                    jpegQuality = (q == OHOS_CAMERA_JPEG_LEVEL_HIGH) ? 92 : ((q == OHOS_CAMERA_JPEG_LEVEL_LOW) ? 75 : 86);
                }
            }
            if (!isFront_) {
                captureMirror = false;
                jpegRotation = (jpegRotation + 180) % 360;
            }
            HDF_LOGI("SM8850 Camera %{public}s Capture(still) id=%{public}d rot=%{public}d mirror=%{public}d q=%{public}d",
                     cameraId_.c_str(), captureId, jpegRotation, captureMirror, jpegQuality);
        }

        if (callback_) {
            callback_->OnCaptureStarted(captureId, info.streamIds_);
        }
        auto cam = EnsureSpectraStarted();
        std::vector<std::pair<int32_t, std::shared_ptr<StreamState>>> stillTargets;
        {
            std::lock_guard<std::mutex> lk(mu_);
            for (int32_t sid : info.streamIds_) {
                auto it = streams_.find(sid);
                if (it == streams_.end()) {
                    continue;
                }
                auto st = it->second;
                st->activeCaptureId = captureId;
                if (!isStreaming) {
                    stillTargets.push_back({ sid, st });
                } else {
                    st->streaming = false;
                    if (st->worker.joinable()) {
                        st->worker.join();
                    }
                    st->streaming = true;
                    st->frameCount = 0;
                    st->worker = std::thread([this, st, captureId, cam]() {
                        uint64_t lastSeq = 0;
                        while (st->streaming.load()) {
                            PushOneFrame(st, captureId, cam, lastSeq);
                        }
                    });
                }
            }
        }
        if (!stillTargets.empty()) {
            bool enableShutter = info.enableShutterCallback_;
            sptr<Sm8850StreamOperatorVdi> self(this);
            std::thread([self, stillTargets, captureId, cam, enableShutter, jpegRotation, captureMirror, jpegQuality]() {
                for (const auto &p : stillTargets) {
                    int32_t sid = p.first;
                    auto st = p.second;
                    if (self->callback_ && enableShutter) {
                        auto ts = static_cast<uint64_t>(
                            std::chrono::duration_cast<std::chrono::nanoseconds>(
                                std::chrono::steady_clock::now().time_since_epoch()).count());
                        self->callback_->OnFrameShutter(captureId, { sid }, ts);
                    }
                    uint64_t seq = 0;
                    self->PushOneFrame(st, captureId, cam, seq, jpegRotation, captureMirror, jpegQuality);
                    if (self->callback_) {
                        VdiCaptureEndedInfo endInfo {};
                        endInfo.streamId_ = sid;
                        endInfo.frameCount_ = 1;
                        self->callback_->OnCaptureEnded(captureId, { endInfo });
                    }
                }
            }).detach();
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
    Sm8850CameraHwInfo hw_;
    sptr<IStreamOperatorVdiCallback> callback_;
    std::mutex mu_;
    std::map<int32_t, std::shared_ptr<StreamState>> streams_;
    std::mutex spectraMu_;
    std::shared_ptr<Sm8850SpectraCamera> spectra_;
    std::atomic<float> aeBiasEv_ { 0.0f };
    std::atomic<float> zoomRatio_ { 1.0f };
    std::atomic<int64_t> nextImageId_ { 1 };
};

class Sm8850CameraDeviceVdi : public ICameraDeviceVdi {
public:
    Sm8850CameraDeviceVdi(const std::string &cameraId, bool isFront,
                          const Sm8850CameraHwInfo &hw,
                          const sptr<ICameraDeviceVdiCallback> &cb)
        : cameraId_(cameraId), isFront_(isFront), hw_(hw), callback_(cb),
          alive_(std::make_shared<std::atomic<bool>>(true)) {}

    ~Sm8850CameraDeviceVdi() override
    {
        Close();
    }

    int32_t GetStreamOperator(const sptr<IStreamOperatorVdiCallback> &callbackObj,
                              sptr<IStreamOperatorVdi> &streamOperator) override
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!streamOp_) {
            streamOp_ = new (std::nothrow) Sm8850StreamOperatorVdi(cameraId_, isFront_, hw_, callbackObj);
        }
        streamOperator = streamOp_;
        return streamOperator ? VDI_OK : static_cast<int32_t>(INSUFFICIENT_RESOURCES);
    }

    void Emit3AResult(uint8_t focusMode, uint8_t focusState, uint8_t exposureState)
    {
        sptr<ICameraDeviceVdiCallback> cb;
        {
            std::lock_guard<std::mutex> lk(mu_);
            cb = callback_;
        }
        if (!cb) {
            return;
        }
        auto resMeta = std::make_shared<CameraMetadata>(16, 256);
        resMeta->addEntry(OHOS_CONTROL_FOCUS_MODE, &focusMode, 1);
        resMeta->addEntry(OHOS_CONTROL_FOCUS_STATE, &focusState, 1);
        resMeta->addEntry(OHOS_CONTROL_EXPOSURE_STATE, &exposureState, 1);
        std::vector<uint8_t> vec;
        MetadataUtils::ConvertMetadataToVec(resMeta, vec);
        auto ts = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
        cb->OnResult(ts, vec);
    }

    int32_t UpdateSettings(const std::vector<uint8_t> &settings) override
    {
        if (settings.empty()) {
            return VDI_OK;
        }
        std::shared_ptr<CameraMetadata> meta;
        MetadataUtils::ConvertVecToMetadata(settings, meta);
        if (!meta || !meta->get()) {
            return VDI_OK;
        }
        bool triggerFocus = false;
        uint8_t fMode = focusMode_;
        sptr<Sm8850StreamOperatorVdi> op;
        {
            std::lock_guard<std::mutex> lk(mu_);
            op = streamOp_;
            camera_metadata_item_t item {};
            if (FindCameraMetadataItem(meta->get(), OHOS_CONTROL_FOCUS_MODE, &item) == CAM_META_SUCCESS && item.count > 0) {
                focusMode_ = item.data.u8[0];
                fMode = focusMode_;
                triggerFocus = true;
            }
            if (FindCameraMetadataItem(meta->get(), OHOS_CONTROL_AF_REGIONS, &item) == CAM_META_SUCCESS && item.count > 0) {
                triggerFocus = true;
            }
            if (FindCameraMetadataItem(meta->get(), OHOS_CONTROL_AE_EXPOSURE_COMPENSATION, &item) == CAM_META_SUCCESS && item.count > 0) {
                int32_t comp = item.data.i32[0];
                if (op) {
                    op->SetAeBias(static_cast<float>(comp) / 3.0f);
                }
                triggerFocus = true;
            }
            if (FindCameraMetadataItem(meta->get(), OHOS_CONTROL_ZOOM_RATIO, &item) == CAM_META_SUCCESS && item.count > 0) {
                if (op) {
                    op->SetZoomRatio(item.data.f[0]);
                }
            }
        }
        if (triggerFocus) {
            Emit3AResult(fMode, OHOS_CAMERA_FOCUS_STATE_SCAN, OHOS_CAMERA_EXPOSURE_STATE_SCAN);
            auto alive = alive_;
            sptr<Sm8850CameraDeviceVdi> self(this);
            std::thread([self, alive, fMode]() {
                usleep(60000);
                if (alive->load()) {
                    self->Emit3AResult(fMode, OHOS_CAMERA_FOCUS_STATE_FOCUSED, OHOS_CAMERA_EXPOSURE_STATE_CONVERGED);
                }
            }).detach();
        }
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
        alive_->store(false);
        sptr<Sm8850StreamOperatorVdi> op;
        {
            std::lock_guard<std::mutex> lk(mu_);
            op = streamOp_;
            streamOp_ = nullptr;
            callback_ = nullptr;
        }
        if (op) {
            op->StopAllStreams();
        }
        return VDI_OK;
    }

private:
    std::string cameraId_;
    bool isFront_ = false;
    Sm8850CameraHwInfo hw_;
    sptr<ICameraDeviceVdiCallback> callback_;
    std::shared_ptr<std::atomic<bool>> alive_;
    std::mutex mu_;
    sptr<Sm8850StreamOperatorVdi> streamOp_;
    std::vector<int32_t> enabledResults_;
    uint8_t focusMode_ = OHOS_CAMERA_FOCUS_MODE_CONTINUOUS_AUTO;
};

class Sm8850CameraHostVdi : public ICameraHostVdi {
public:
    Sm8850CameraHostVdi() = default;
    ~Sm8850CameraHostVdi() override
    {
        if (flashlightOn_ && !hw_.flashLedPath.empty()) {
            WriteSysfsInt(hw_.flashLedPath, 0);
            flashlightOn_ = false;
        }
        CloseAllCameras();
    }

    void Init()
    {
        hw_ = ProbeSm8850CameraHw();
        abilities_["lcam001"] = BuildCameraAbilityVec(false, hw_); // Rear SC1320CS 13MP
        if (hw_.sensorCount >= 2 || hw_.hasCamReqMgr) {
            abilities_["lcam002"] = BuildCameraAbilityVec(true, hw_); // Front SC820CS 8MP
        }
        HDF_LOGI("SM8850 CameraHostVdi initialized with %{public}zu physical cameras", abilities_.size());
    }

    int32_t SetCallback(const sptr<ICameraHostVdiCallback> &callbackObj) override
    {
        {
            std::lock_guard<std::mutex> lk(mu_);
            callback_ = callbackObj;
        }
        if (callbackObj && hw_.hasFlash && !hw_.flashLedPath.empty()) {
            callbackObj->OnFlashlightStatus("lcam001", flashlightOn_ ? FLASHLIGHT_ON : FLASHLIGHT_OFF);
        }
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
        // Close any previously open camera device first so IFE-LITE & sensor cleanly hand off
        for (auto &kv : openDevices_) {
            if (kv.second) {
                kv.second->Close();
            }
        }
        openDevices_.clear();

        if (flashlightOn_ && !hw_.flashLedPath.empty()) {
            WriteSysfsInt(hw_.flashLedPath, 0);
            flashlightOn_ = false;
            if (callback_) {
                callback_->OnFlashlightStatus("lcam001", FLASHLIGHT_OFF);
            }
        }
        bool isFront = (cameraId == "lcam002");
        auto dev = new (std::nothrow) Sm8850CameraDeviceVdi(cameraId, isFront, hw_, callbackObj);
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
        sptr<ICameraHostVdiCallback> cb;
        std::string ledPath;
        int torchVal = 0;
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (abilities_.find(cameraId) == abilities_.end()) {
                return INVALID_ARGUMENT;
            }
            if (!hw_.hasFlash || hw_.flashLedPath.empty() || cameraId == "lcam002") {
                return METHOD_NOT_SUPPORTED;
            }
            if (!openDevices_.empty()) {
                HDF_LOGW("SM8850 SetFlashlight rejected while camera is open");
                return METHOD_NOT_SUPPORTED;
            }
            ledPath = hw_.flashLedPath;
            torchVal = isEnable ? std::max(1, hw_.flashMaxBrightness / 2) : 0;
            if (!WriteSysfsInt(ledPath, torchVal)) {
                return DEVICE_ERROR;
            }
            flashlightOn_ = isEnable;
            cb = callback_;
        }
        HDF_LOGI("SM8850 SetFlashlight %{public}s enable=%{public}d led=%{public}s val=%{public}d",
                 cameraId.c_str(), isEnable, ledPath.c_str(), torchVal);
        if (cb) {
            cb->OnFlashlightStatus(cameraId, isEnable ? FLASHLIGHT_ON : FLASHLIGHT_OFF);
        }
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
    bool flashlightOn_ = false;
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
