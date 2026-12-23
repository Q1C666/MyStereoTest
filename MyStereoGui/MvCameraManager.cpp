// =====================================================================
//  MvCameraManager.cpp —— 海康 MVS 工业相机枚举与单通道取流/调参实现
// =====================================================================

#include "MvCameraManager.h"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>

namespace {

// 确保 MVS SDK 全局初始化一次并在进程退出时统一反初始化
class MvsSdkGuard {
public:
    static bool ensureInitialized(std::string& errorMsg) {
        if (!isMvCameraRuntimeAvailable()) {
            errorMsg = "未检测到海康 MVS 运行库 (MvCameraControl.dll)，请先安装海康官方 MVS 客户端";
            return false;
        }
        static MvsSdkGuard instance;
        if (!instance.ok_) {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "MVS SDK 初始化失败 (0x%08X)",
                          static_cast<unsigned int>(instance.initRet_));
            errorMsg = buf;
            return false;
        }
        return true;
    }

private:
    MvsSdkGuard() {
        initRet_ = MV_CC_Initialize();
        ok_ = (initRet_ == MV_OK);
    }

    ~MvsSdkGuard() {
        if (ok_) {
            MV_CC_Finalize();
        }
    }

    int initRet_ = MV_OK;
    bool ok_ = false;
};

template <size_t N>
std::string fixedCharToString(const unsigned char (&arr)[N]) {
    const char* ptr = reinterpret_cast<const char*>(arr);
    return std::string(ptr, strnlen(ptr, N));
}

std::string formatIpv4(unsigned int ip) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u",
                  (ip >> 24) & 0xFFu,
                  (ip >> 16) & 0xFFu,
                  (ip >> 8) & 0xFFu,
                  ip & 0xFFu);
    return std::string(buf);
}

std::string formatMvError(const char* action, int ret) {
    if (ret == static_cast<int>(MV_E_ACCESS_DENIED) || ret == static_cast<int>(MV_E_BUSY)) {
        return std::string(action) + "：相机已被占用（请先在海康 MVS 客户端中断开或关闭 MVS）";
    }
    if (ret == static_cast<int>(MV_E_NETER)) {
        return std::string(action) + "：网络通信异常（请检查网线与网卡网段设置）";
    }
    char buf[160];
    std::snprintf(buf, sizeof(buf), "%s失败 (错误码 0x%08X)", action, static_cast<unsigned int>(ret));
    return std::string(buf);
}

}  // namespace

bool isMvCameraRuntimeAvailable() {
    static const bool kAvailable = []() {
        HMODULE mod = LoadLibraryW(L"MvCameraControl.dll");
        if (mod) {
            FreeLibrary(mod);
            return true;
        }
        return false;
    }();
    return kAvailable;
}

std::string MvDeviceInfo::displayLabel() const {
    std::string label = modelName.empty() ? "Hikrobot Camera" : modelName;
    if (!serialNumber.empty()) {
        label += " (" + serialNumber + ")";
    }
    if (!ipAddress.empty()) {
        label += " [" + ipAddress + "]";
    }
    if (!userDefinedName.empty()) {
        label += " - " + userDefinedName;
    }
    return label;
}

bool enumerateMvDevices(std::vector<MvDeviceInfo>& outDevices, std::string& errorMsg) {
    outDevices.clear();
    if (!MvsSdkGuard::ensureInitialized(errorMsg)) {
        return false;
    }

    MV_CC_DEVICE_INFO_LIST devList{};
    const int ret = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &devList);
    if (ret != MV_OK) {
        errorMsg = formatMvError("枚举 MVS 设备", ret);
        return false;
    }

    outDevices.reserve(devList.nDeviceNum);
    for (unsigned int i = 0; i < devList.nDeviceNum; ++i) {
        const MV_CC_DEVICE_INFO* raw = devList.pDeviceInfo[i];
        if (!raw) {
            continue;
        }

        MvDeviceInfo item;
        item.rawInfo = *raw;
        if (raw->nTLayerType == MV_GIGE_DEVICE) {
            item.isGigE = true;
            item.serialNumber = fixedCharToString(raw->SpecialInfo.stGigEInfo.chSerialNumber);
            item.modelName = fixedCharToString(raw->SpecialInfo.stGigEInfo.chModelName);
            item.userDefinedName = fixedCharToString(raw->SpecialInfo.stGigEInfo.chUserDefinedName);
            item.ipAddress = formatIpv4(raw->SpecialInfo.stGigEInfo.nCurrentIp);
        } else if (raw->nTLayerType == MV_USB_DEVICE) {
            item.isGigE = false;
            item.serialNumber = fixedCharToString(raw->SpecialInfo.stUsb3VInfo.chSerialNumber);
            item.modelName = fixedCharToString(raw->SpecialInfo.stUsb3VInfo.chModelName);
            item.userDefinedName = fixedCharToString(raw->SpecialInfo.stUsb3VInfo.chUserDefinedName);
            item.ipAddress = "USB";
        } else {
            continue;
        }
        outDevices.push_back(std::move(item));
    }

    std::sort(outDevices.begin(), outDevices.end(),
              [](const MvDeviceInfo& a, const MvDeviceInfo& b) {
                  return a.serialNumber < b.serialNumber;
              });
    return true;
}

MvCameraChannel::~MvCameraChannel() {
    close();
}

bool MvCameraChannel::openAndStart(const MvDeviceInfo& dev, double fpsCap, std::string& errorMsg) {
    close();
    if (!MvsSdkGuard::ensureInitialized(errorMsg)) {
        return false;
    }

    void* newHandle = nullptr;
    int ret = MV_CC_CreateHandle(&newHandle, &dev.rawInfo);
    if (ret != MV_OK || !newHandle) {
        errorMsg = formatMvError("创建相机句柄", ret);
        return false;
    }

    ret = MV_CC_OpenDevice(newHandle, MV_ACCESS_Exclusive, 0);
    if (ret != MV_OK) {
        MV_CC_DestroyHandle(newHandle);
        errorMsg = formatMvError("打开相机", ret);
        return false;
    }

    // 以下均为预览默认优化配置，个别节点若机型不支持则跳过，不阻塞开流
    MV_CC_SetEnumValueByString(newHandle, "TriggerMode", "Off");
    if (dev.isGigE) {
        const int pktSize = MV_CC_GetOptimalPacketSize(newHandle);
        if (pktSize > 0) {
            MV_CC_SetIntValueEx(newHandle, "GevSCPSPacketSize", static_cast<int64_t>(pktSize));
        }
    }
    MV_CC_SetGrabStrategy(newHandle, MV_GrabStrategy_LatestImagesOnly);

    {
        std::lock_guard<std::mutex> lock(paramMutex_);
        handle_ = newHandle;
        isGigE_ = dev.isGigE;
        serialNumber_ = dev.serialNumber;
        std::string ignoreErr;
        applyFrameRateLimitUnlocked(fpsCap, ignoreErr);
    }

    {
        std::lock_guard<std::mutex> lock(frameMutex_);
        latestRawBgr_.release();
        latestPreviewRgb_.release();
        previewSeq_ = 0;
        stats_ = MvChannelStats{};
    }

    ret = MV_CC_StartGrabbing(newHandle);
    if (ret != MV_OK) {
        close();
        errorMsg = formatMvError("启动取流", ret);
        return false;
    }

    running_.store(true);
    grabThread_ = std::thread(&MvCameraChannel::grabLoop, this);
    return true;
}

void MvCameraChannel::close() {
    running_.store(false);
    if (grabThread_.joinable()) {
        grabThread_.join();
    }

    {
        std::lock_guard<std::mutex> lock(paramMutex_);
        if (handle_) {
            MV_CC_StopGrabbing(handle_);
            MV_CC_CloseDevice(handle_);
            MV_CC_DestroyHandle(handle_);
            handle_ = nullptr;
        }
        isGigE_ = false;
        serialNumber_.clear();
    }

    {
        std::lock_guard<std::mutex> lock(frameMutex_);
        latestRawBgr_.release();
        latestPreviewRgb_.release();
    }
}

void MvCameraChannel::grabLoop() {
    using Clock = std::chrono::steady_clock;
    auto windowStart = Clock::now();
    auto lastFrameTime = windowStart;
    bool hasReceivedFrame = false;
    uint64_t windowFrames = 0;
    double measuredFps = 0.0;
    uint64_t totalFrames = 0;
    uint64_t totalLostPackets = 0;
    int throwFrames = 0;

    while (running_.load()) {
        MV_FRAME_OUT frameOut{};
        const int ret = MV_CC_GetImageBuffer(handle_, &frameOut, 500);
        if (ret == static_cast<int>(MV_E_NODATA)) {
            if (hasReceivedFrame && measuredFps > 0.0) {
                const auto now = Clock::now();
                if (std::chrono::duration<double>(now - lastFrameTime).count() >= 2.0) {
                    measuredFps = 0.0;
                    windowFrames = 0;
                    windowStart = now;
                    std::lock_guard<std::mutex> lock(frameMutex_);
                    stats_.measuredFps = 0.0;
                }
            }
            continue;
        }
        if (ret != MV_OK) {
            {
                std::lock_guard<std::mutex> lock(frameMutex_);
                stats_.lastError = formatMvError("获取图像", ret);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }

        const unsigned int w = frameOut.stFrameInfo.nExtendWidth != 0
                                   ? frameOut.stFrameInfo.nExtendWidth
                                   : frameOut.stFrameInfo.nWidth;
        const unsigned int h = frameOut.stFrameInfo.nExtendHeight != 0
                                   ? frameOut.stFrameInfo.nExtendHeight
                                   : frameOut.stFrameInfo.nHeight;
        const size_t frameBytes = frameOut.stFrameInfo.nFrameLenEx != 0
                                      ? static_cast<size_t>(frameOut.stFrameInfo.nFrameLenEx)
                                      : static_cast<size_t>(frameOut.stFrameInfo.nFrameLen);
        totalLostPackets += frameOut.stFrameInfo.nLostPacket;

        cv::Mat rawBgr;
        bool convertedOk = false;
        std::string convErr;

        if (w > 0 && h > 0 && frameOut.pBufAddr != nullptr) {
            const size_t pixelCount = static_cast<size_t>(w) * static_cast<size_t>(h);
            rawBgr.create(static_cast<int>(h), static_cast<int>(w), CV_8UC3);
            if (frameOut.stFrameInfo.enPixelType == PixelType_Gvsp_BGR8_Packed) {
                if (frameBytes >= pixelCount * 3) {
                    std::memcpy(rawBgr.data, frameOut.pBufAddr, pixelCount * 3);
                    convertedOk = true;
                } else {
                    convErr = "图像帧数据不完整（可能发生 GigE 丢包）";
                }
            } else if (frameOut.stFrameInfo.enPixelType == PixelType_Gvsp_Mono8) {
                if (frameBytes >= pixelCount) {
                    const cv::Mat gray(static_cast<int>(h), static_cast<int>(w), CV_8UC1, frameOut.pBufAddr);
                    cv::cvtColor(gray, rawBgr, cv::COLOR_GRAY2BGR);
                    convertedOk = true;
                } else {
                    convErr = "图像帧数据不完整（可能发生 GigE 丢包）";
                }
            } else {
                MV_CC_PIXEL_CONVERT_PARAM_EX convParam{};
                convParam.nWidth = w;
                convParam.nHeight = h;
                convParam.enSrcPixelType = frameOut.stFrameInfo.enPixelType;
                convParam.pSrcData = frameOut.pBufAddr;
                convParam.nSrcDataLen = frameOut.stFrameInfo.nFrameLen;
                convParam.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
                convParam.pDstBuffer = rawBgr.data;
                convParam.nDstBufferSize = static_cast<unsigned int>(rawBgr.total() * rawBgr.elemSize());
                const int convRet = MV_CC_ConvertPixelTypeEx(handle_, &convParam);
                if (convRet == MV_OK) {
                    convertedOk = true;
                } else {
                    convErr = formatMvError("像素格式转换", convRet);
                }
            }
        }

        MV_CC_FreeImageBuffer(handle_, &frameOut);

        if (!convertedOk) {
            if (!convErr.empty()) {
                std::lock_guard<std::mutex> lock(frameMutex_);
                stats_.lastError = convErr;
            }
            continue;
        }

        // 缩放至预览分辨率（最大宽 960）并转 RGB888，减轻 UI 线程缩放压力
        constexpr int kMaxPreviewWidth = 960;
        cv::Mat previewBgr;
        if (rawBgr.cols > kMaxPreviewWidth) {
            const double scale = static_cast<double>(kMaxPreviewWidth) / rawBgr.cols;
            const int targetH = std::max(1, static_cast<int>(rawBgr.rows * scale + 0.5));
            cv::resize(rawBgr, previewBgr, cv::Size(kMaxPreviewWidth, targetH), 0.0, 0.0, cv::INTER_LINEAR);
        } else {
            previewBgr = rawBgr;
        }

        cv::Mat previewRgb;
        cv::cvtColor(previewBgr, previewRgb, cv::COLOR_BGR2RGB);

        ++totalFrames;
        ++windowFrames;
        const auto now = Clock::now();
        lastFrameTime = now;
        hasReceivedFrame = true;
        const double elapsed = std::chrono::duration<double>(now - windowStart).count();
        if (elapsed >= 0.8) {
            measuredFps = static_cast<double>(windowFrames) / elapsed;
            windowFrames = 0;
            windowStart = now;

            if (isGigE_) {
                MV_NETTRANS_INFO netInfo{};
                if (MV_GIGE_GetNetTransInfo(handle_, &netInfo) == MV_OK) {
                    throwFrames = netInfo.nThrowFrameCount;
                }
            }
        }

        {
            std::lock_guard<std::mutex> lock(frameMutex_);
            latestRawBgr_ = std::move(rawBgr);
            latestPreviewRgb_ = std::move(previewRgb);
            ++previewSeq_;
            stats_.width = static_cast<int>(w);
            stats_.height = static_cast<int>(h);
            stats_.measuredFps = measuredFps;
            stats_.frameCount = totalFrames;
            stats_.lostPackets = totalLostPackets;
            stats_.throwFrames = throwFrames;
            stats_.lastError.clear();
        }
    }
}

bool MvCameraChannel::takePreviewIfNewer(uint64_t& inOutSeq,
                                         cv::Mat& outRgb,
                                         MvChannelStats& outStats) const {
    std::lock_guard<std::mutex> lock(frameMutex_);
    outStats = stats_;
    if (previewSeq_ == inOutSeq || latestPreviewRgb_.empty()) {
        return false;
    }
    inOutSeq = previewSeq_;
    outRgb = latestPreviewRgb_;
    return true;
}

bool MvCameraChannel::copyLatestRawBgr(cv::Mat& outBgr) const {
    std::lock_guard<std::mutex> lock(frameMutex_);
    if (latestRawBgr_.empty()) {
        return false;
    }
    outBgr = latestRawBgr_;
    return true;
}

bool MvCameraChannel::readEnumSymbolicUnlocked(const char* key, std::string& outSymbolic) const {
    if (!handle_) {
        return false;
    }
    MVCC_ENUMVALUE enumVal{};
    if (MV_CC_GetEnumValue(handle_, key, &enumVal) != MV_OK) {
        return false;
    }
    MVCC_ENUMENTRY entry{};
    entry.nValue = enumVal.nCurValue;
    if (MV_CC_GetEnumEntrySymbolic(handle_, key, &entry) != MV_OK) {
        return false;
    }
    outSymbolic = std::string(entry.chSymbolic, strnlen(entry.chSymbolic, MV_MAX_SYMBOLIC_LEN));
    return true;
}

bool MvCameraChannel::readParams(MvCameraParams& out) const {
    std::lock_guard<std::mutex> lock(paramMutex_);
    if (!handle_) {
        return false;
    }

    std::string sym;
    if (readEnumSymbolicUnlocked("ExposureAuto", sym)) {
        out.exposureAuto = (sym != "Off");
    }
    MVCC_FLOATVALUE fv{};
    if (MV_CC_GetFloatValue(handle_, "ExposureTime", &fv) == MV_OK) {
        out.hasExposure = true;
        out.exposureUs = fv.fCurValue;
        out.exposureMinUs = std::max(1.0, static_cast<double>(fv.fMin));
        out.exposureMaxUs = std::max(out.exposureMinUs, static_cast<double>(fv.fMax));
    }

    if (readEnumSymbolicUnlocked("GainAuto", sym)) {
        out.gainAuto = (sym != "Off");
    }
    if (MV_CC_GetFloatValue(handle_, "Gain", &fv) == MV_OK) {
        out.hasGain = true;
        out.gainDb = fv.fCurValue;
        out.gainMinDb = fv.fMin;
        out.gainMaxDb = std::max(out.gainMinDb, static_cast<double>(fv.fMax));
    }

    if (MV_CC_GetFloatValue(handle_, "AcquisitionFrameRate", &fv) == MV_OK) {
        out.hasFps = true;
        out.fps = fv.fCurValue;
        out.fpsMin = std::max(0.1, static_cast<double>(fv.fMin));
        out.fpsMax = std::max(out.fpsMin, static_cast<double>(fv.fMax));
    }

    if (readEnumSymbolicUnlocked("BalanceWhiteAuto", sym)) {
        out.hasBalanceWhite = true;
    }
    return true;
}

bool MvCameraChannel::applyFrameRateLimitUnlocked(double fps, std::string& errorMsg) {
    if (!handle_) {
        errorMsg = "相机未连接";
        return false;
    }

    int ret = MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true);
    if (ret != MV_OK) {
        errorMsg = formatMvError("启用帧率控制", ret);
        return false;
    }

    double clamped = std::clamp(fps, 0.1, 120.0);
    MVCC_FLOATVALUE fv{};
    if (MV_CC_GetFloatValue(handle_, "AcquisitionFrameRate", &fv) == MV_OK) {
        clamped = std::clamp(fps, static_cast<double>(fv.fMin), static_cast<double>(fv.fMax));
    }

    ret = MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", static_cast<float>(clamped));
    if (ret != MV_OK) {
        errorMsg = formatMvError("设置帧率上限", ret);
        return false;
    }
    return true;
}

bool MvCameraChannel::setFrameRateLimit(double fps, std::string& errorMsg) {
    std::lock_guard<std::mutex> lock(paramMutex_);
    return applyFrameRateLimitUnlocked(fps, errorMsg);
}

bool MvCameraChannel::setExposureAuto(bool enable, std::string& errorMsg) {
    std::lock_guard<std::mutex> lock(paramMutex_);
    if (!handle_) {
        errorMsg = "相机未连接";
        return false;
    }
    const int ret = MV_CC_SetEnumValueByString(
        handle_, "ExposureAuto", enable ? "Continuous" : "Off");
    if (ret != MV_OK) {
        errorMsg = formatMvError("设置自动曝光", ret);
        return false;
    }
    return true;
}

bool MvCameraChannel::setExposureTimeUs(double us, std::string& errorMsg) {
    std::lock_guard<std::mutex> lock(paramMutex_);
    if (!handle_) {
        errorMsg = "相机未连接";
        return false;
    }
    MV_CC_SetEnumValueByString(handle_, "ExposureAuto", "Off");

    double clamped = us;
    MVCC_FLOATVALUE fv{};
    if (MV_CC_GetFloatValue(handle_, "ExposureTime", &fv) == MV_OK) {
        clamped = std::clamp(us, static_cast<double>(fv.fMin), static_cast<double>(fv.fMax));
    }
    const int ret = MV_CC_SetFloatValue(handle_, "ExposureTime", static_cast<float>(clamped));
    if (ret != MV_OK) {
        errorMsg = formatMvError("设置曝光时间", ret);
        return false;
    }
    return true;
}

bool MvCameraChannel::setGainAuto(bool enable, std::string& errorMsg) {
    std::lock_guard<std::mutex> lock(paramMutex_);
    if (!handle_) {
        errorMsg = "相机未连接";
        return false;
    }
    const int ret = MV_CC_SetEnumValueByString(
        handle_, "GainAuto", enable ? "Continuous" : "Off");
    if (ret != MV_OK) {
        errorMsg = formatMvError("设置自动增益", ret);
        return false;
    }
    return true;
}

bool MvCameraChannel::setGainDb(double db, std::string& errorMsg) {
    std::lock_guard<std::mutex> lock(paramMutex_);
    if (!handle_) {
        errorMsg = "相机未连接";
        return false;
    }
    MV_CC_SetEnumValueByString(handle_, "GainAuto", "Off");

    double clamped = db;
    MVCC_FLOATVALUE fv{};
    if (MV_CC_GetFloatValue(handle_, "Gain", &fv) == MV_OK) {
        clamped = std::clamp(db, static_cast<double>(fv.fMin), static_cast<double>(fv.fMax));
    }
    const int ret = MV_CC_SetFloatValue(handle_, "Gain", static_cast<float>(clamped));
    if (ret != MV_OK) {
        errorMsg = formatMvError("设置增益", ret);
        return false;
    }
    return true;
}

bool MvCameraChannel::triggerWhiteBalanceOnce(std::string& errorMsg) {
    std::lock_guard<std::mutex> lock(paramMutex_);
    if (!handle_) {
        errorMsg = "相机未连接";
        return false;
    }
    const int ret = MV_CC_SetEnumValueByString(handle_, "BalanceWhiteAuto", "Once");
    if (ret != MV_OK) {
        errorMsg = formatMvError("执行一键白平衡", ret);
        return false;
    }
    return true;
}
