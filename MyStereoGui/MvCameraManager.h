#pragma once
// =====================================================================
//  MvCameraManager.h —— 海康 MVS 工业相机枚举与单通道取流/调参封装
//  纯 C++20 + OpenCV + MVS SDK，不依赖 Qt 头文件
// =====================================================================

#pragma warning(disable : 26439 26495 6294 6201)
#include <MvCameraControl.h>
#include <opencv2/core.hpp>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// 枚举到的单台 MVS 相机信息
struct MvDeviceInfo {
    std::string serialNumber;
    std::string modelName;
    std::string userDefinedName;
    std::string ipAddress;
    bool isGigE = false;
    MV_CC_DEVICE_INFO rawInfo{};

    // 生成下拉框展示文本，例如：MV-CS200-10GC (DA4278938) [169.254.18.35]
    std::string displayLabel() const;
};

// 单路相机的实时统计信息
struct MvChannelStats {
    int width = 0;
    int height = 0;
    double measuredFps = 0.0;
    uint64_t frameCount = 0;
    uint64_t lostPackets = 0;
    int throwFrames = 0;
    std::string lastError;
};

// 相机常用参数与有效范围
struct MvCameraParams {
    bool exposureAuto = false;
    double exposureUs = 10000.0;
    double exposureMinUs = 10.0;
    double exposureMaxUs = 1000000.0;

    bool gainAuto = false;
    double gainDb = 0.0;
    double gainMinDb = 0.0;
    double gainMaxDb = 24.0;

    double fps = 2.0;
    double fpsMin = 0.5;
    double fpsMax = 30.0;

    bool hasExposure = false;
    bool hasGain = false;
    bool hasFps = false;
    bool hasBalanceWhite = false;
};

// 检测系统是否安装了海康 MVS 运行库（配合 /DELAYLOAD 支持无 MVS 电脑离线启动）
bool isMvCameraRuntimeAvailable();

// 枚举当前在线的 GigE 与 USB3 海康 MVS 相机（按序列号升序排列）
bool enumerateMvDevices(std::vector<MvDeviceInfo>& outDevices, std::string& errorMsg);

// 单路 MVS 相机控制与后台取流通道
class MvCameraChannel {
public:
    MvCameraChannel() = default;
    ~MvCameraChannel();

    MvCameraChannel(const MvCameraChannel&) = delete;
    MvCameraChannel& operator=(const MvCameraChannel&) = delete;

    // 打开设备、配置 GigE 最佳包长/帧率上限，并启动后台取流线程
    bool openAndStart(const MvDeviceInfo& dev, double fpsCap, std::string& errorMsg);

    // 安全停止后台取流并释放设备句柄
    void close();

    bool isOpen() const { return running_.load(); }
    const std::string& serialNumber() const { return serialNumber_; }

    // 若存在更新的预览帧（RGB888，已缩放到合适预览宽度），则共享只读引用返回 true（调用方勿原地修改）
    bool takePreviewIfNewer(uint64_t& inOutSeq, cv::Mat& outRgb, MvChannelStats& outStats) const;

    // 获取最近一帧原始分辨率 BGR 图像用于抓拍保存（共享只读引用，调用方勿原地修改）
    bool copyLatestRawBgr(cv::Mat& outBgr) const;

    // 读取与设置相机参数（线程安全）
    bool readParams(MvCameraParams& out) const;
    bool setFrameRateLimit(double fps, std::string& errorMsg);
    bool setExposureAuto(bool enable, std::string& errorMsg);
    bool setExposureTimeUs(double us, std::string& errorMsg);
    bool setGainAuto(bool enable, std::string& errorMsg);
    bool setGainDb(double db, std::string& errorMsg);
    bool triggerWhiteBalanceOnce(std::string& errorMsg);

private:
    void grabLoop();
    bool applyFrameRateLimitUnlocked(double fps, std::string& errorMsg);
    bool readEnumSymbolicUnlocked(const char* key, std::string& outSymbolic) const;

    void* handle_ = nullptr;
    bool isGigE_ = false;
    std::string serialNumber_;

    std::atomic<bool> running_{false};
    std::thread grabThread_;

    mutable std::mutex paramMutex_;
    mutable std::mutex frameMutex_;

    cv::Mat latestRawBgr_;
    cv::Mat latestPreviewRgb_;
    uint64_t previewSeq_ = 0;
    MvChannelStats stats_;
};
