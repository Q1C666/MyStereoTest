#pragma once
// =====================================================================
//  StereoPipeline.h —— 纯内存双目流水线（会话缓存 + 统一入口 + 按需导出）
// =====================================================================

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/core.hpp>

#include <cstddef>
#include <string>

#include "AppConfig.h"
#include "StereoCalibrator.h"
#include "StereoMatcher.h"
#include "StereoVisualizer.h"

// 单次双目处理产出的完整内存结果
struct StereoFrameOutput {
    StereoCalibData calib;
    StereoResult stereo;

    cv::Mat rectSmallL;        // 缩放后的校正左图（用于按需绘制绿线图与点云着色）
    cv::Mat rectSmallR;        // 缩放后的校正右图
    cv::Mat dispColorBgr;      // 视差伪彩图
    cv::Mat depthColorBgr;     // 深度伪彩图

    cv::Size rawSize;
    cv::Size procSize;
    std::string pairName;
    double elapsedSec = 0.0;
    bool calibFromCache = false;
    bool usedAutoDepthRange = false;
    float usedDepthNearM = 0.0f;
    float usedDepthFarM  = 0.0f;
};

// 双目核心流水线：在内存里持久缓存标定参数、映射表与匹配器实例
// 以后无论是接图片文件还是接双目相机视频帧，统一调用 processPair() 即可
class StereoPipeline {
public:
    // 显式从磁盘加载已有默认标定结果到内存（绝不触发重标定）
    bool loadCalibration(const std::string& cachePath,
                         StereoCalibData& outCalib,
                         std::string& errorMsg);

    // 显式执行单/双目标定、写入磁盘缓存并设为当前活动标定
    bool runCalibration(const std::string& calibDirL,
                        const std::string& calibDirR,
                        cv::Size boardSize,
                        float squareSizeM,
                        const std::string& cachePath,
                        StereoCalibData& outCalib,
                        std::string& errorMsg);

    // 直接置入已算好的标定结果（如标定弹窗后台完成后同步给主管道）
    void setCalibration(const StereoCalibData& calib, const std::string& cachePath);
    void clearCalibration();

    bool hasCalibration() const { return hasCalib_; }
    const StereoCalibData& currentCalibration() const { return cachedCalib_; }

    // 兼容命令行：优先命中内存/磁盘缓存，无缓存或 forceRecalibrate 时自动重标定
    bool ensureCalibrated(const AppConfig& cfg,
                          bool& outLoadedFromCache,
                          std::string& errorMsg);

    // 纯内存处理一对原始左右图像，不写入磁盘
    // allowAutoCalibrate=false 时仅使用当前/磁盘已有默认标定，绝不隐式重标定
    bool processPair(const cv::Mat& rawL,
                     const cv::Mat& rawR,
                     const AppConfig& cfg,
                     const std::string& pairName,
                     StereoFrameOutput& out,
                     std::string& errorMsg,
                     bool allowAutoCalibrate = false);

    // 便捷入口：按 cfg.testPairIndex 读取当前数据源 test/ 下的一对图片并送入 processPair
    bool processTestPair(const AppConfig& cfg,
                         StereoFrameOutput& out,
                         std::string& errorMsg,
                         bool allowAutoCalibrate = false);

    // 按需将结果导出到硬盘（rectified_pair.png / disparity.png / depth.png / cloud.ply）
    bool exportOutputs(const std::string& outDir,
                       const AppConfig& cfg,
                       const StereoFrameOutput& frame,
                       size_t& outCloudCount,
                       std::string& errorMsg) const;

    const StereoVisualizer& visualizer() const { return visualizer_; }

private:
    bool hasCalib_ = false;
    std::string cachedCachePath_;
    StereoCalibData cachedCalib_;
    StereoMatcher matcher_;
    StereoVisualizer visualizer_;
};
