// =====================================================================
//  StereoPipeline.cpp —— 纯内存双目流水线实现
// =====================================================================

#include "StereoPipeline.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <filesystem>

namespace fs = std::filesystem;

bool StereoPipeline::loadCalibration(const std::string& cachePath,
                                     StereoCalibData& outCalib,
                                     std::string& errorMsg) {
    if (hasCalib_ && cachedCachePath_ == cachePath) {
        outCalib = cachedCalib_;
        return true;
    }

    StereoCalibData nextCalib;
    if (!StereoCalibrator::loadCacheAndRectify(cachePath, nextCalib, errorMsg)) {
        return false;
    }

    cachedCalib_ = std::move(nextCalib);
    cachedCachePath_ = cachePath;
    hasCalib_ = true;
    outCalib = cachedCalib_;
    return true;
}

bool StereoPipeline::runCalibration(const std::string& calibDirL,
                                    const std::string& calibDirR,
                                    cv::Size boardSize,
                                    float squareSizeM,
                                    const std::string& cachePath,
                                    StereoCalibData& outCalib,
                                    std::string& errorMsg) {
    StereoCalibData nextCalib;
    StereoCalibrator calibrator(boardSize, squareSizeM);
    if (!calibrator.calibrateAndSave(calibDirL, calibDirR, cachePath, nextCalib, errorMsg)) {
        return false;
    }

    cachedCalib_ = std::move(nextCalib);
    cachedCachePath_ = cachePath;
    hasCalib_ = true;
    outCalib = cachedCalib_;
    return true;
}

void StereoPipeline::setCalibration(const StereoCalibData& calib, const std::string& cachePath) {
    cachedCalib_ = calib;
    cachedCachePath_ = cachePath;
    hasCalib_ = !calib.K1.empty() && !calib.K2.empty();
}

void StereoPipeline::clearCalibration() {
    hasCalib_ = false;
    cachedCachePath_.clear();
    cachedCalib_ = StereoCalibData{};
}

bool StereoPipeline::ensureCalibrated(const AppConfig& cfg,
                                      bool& outLoadedFromCache,
                                      std::string& errorMsg) {
    const std::string cachePath = cfg.calibCachePath();
    if (hasCalib_ && !cfg.forceRecalibrate && cachedCachePath_ == cachePath) {
        outLoadedFromCache = true;
        return true;
    }

    StereoCalibData nextCalib;
    StereoCalibrator calibrator(cfg.boardSize, cfg.squareSizeM);
    if (!calibrator.loadOrCalibrate(
            cfg.calibDirLeft(), cfg.calibDirRight(), cachePath,
            cfg.forceRecalibrate, nextCalib, outLoadedFromCache, errorMsg)) {
        return false;
    }

    cachedCalib_ = std::move(nextCalib);
    cachedCachePath_ = cachePath;
    hasCalib_ = true;
    return true;
}

bool StereoPipeline::processPair(const cv::Mat& rawL,
                                 const cv::Mat& rawR,
                                 const AppConfig& cfg,
                                 const std::string& pairName,
                                 StereoFrameOutput& out,
                                 std::string& errorMsg,
                                 bool allowAutoCalibrate) {
    const auto tStart = std::chrono::steady_clock::now();

    bool loadedFromCache = true;
    if (allowAutoCalibrate) {
        if (!ensureCalibrated(cfg, loadedFromCache, errorMsg)) {
            return false;
        }
    } else {
        StereoCalibData activeCalib;
        if (!loadCalibration(cfg.calibCachePath(), activeCalib, errorMsg)) {
            errorMsg = "当前数据源尚未完成标定，请先点击“双目标定”生成默认标定结果";
            return false;
        }
    }

    StereoCalibrator calibrator(cfg.boardSize, cfg.squareSizeM);
    cv::Mat rectL, rectR;
    if (!calibrator.rectifyImagePair(cachedCalib_, rawL, rawR, rectL, rectR, errorMsg)) {
        return false;
    }

    const int safeProcWidth = std::max(64, cfg.procWidth);
    const double scale = static_cast<double>(safeProcWidth) / static_cast<double>(rectL.cols);

    cv::Mat smallL, smallR;
    const int interp = (scale < 1.0) ? cv::INTER_AREA : cv::INTER_LINEAR;
    cv::resize(rectL, smallL, cv::Size(), scale, scale, interp);
    cv::resize(rectR, smallR, cv::Size(), scale, scale, interp);

    out.calib          = cachedCalib_;
    out.stereo         = matcher_.compute(smallL, smallR, cachedCalib_, scale, cfg.matcher);
    out.rectSmallL     = smallL;
    out.rectSmallR     = smallR;

    float nearM = cfg.depthNearM;
    float farM  = cfg.depthFarM;
    bool autoUsed = false;
    if (cfg.autoDepthRange && visualizer_.computeAutoDepthRange(out.stereo.depthMap, nearM, farM)) {
        autoUsed = true;
    }
    const cv::Mat validDepthMask = (out.stereo.depthMap > 0.0f);
    out.dispColorBgr   = visualizer_.colorizeDisparity(out.stereo.disparity, validDepthMask);
    out.depthColorBgr  = visualizer_.colorizeDepth(out.stereo.depthMap, nearM, farM);
    out.usedAutoDepthRange = autoUsed;
    out.usedDepthNearM = nearM;
    out.usedDepthFarM  = farM;
    out.rawSize        = rawL.size();
    out.procSize       = smallL.size();
    out.pairName       = pairName;
    out.calibFromCache = loadedFromCache;
    out.elapsedSec     = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - tStart).count();

    return true;
}

bool StereoPipeline::processTestPair(const AppConfig& cfg,
                                     StereoFrameOutput& out,
                                     std::string& errorMsg,
                                     bool allowAutoCalibrate) {
    const std::vector<std::string> testL = listImages(cfg.testDirLeft());
    const std::vector<std::string> testR = listImages(cfg.testDirRight());
    if (testL.empty() || testR.empty()) {
        errorMsg = cfg.datasetDir + "/test/left 或 right 目录中没有测试图片";
        return false;
    }

    const int maxIdx = static_cast<int>(std::min(testL.size(), testR.size())) - 1;
    const int idx = std::clamp(cfg.testPairIndex, 0, maxIdx);

    const cv::Mat rawL = cv::imread(testL[idx]);
    const cv::Mat rawR = cv::imread(testR[idx]);
    if (rawL.empty() || rawR.empty()) {
        errorMsg = "实景测试图读取失败：" + testL[idx];
        return false;
    }

    const std::string pairName = fs::path(testL[idx]).filename().string() + " <-> " +
                                 fs::path(testR[idx]).filename().string();
    return processPair(rawL, rawR, cfg, pairName, out, errorMsg, allowAutoCalibrate);
}

bool StereoPipeline::exportOutputs(const std::string& outDir,
                                   const AppConfig& cfg,
                                   const StereoFrameOutput& frame,
                                   size_t& outCloudCount,
                                   std::string& errorMsg) const {
    if (frame.rectSmallL.empty() || frame.rectSmallR.empty() || frame.stereo.points3D.empty()) {
        errorMsg = "当前没有可导出的有效计算结果";
        return false;
    }

    std::error_code ec;
    fs::create_directories(outDir, ec);
    if (ec) {
        errorMsg = "创建输出目录失败：" + outDir;
        return false;
    }

    const fs::path base(outDir);
    const cv::Mat rectPair = visualizer_.makeRectifiedPair(frame.rectSmallL, frame.rectSmallR);

    if (!cv::imwrite((base / "rectified_pair.png").string(), rectPair) ||
        !cv::imwrite((base / "disparity.png").string(), frame.dispColorBgr) ||
        !cv::imwrite((base / "depth.png").string(), frame.depthColorBgr)) {
        errorMsg = "写入结果图片到 " + outDir + " 失败";
        return false;
    }

    const float maxCloudM = cfg.autoMaxCloudDepth
        ? visualizer_.computeAutoMaxCloudDepth(frame.stereo.depthMap, cfg.maxCloudDepthM)
        : cfg.maxCloudDepthM;
    outCloudCount = visualizer_.savePly(
        (base / "cloud.ply").string(),
        frame.stereo.points3D,
        frame.rectSmallL,
        maxCloudM,
        cfg.plyStride,
        cfg.plyEdgeJumpPct);

    if (outCloudCount == 0) {
        errorMsg = "未生成有效点云（或写入 cloud.ply 失败）";
        return false;
    }
    return true;
}
