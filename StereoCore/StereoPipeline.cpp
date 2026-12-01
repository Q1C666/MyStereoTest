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

bool StereoPipeline::ensureCalibrated(const AppConfig& cfg,
                                      bool& outLoadedFromCache,
                                      std::string& errorMsg) {
    const CalibKey key{
        cfg.boardSize,
        cfg.squareSizeM,
        cfg.calibDirLeft(),
        cfg.calibDirRight(),
        cfg.calibCachePath()
    };

    if (hasCalib_ && !cfg.forceRecalibrate && key == cachedCalibKey_) {
        outLoadedFromCache = true;
        return true;
    }

    std::error_code ec;
    fs::create_directories(cfg.outDir(), ec);

    StereoCalibData nextCalib;
    StereoCalibrator calibrator(cfg.boardSize, cfg.squareSizeM);
    if (!calibrator.loadOrCalibrate(
            key.calibDirL, key.calibDirR, key.cachePath,
            cfg.forceRecalibrate, nextCalib, outLoadedFromCache, errorMsg)) {
        return false;
    }

    cachedCalib_ = std::move(nextCalib);
    cachedCalibKey_ = key;
    hasCalib_ = true;
    return true;
}

bool StereoPipeline::processPair(const cv::Mat& rawL,
                                 const cv::Mat& rawR,
                                 const AppConfig& cfg,
                                 const std::string& pairName,
                                 StereoFrameOutput& out,
                                 std::string& errorMsg) {
    const auto tStart = std::chrono::steady_clock::now();

    bool loadedFromCache = false;
    if (!ensureCalibrated(cfg, loadedFromCache, errorMsg)) {
        return false;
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
    out.dispColorBgr   = visualizer_.colorizeDisparity(out.stereo.disparity);
    out.depthColorBgr  = visualizer_.colorizeDepth(out.stereo.depthMap, cfg.depthNearM, cfg.depthFarM);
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
                                     std::string& errorMsg) {
    const std::vector<std::string> testL = listImages(cfg.testDirLeft());
    const std::vector<std::string> testR = listImages(cfg.testDirRight());
    if (testL.empty() || testR.empty()) {
        errorMsg = "data/test/left 或 right 目录中没有测试图片";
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
    return processPair(rawL, rawR, cfg, pairName, out, errorMsg);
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

    outCloudCount = visualizer_.savePly(
        (base / "cloud.ply").string(),
        frame.stereo.points3D,
        frame.rectSmallL,
        cfg.maxCloudDepthM,
        cfg.plyStride);

    if (outCloudCount == 0) {
        errorMsg = "未生成有效点云（或写入 cloud.ply 失败）";
        return false;
    }
    return true;
}
