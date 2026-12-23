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

    const int safeProcWidth = std::max(192, cfg.procWidth);
    double scale = static_cast<double>(safeProcWidth) / static_cast<double>(rectL.cols);

    cv::Mat smallL, smallR;
    const int interp = (scale < 1.0) ? cv::INTER_AREA : cv::INTER_LINEAR;
    cv::resize(rectL, smallL, cv::Size(), scale, scale, interp);

    // 若开启激光区裁切且有效区因大夹角黑边被压得过小，自动利用高分原图提升等效分辨率（整图宽封顶 1760 兼顾清晰度与耗时）
    if (cfg.matcher.autoLaserRoi && rectL.cols > safeProcWidth) {
        cv::Mat probeMask;
        cv::Rect probeRect;
        if (StereoMatcher::detectGreenLaserRoi(smallL, probeMask, probeRect) &&
            probeRect.width > 0 && probeRect.width < static_cast<int>(safeProcWidth * 0.42)) {
            const double targetRoiW = static_cast<double>(safeProcWidth) * 0.43;
            const int boostedW = std::min({
                rectL.cols,
                1760,
                static_cast<int>(std::lround(safeProcWidth * (targetRoiW / probeRect.width)))
            });
            if (boostedW > safeProcWidth + 64) {
                scale = static_cast<double>(boostedW) / static_cast<double>(rectL.cols);
                const int boostInterp = (scale < 1.0) ? cv::INTER_AREA : cv::INTER_LINEAR;
                cv::resize(rectL, smallL, cv::Size(), scale, scale, boostInterp);
            }
        }
    }
    const int interpR = (scale < 1.0) ? cv::INTER_AREA : cv::INTER_LINEAR;
    cv::resize(rectR, smallR, cv::Size(), scale, scale, interpR);

    out.calib          = cachedCalib_;
    out.stereo         = matcher_.compute(smallL, smallR, cachedCalib_, scale, cfg.matcher);
    out.rectSmallL     = smallL;
    out.rectSmallR     = smallR;

    const DepthStats depthStats = visualizer_.computeDepthStats(out.stereo.depthMap);
    float nearM = cfg.depthNearM;
    float farM  = cfg.depthFarM;
    bool autoUsed = false;
    if (cfg.autoDepthRange && depthStats.valid) {
        nearM = depthStats.p05M;
        farM  = depthStats.p95M;
        autoUsed = true;
    }
    out.depthColorBgr      = visualizer_.colorizeDepth(out.stereo.depthMap, nearM, farM);
    if (!out.stereo.roiRect.empty()) {
        out.depthColorBgr = out.depthColorBgr(out.stereo.roiRect).clone();
    }
    out.usedAutoDepthRange = autoUsed;
    out.usedDepthNearM     = nearM;
    out.usedDepthFarM      = farM;
    out.autoMaxCloudDepthM = depthStats.valid ? depthStats.autoMaxCloudM : 0.0f;
    out.rawSize            = rawL.size();
    out.procSize           = smallL.size();
    out.pairName           = pairName;
    out.calibFromCache     = loadedFromCache;
    out.elapsedSec         = std::chrono::duration<double>(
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
    const cv::Mat dispColorBgr = visualizer_.colorizeDisparity(
        frame.stereo.disparity, frame.stereo.depthMap > 0.0f);

    if (!cv::imwrite((base / "rectified_pair.png").string(), rectPair) ||
        !cv::imwrite((base / "disparity.png").string(), dispColorBgr) ||
        !cv::imwrite((base / "depth.png").string(), frame.depthColorBgr)) {
        errorMsg = "写入结果图片到 " + outDir + " 失败";
        return false;
    }

    const float maxCloudM = (cfg.autoMaxCloudDepth && frame.autoMaxCloudDepthM > 0.0f)
        ? frame.autoMaxCloudDepthM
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
