// =====================================================================
//  StereoMatcher.cpp —— SGBM + 可选 WLS 滤波 + cv::reprojectImageTo3D
// =====================================================================

#include "StereoMatcher.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

void StereoMatcher::ensureMatchers(const MatcherParams& params, int minDisp) {
    if (initialized_ && params == cachedParams_ && minDisp == cachedMinDisp_) {
        return;
    }

    const int bs = params.blockSize;
    const int cn = 1;
    // 启用 WLS 时设 disp12MaxDiff = -1，由 WLS 滤波器的左右一致性置信度统一处理遮挡区
    const int disp12MaxDiff = params.useWlsFilter ? -1 : 1;

    leftMatcher_ = cv::StereoSGBM::create(
        minDisp,
        params.numDisp,
        bs,
        8 * cn * bs * bs,
        32 * cn * bs * bs,
        disp12MaxDiff,
        63,
        10,
        100,
        2,
        cv::StereoSGBM::MODE_SGBM_3WAY);

    if (params.useWlsFilter) {
        rightMatcher_ = cv::ximgproc::createRightMatcher(leftMatcher_);
        wlsFilter_ = cv::ximgproc::createDisparityWLSFilter(leftMatcher_);
        wlsFilter_->setLambda(params.wlsLambda);
        wlsFilter_->setSigmaColor(params.wlsSigma);
    } else {
        rightMatcher_.release();
        wlsFilter_.release();
    }

    cachedParams_ = params;
    cachedMinDisp_ = minDisp;
    initialized_ = true;
}

int StereoMatcher::estimateConvergentMinDisp(const cv::Mat& grayL,
                                             const cv::Mat& grayR,
                                             const cv::Mat& Qscaled,
                                             int numDisp) {
    // 缩小到 1/4（约 350 px 宽）在超宽正负视差带内快速粗搜，耗时约 10~20 ms
    constexpr double kCoarseScale = 0.25;
    cv::Mat cL, cR;
    cv::resize(grayL, cL, cv::Size(), kCoarseScale, kCoarseScale, cv::INTER_AREA);
    cv::resize(grayR, cR, cv::Size(), kCoarseScale, kCoarseScale, cv::INTER_AREA);

    // 粗图搜 [-160, +160) 等价于当前缩放图上 [-640, +640) 共 1280 px 的超宽视差范围
    const int cMin = -160;
    const int cNum = 320;
    const int cBs = 5;
    auto coarse = cv::StereoSGBM::create(
        cMin, cNum, cBs, 8 * cBs * cBs, 32 * cBs * cBs, 1, 63, 10, 50, 2,
        cv::StereoSGBM::MODE_SGBM_3WAY);

    cv::Mat disp16;
    coarse->compute(cL, cR, disp16);

    const double q23 = Qscaled.at<double>(2, 3);  // fScaled
    const double q32 = Qscaled.at<double>(3, 2);  // 1 / B
    const double q33 = Qscaled.at<double>(3, 3);  // (cx2 - cx1)_scaled / B

    std::vector<float> validDisps;
    validDisps.reserve(cL.total() / 2);
    for (int r = 0; r < cL.rows; ++r) {
        const uchar* pl = cL.ptr<uchar>(r);
        const int16_t* pd = disp16.ptr<int16_t>(r);
        for (int c = 0; c < cL.cols; ++c) {
            if (pl[c] <= 4) continue;
            const float dCoarse = static_cast<float>(pd[c]) / 16.0f;
            if (dCoarse <= static_cast<float>(cMin) + 1.0f) continue;

            const float dFull = dCoarse / static_cast<float>(kCoarseScale);
            const double w = q32 * dFull + q33;
            if (w <= 1e-6) continue;
            const double z = q23 / w;
            if (z > 0.03 && z < 10.0) {
                validDisps.push_back(dFull);
            }
        }
    }

    if (validDisps.size() < 64) {
        return -(numDisp / 2 / 16) * 16;
    }

    const size_t mid = validDisps.size() / 2;
    std::nth_element(validDisps.begin(), validDisps.begin() + mid, validDisps.end());
    const float centerDisp = validDisps[mid];
    const int rawMin = static_cast<int>(std::floor((centerDisp - numDisp * 0.5f) / 16.0f)) * 16;
    return std::clamp(rawMin, -1024, 1024);
}

StereoResult StereoMatcher::compute(const cv::Mat& smallL,
                                    const cv::Mat& smallR,
                                    const StereoCalibData& calib,
                                    double scale,
                                    const MatcherParams& params) {
    MatcherParams safeParams = params;
    safeParams.sanitize();

    cv::Mat grayL, grayR;
    cv::cvtColor(smallL, grayL, cv::COLOR_BGR2GRAY);
    cv::cvtColor(smallR, grayR, cv::COLOR_BGR2GRAY);

    // 预构建缩放后的重投影矩阵 Q（会聚模式粗搜估计视差中心也会用到）
    cv::Mat Qscaled = calib.Q.clone();
    Qscaled.col(3) *= scale;
    if (Qscaled.at<double>(3, 2) < 0.0) {
        Qscaled.row(3) = -Qscaled.row(3);
    }

    const int minDisp = calib.isConvergent
        ? estimateConvergentMinDisp(grayL, grayR, Qscaled, safeParams.numDisp)
        : 0;
    ensureMatchers(safeParams, minDisp);

    StereoResult result;
    result.usedWls = safeParams.useWlsFilter;
    result.usedMinDisp = minDisp;
    result.usedNumDisp = safeParams.numDisp;

    cv::Mat disp16s;
    leftMatcher_->compute(grayL, grayR, disp16s);

    const float invalidThresh = static_cast<float>(minDisp) + 0.5f;
    if (safeParams.useWlsFilter && rightMatcher_ && wlsFilter_) {
        cv::Mat dispRight16s, filtered16s;
        rightMatcher_->compute(grayR, grayL, dispRight16s);
        wlsFilter_->filter(disp16s, smallL, filtered16s, dispRight16s);
        filtered16s.convertTo(result.disparity, CV_32FC1, 1.0 / 16.0);
    } else {
        disp16s.convertTo(result.disparity, CV_32FC1, 1.0 / 16.0);
        const cv::Mat preValid = (result.disparity >= invalidThresh);
        result.disparity.setTo(static_cast<float>(minDisp), ~preValid);
        cv::medianBlur(result.disparity, result.disparity, 3);
        result.disparity.setTo(static_cast<float>(minDisp), ~preValid);
    }

    // 剔除未匹配像素、WLS 低置信度遮挡区及校正黑边外区域（会聚梯形画幅外像素为纯黑 0）
    cv::Mat validMask = (result.disparity >= invalidThresh);
    if (safeParams.useWlsFilter && wlsFilter_ && safeParams.wlsConfidenceThresh > 0.0) {
        const cv::Mat confMap = wlsFilter_->getConfidenceMap();
        if (!confMap.empty() && confMap.size() == validMask.size()) {
            validMask &= (confMap >= static_cast<float>(safeParams.wlsConfidenceThresh));
        }
    }
    if (calib.isConvergent) {
        cv::Mat insideLeft = (grayL > 2);
        cv::erode(insideLeft, insideLeft, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5)));
        validMask &= insideLeft;
    }

    result.focalPx   = calib.P1.at<double>(0, 0) * scale;
    result.cxPx      = calib.P1.at<double>(0, 2) * scale;
    result.cyPx      = calib.P1.at<double>(1, 2) * scale;
    result.baselineM = calib.baselineM;

    cv::reprojectImageTo3D(result.disparity, result.points3D, Qscaled, false, CV_32F);
    cv::extractChannel(result.points3D, result.depthMap, 2);

    // 同步剔除反投影后无效/无穷/负深度的像素
    validMask &= (result.depthMap > 0.01f) & (result.depthMap < 100.0f);
    result.disparity.setTo(0.0f, ~validMask);
    result.points3D.setTo(cv::Vec3f(0.0f, 0.0f, 0.0f), ~validMask);
    result.depthMap.setTo(0.0f, ~validMask);

    // 收集有效深度并计算占比与中位数（会聚模式下以非黑边有效图像区域为分母更客观）
    std::vector<float> validDepths;
    validDepths.reserve(result.depthMap.total());
    size_t areaPixels = 0;
    for (int r = 0; r < result.depthMap.rows; ++r) {
        const float* pz = result.depthMap.ptr<float>(r);
        const uchar* pg = grayL.ptr<uchar>(r);
        for (int c = 0; c < result.depthMap.cols; ++c) {
            if (!calib.isConvergent || pg[c] > 2) {
                ++areaPixels;
            }
            const float z = pz[c];
            if (z > 0.0f && std::isfinite(z)) {
                validDepths.push_back(z);
            }
        }
    }

    result.validRatioPct = (areaPixels > 0)
        ? (100.0 * static_cast<double>(validDepths.size()) / static_cast<double>(areaPixels))
        : 0.0;
    if (!validDepths.empty()) {
        const size_t mid = validDepths.size() / 2;
        std::nth_element(validDepths.begin(), validDepths.begin() + mid, validDepths.end());
        result.medianDepthM = validDepths[mid];
    }

    return result;
}
