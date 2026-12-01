// =====================================================================
//  StereoMatcher.cpp —— SGBM + 可选 WLS 滤波 + cv::reprojectImageTo3D
// =====================================================================

#include "StereoMatcher.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

void StereoMatcher::ensureMatchers(const MatcherParams& params) {
    if (initialized_ && params == cachedParams_) {
        return;
    }

    const int bs = params.blockSize;
    const int cn = 1;
    // 启用 WLS 时设 disp12MaxDiff = -1，由 WLS 滤波器的左右一致性置信度统一处理遮挡区
    const int disp12MaxDiff = params.useWlsFilter ? -1 : 1;

    leftMatcher_ = cv::StereoSGBM::create(
        0,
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
    initialized_ = true;
}

StereoResult StereoMatcher::compute(const cv::Mat& smallL,
                                    const cv::Mat& smallR,
                                    const StereoCalibData& calib,
                                    double scale,
                                    const MatcherParams& params) {
    MatcherParams safeParams = params;
    safeParams.sanitize();
    ensureMatchers(safeParams);

    cv::Mat grayL, grayR;
    cv::cvtColor(smallL, grayL, cv::COLOR_BGR2GRAY);
    cv::cvtColor(smallR, grayR, cv::COLOR_BGR2GRAY);

    StereoResult result;
    result.usedWls = safeParams.useWlsFilter;

    cv::Mat disp16s;
    leftMatcher_->compute(grayL, grayR, disp16s);

    if (safeParams.useWlsFilter && rightMatcher_ && wlsFilter_) {
        cv::Mat dispRight16s, filtered16s;
        rightMatcher_->compute(grayR, grayL, dispRight16s);
        wlsFilter_->filter(disp16s, smallL, filtered16s, dispRight16s);
        filtered16s.convertTo(result.disparity, CV_32FC1, 1.0 / 16.0);
    } else {
        disp16s.convertTo(result.disparity, CV_32FC1, 1.0 / 16.0);
        const cv::Mat preValid = (result.disparity >= 0.5f);
        result.disparity.setTo(0.0f, ~preValid);
        cv::medianBlur(result.disparity, result.disparity, 3);
        result.disparity.setTo(0.0f, ~preValid);
    }

    // 统一清理过小或无效的视差（避免后续除以近似 0 的视差产生飞点）
    const cv::Mat validMask = (result.disparity >= 0.5f);
    result.disparity.setTo(0.0f, ~validMask);

    result.focalPx   = calib.P1.at<double>(0, 0) * scale;
    result.cxPx      = calib.P1.at<double>(0, 2) * scale;
    result.cyPx      = calib.P1.at<double>(1, 2) * scale;
    result.baselineM = calib.baselineM;

    // 利用 OpenCV 内置重投影矩阵 Q 一次算出全图 3D 坐标 (X, Y, Z)
    // 图像按 scale 缩放后，Q 仅第 3 列（cx, cy, f 项）随像素尺度等比缩放，Q(3,2) = -1/Tx 保持不变
    cv::Mat Qscaled = calib.Q.clone();
    Qscaled.col(3) *= scale;
    if (Qscaled.at<double>(3, 2) < 0.0) {
        Qscaled.row(3) = -Qscaled.row(3);
    }
    cv::reprojectImageTo3D(result.disparity, result.points3D, Qscaled, false, CV_32F);
    result.points3D.setTo(cv::Vec3f(0.0f, 0.0f, 0.0f), ~validMask);
    cv::extractChannel(result.points3D, result.depthMap, 2);

    // 收集有效深度并计算占比与中位数（使用 O(N) nth_element 替代全排序）
    std::vector<float> validDepths;
    validDepths.reserve(result.depthMap.total());
    for (int r = 0; r < result.depthMap.rows; ++r) {
        const float* pz = result.depthMap.ptr<float>(r);
        for (int c = 0; c < result.depthMap.cols; ++c) {
            const float z = pz[c];
            if (z > 0.0f && std::isfinite(z)) {
                validDepths.push_back(z);
            }
        }
    }

    result.validRatioPct = 100.0 * static_cast<double>(validDepths.size()) /
                           static_cast<double>(result.depthMap.total());
    if (!validDepths.empty()) {
        const size_t mid = validDepths.size() / 2;
        std::nth_element(validDepths.begin(), validDepths.begin() + mid, validDepths.end());
        result.medianDepthM = validDepths[mid];
    }

    return result;
}
