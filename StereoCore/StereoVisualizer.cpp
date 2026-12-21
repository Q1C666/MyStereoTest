// =====================================================================
//  StereoVisualizer.cpp —— 伪彩渲染、校正绿线对比图与 PLY 点云导出实现
// =====================================================================

#include "StereoVisualizer.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <fstream>
#include <vector>

cv::Mat StereoVisualizer::makeRectifiedPair(const cv::Mat& smallL,
                                            const cv::Mat& smallR) const {
    cv::Mat leftCopy = smallL.clone();
    cv::Mat rightCopy = smallR.clone();

    for (int y = 40; y < leftCopy.rows; y += 40) {
        cv::line(leftCopy,  cv::Point(0, y), cv::Point(leftCopy.cols - 1, y),  cv::Scalar(0, 255, 0), 1);
        cv::line(rightCopy, cv::Point(0, y), cv::Point(rightCopy.cols - 1, y), cv::Scalar(0, 255, 0), 1);
    }

    cv::Mat pairView;
    cv::hconcat(leftCopy, rightCopy, pairView);
    return pairView;
}

cv::Mat StereoVisualizer::colorizeDisparity(const cv::Mat& disparity,
                                            const cv::Mat& validMask) const {
    if (disparity.empty()) {
        return cv::Mat();
    }

    const cv::Mat mask = validMask.empty() ? (disparity >= 0.5f) : validMask;
    if (cv::countNonZero(mask) == 0) {
        return cv::Mat::zeros(disparity.size(), CV_8UC3);
    }

    double dmin = 0.0, dmax = 0.0;
    cv::minMaxLoc(disparity, &dmin, &dmax, nullptr, nullptr, mask);
    if (dmax <= dmin) {
        dmax = dmin + 1.0;
    }

    const double alpha = 255.0 / (dmax - dmin);
    const double beta  = -dmin * alpha;

    cv::Mat norm8u, colored;
    disparity.convertTo(norm8u, CV_8UC1, alpha, beta);
    cv::applyColorMap(norm8u, colored, cv::COLORMAP_TURBO);
    colored.setTo(cv::Scalar(0, 0, 0), ~mask);
    return colored;
}

bool StereoVisualizer::computeAutoDepthRange(const cv::Mat& depthMap,
                                             float& outNearM,
                                             float& outFarM) const {
    if (depthMap.empty()) {
        return false;
    }
    std::vector<float> zs;
    zs.reserve(depthMap.total() / 2);
    for (int r = 0; r < depthMap.rows; ++r) {
        const float* pz = depthMap.ptr<float>(r);
        for (int c = 0; c < depthMap.cols; ++c) {
            const float z = pz[c];
            if (z > 0.0f && std::isfinite(z)) {
                zs.push_back(z);
            }
        }
    }
    if (zs.size() < 16) {
        return false;
    }
    const size_t iLow = zs.size() * 5 / 100;
    const size_t iHigh = zs.size() * 95 / 100;
    std::nth_element(zs.begin(), zs.begin() + iLow, zs.end());
    outNearM = zs[iLow];
    std::nth_element(zs.begin() + iLow + 1, zs.begin() + iHigh, zs.end());
    outFarM = std::max(outNearM + 0.02f, zs[iHigh]);
    return true;
}

cv::Mat StereoVisualizer::colorizeDepth(const cv::Mat& depthMap,
                                        float nearM, float farM) const {
    if (depthMap.empty()) {
        return cv::Mat();
    }

    const cv::Mat validMask = (depthMap > 0.0f);
    if (cv::countNonZero(validMask) == 0) {
        return cv::Mat::zeros(depthMap.size(), CV_8UC3);
    }

    // 近处偏暖色（高值）、远处偏冷色（低值），直观符合深度热力图习惯
    const double span  = std::max(1e-3, static_cast<double>(farM - nearM));
    const double alpha = -255.0 / span;
    const double beta  = static_cast<double>(farM) * (255.0 / span);

    cv::Mat norm8u, colored;
    depthMap.convertTo(norm8u, CV_8UC1, alpha, beta);
    cv::applyColorMap(norm8u, colored, cv::COLORMAP_TURBO);
    colored.setTo(cv::Scalar(0, 0, 0), ~validMask);
    return colored;
}

size_t StereoVisualizer::savePly(const std::string& filePath,
                                 const cv::Mat& points3D,
                                 const cv::Mat& colorBgr,
                                 float maxDepthM,
                                 int stride) const {
    const int safeStride = std::max(1, stride);
    std::vector<cv::Vec3f> pts;
    std::vector<cv::Vec3b> cols;
    pts.reserve(points3D.total() / safeStride);
    cols.reserve(points3D.total() / safeStride);

    size_t seen = 0;
    for (int r = 0; r < points3D.rows; ++r) {
        const cv::Vec3f* p3 = points3D.ptr<cv::Vec3f>(r);
        const cv::Vec3b* pc = colorBgr.ptr<cv::Vec3b>(r);
        for (int c = 0; c < points3D.cols; ++c) {
            const float z = p3[c][2];
            if (z <= 0.0f || z > maxDepthM) continue;
            if ((seen++ % safeStride) != 0) continue;
            pts.push_back(p3[c]);
            cols.push_back(pc[c]);
        }
    }

    std::ofstream out(filePath);
    if (!out.is_open()) {
        return 0;
    }

    out << "ply\nformat ascii 1.0\nelement vertex " << pts.size()
        << "\nproperty float x\nproperty float y\nproperty float z"
           "\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";

    // 相机坐标系 (X右/Y下/Z前) 绕 X 轴旋转 180° 转为 3D 查看器常用右手系 (X右/Y上/Z朝观察者)
    for (size_t i = 0; i < pts.size(); ++i) {
        out << pts[i][0] << ' ' << -pts[i][1] << ' ' << -pts[i][2] << ' '
            << static_cast<int>(cols[i][2]) << ' '
            << static_cast<int>(cols[i][1]) << ' '
            << static_cast<int>(cols[i][0]) << '\n';
    }
    out.flush();
    if (!out.good()) {
        return 0;
    }
    return pts.size();
}
