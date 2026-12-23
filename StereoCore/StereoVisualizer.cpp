// =====================================================================
//  StereoVisualizer.cpp —— 伪彩渲染、校正绿线对比图与 PLY 点云导出实现
// =====================================================================

#include "StereoVisualizer.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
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

DepthStats StereoVisualizer::computeDepthStats(const cv::Mat& depthMap) const {
    DepthStats stats;
    if (depthMap.empty() || depthMap.type() != CV_32FC1) {
        return stats;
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
        return stats;
    }

    const size_t i05 = zs.size() * 5 / 100;
    const size_t i95 = zs.size() * 95 / 100;
    const size_t i98 = zs.size() * 98 / 100;
    std::nth_element(zs.begin(), zs.begin() + i05, zs.end());
    stats.p05M = zs[i05];
    if (i95 > i05) {
        std::nth_element(zs.begin() + i05 + 1, zs.begin() + i95, zs.end());
    }
    stats.p95M = std::max(stats.p05M + 0.02f, zs[i95]);
    if (i98 > i95) {
        std::nth_element(zs.begin() + i95 + 1, zs.begin() + i98, zs.end());
    }
    stats.autoMaxCloudM = std::clamp(zs[i98] * 1.2f, 0.10f, 100.0f);
    stats.valid = true;
    return stats;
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

std::vector<CloudPoint> StereoVisualizer::extractPointCloud(const cv::Mat& points3D,
                                                            const cv::Mat& colorBgr,
                                                            float maxDepthM,
                                                            int stride,
                                                            float maxEdgeJumpPct) const {
    std::vector<CloudPoint> pts;
    if (points3D.empty() || colorBgr.empty() || points3D.size() != colorBgr.size() ||
        points3D.type() != CV_32FC3 || colorBgr.type() != CV_8UC3) {
        return pts;
    }

    const int safeStride = std::max(1, stride);
    const float jumpRatio = (maxEdgeJumpPct > 0.0f) ? (maxEdgeJumpPct * 0.01f) : 0.0f;
    const int rows = points3D.rows;
    const int cols = points3D.cols;
    pts.reserve(points3D.total() / safeStride);

    size_t seen = 0;
    for (int r = 0; r < rows; ++r) {
        const cv::Vec3f* p3 = points3D.ptr<cv::Vec3f>(r);
        const cv::Vec3f* pUp = (r > 0) ? points3D.ptr<cv::Vec3f>(r - 1) : nullptr;
        const cv::Vec3f* pDn = (r + 1 < rows) ? points3D.ptr<cv::Vec3f>(r + 1) : nullptr;
        const cv::Vec3b* pc = colorBgr.ptr<cv::Vec3b>(r);
        for (int c = 0; c < cols; ++c) {
            const float x = p3[c][0];
            const float y = p3[c][1];
            const float z = p3[c][2];
            if (!(z > 0.0f && z <= maxDepthM && std::isfinite(x) && std::isfinite(y) && std::isfinite(z))) {
                continue;
            }
            if (jumpRatio > 0.0f) {
                // 相对深度跳变过滤：按当前深度比例剔除前背景交界拉丝飞点，兼顾近距小件与远景
                const float maxJump = z * jumpRatio;
                auto jumps = [&](float zn) { return zn > 0.0f && std::isfinite(zn) && std::abs(zn - z) > maxJump; };
                if ((c > 0 && jumps(p3[c - 1][2])) ||
                    (c + 1 < cols && jumps(p3[c + 1][2])) ||
                    (pUp && jumps(pUp[c][2])) ||
                    (pDn && jumps(pDn[c][2]))) {
                    continue;
                }
            }
            if ((seen++ % safeStride) != 0) continue;

            // 相机坐标系 (X右/Y下/Z前) 绕 X 轴旋转 180° 转为 3D 查看器常用右手系 (X右/Y上/Z朝观察者)
            pts.push_back(CloudPoint{x, -y, -z, pc[c][2], pc[c][1], pc[c][0], 0});
        }
    }
    return pts;
}

size_t StereoVisualizer::savePly(const std::string& filePath,
                                 const cv::Mat& points3D,
                                 const cv::Mat& colorBgr,
                                 float maxDepthM,
                                 int stride,
                                 float maxEdgeJumpPct) const {
    const std::vector<CloudPoint> pts =
        extractPointCloud(points3D, colorBgr, maxDepthM, stride, maxEdgeJumpPct);
    if (pts.empty()) {
        return 0;
    }

    std::ofstream out(filePath, std::ios::binary);
    if (!out.is_open()) {
        return 0;
    }

    std::string chunk;
    chunk.reserve(65536 + 128);
    chunk += "ply\nformat ascii 1.0\nelement vertex ";
    chunk += std::to_string(pts.size());
    chunk += "\nproperty float x\nproperty float y\nproperty float z"
             "\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";

    char line[96];
    for (const CloudPoint& pt : pts) {
        const int n = std::snprintf(
            line, sizeof(line), "%.6g %.6g %.6g %u %u %u\n",
            pt.x, pt.y, pt.z,
            static_cast<unsigned>(pt.r),
            static_cast<unsigned>(pt.g),
            static_cast<unsigned>(pt.b));
        if (n > 0) {
            chunk.append(line, static_cast<size_t>(n));
        }
        if (chunk.size() >= 65536) {
            out.write(chunk.data(), static_cast<std::streamsize>(chunk.size()));
            chunk.clear();
        }
    }
    if (!chunk.empty()) {
        out.write(chunk.data(), static_cast<std::streamsize>(chunk.size()));
    }
    out.flush();
    if (!out.good()) {
        return 0;
    }
    return pts.size();
}
