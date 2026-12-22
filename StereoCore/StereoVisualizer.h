#pragma once
// =====================================================================
//  StereoVisualizer.h —— 伪彩渲染、校正绿线对比图与 PLY 点云导出
// =====================================================================

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/core.hpp>

#include <cstddef>
#include <string>

class StereoVisualizer {
public:
    // 左右校正图横向拼接并每 40 像素绘制水平绿线（用于按需检查极线对齐）
    cv::Mat makeRectifiedPair(const cv::Mat& smallL, const cv::Mat& smallR) const;

    // 视差图自适应伪彩渲染（可传入有效掩码以支持会聚双目负视差；无效区为纯黑）
    cv::Mat colorizeDisparity(const cv::Mat& disparity, const cv::Mat& validMask = cv::Mat()) const;

    // 计算深度图 5%~95% 自适应色标区间（排除极端飞点）
    bool computeAutoDepthRange(const cv::Mat& depthMap, float& outNearM, float& outFarM) const;

    // 按当前帧有效深度 98% 分位 × 1.2 自动计算点云最大保留深度（失败返回 fallbackMaxM）
    float computeAutoMaxCloudDepth(const cv::Mat& depthMap, float fallbackMaxM) const;

    // 深度图指定距离区间 [nearM, farM] 伪彩渲染（近处暖色、远处冷色，无效区为纯黑）
    cv::Mat colorizeDepth(const cv::Mat& depthMap, float nearM, float farM) const;

    // 导出标准 ASCII .ply 彩色点云，返回实际写入点数（maxEdgeJumpPct>0 时剔除深度跳变飞点）
    size_t savePly(const std::string& filePath,
                   const cv::Mat& points3D,
                   const cv::Mat& colorBgr,
                   float maxDepthM,
                   int stride = 2,
                   float maxEdgeJumpPct = 0.0f) const;
};
