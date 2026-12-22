#pragma once
// =====================================================================
//  StereoVisualizer.h —— 伪彩渲染、校正绿线对比图与 PLY 点云导出
// =====================================================================

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

// 3D 查看器右手系彩色点云顶点（X右 / Y上 / Z朝观察者，供 OpenGL 预览与 .ply 导出共用）
struct CloudPoint {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;
    uint8_t pad = 0;
};
static_assert(sizeof(CloudPoint) == 16, "CloudPoint must stay tightly packed for OpenGL VBO");

// 深度图单次全图分位统计（同时服务自动伪彩色标与自动点云最大深度）
struct DepthStats {
    bool valid = false;
    float p05M = 0.0f;
    float p95M = 0.0f;
    float autoMaxCloudM = 0.0f;
};

class StereoVisualizer {
public:
    // 左右校正图横向拼接并每 40 像素绘制水平绿线（用于按需检查极线对齐）
    cv::Mat makeRectifiedPair(const cv::Mat& smallL, const cv::Mat& smallR) const;

    // 视差图自适应伪彩渲染（可传入有效掩码以支持会聚双目负视差；无效区为纯黑）
    cv::Mat colorizeDisparity(const cv::Mat& disparity, const cv::Mat& validMask = cv::Mat()) const;

    // 单次扫描深度图并计算 5%~95% 自适应色标及 98%×1.2 自动点云最大深度
    DepthStats computeDepthStats(const cv::Mat& depthMap) const;

    // 深度图指定距离区间 [nearM, farM] 伪彩渲染（近处暖色、远处冷色，无效区为纯黑）
    cv::Mat colorizeDepth(const cv::Mat& depthMap, float nearM, float farM) const;

    // 统一过滤并提取查看器右手系彩色点云（校验有限值/最大深度/邻域跳变/步长）
    std::vector<CloudPoint> extractPointCloud(const cv::Mat& points3D,
                                              const cv::Mat& colorBgr,
                                              float maxDepthM,
                                              int stride = 2,
                                              float maxEdgeJumpPct = 0.0f) const;

    // 导出标准 ASCII .ply 彩色点云，返回实际写入点数（maxEdgeJumpPct>0 时剔除深度跳变飞点）
    size_t savePly(const std::string& filePath,
                   const cv::Mat& points3D,
                   const cv::Mat& colorBgr,
                   float maxDepthM,
                   int stride = 2,
                   float maxEdgeJumpPct = 0.0f) const;
};
