#pragma once
// =====================================================================
//  PatchMatchMatcher.h —— 通用倾斜平面立体匹配（PatchMatch Stereo）
// =====================================================================

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/core.hpp>

// 纯传统通用倾斜平面匹配：为每个像素估计局部斜平面 d(u, v) = d0 + a*(u - u0) + b*(v - v0)，
// 自适应任意斜面/曲面透视变形，并通过自适应支持权重保持真实物体边界、LR-Check 剔除单目遮挡。
class PatchMatchMatcher {
public:
    // bgrL / bgrR       : 校正行带彩色图（CV_8UC3，用于自适应保边权重 ASW）
    // normGrayL / R     : 局部对比度归一化灰度图（CV_8UC1，抗左右视角亮度与反光差异）
    // minDisp / numDisp : 视差搜索区间 [minDisp, minDisp + numDisp)
    // outDisp           : 输出亚像素视差图（CV_32FC1）
    // outValidMask      : 输出有效像素掩码（CV_8UC1，255=有效，0=遮挡/无效）
    // seedDispCoarse    : 可选低分辨率粗搜视差引导（CV_32FC1，允许任意尺寸比例，自动按宽度换算）
    // invalidSeedThresh : seedDispCoarse 中 <= 此值的像素视为无粗引导
    // roiMaskL          : 可选左图有效计算区（CV_8UC1，非空时跳过无关背景提速）
    // smoothGuide       : 主动光高频条纹场景平滑 ASW 引导图，避免把投射条纹当物体边界
    // denseFullSeed     : true 表示 seedDispCoarse 为全分辨率高质量初值（如 SGBM），在细层参与双源择优
    static void compute(const cv::Mat& bgrL,
                        const cv::Mat& bgrR,
                        const cv::Mat& normGrayL,
                        const cv::Mat& normGrayR,
                        int minDisp,
                        int numDisp,
                        cv::Mat& outDisp,
                        cv::Mat& outValidMask,
                        const cv::Mat& seedDispCoarse = cv::Mat(),
                        float invalidSeedThresh = -1e8f,
                        const cv::Mat& roiMaskL = cv::Mat(),
                        bool smoothGuide = false,
                        bool denseFullSeed = false);
};
