#pragma once
// =====================================================================
//  StereoMatcher.h —— SGBM 立体匹配、可选 WLS 滤波与 3D 坐标反投影
// =====================================================================

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/ximgproc/disparity_filter.hpp>

#include "AppConfig.h"
#include "StereoCalibrator.h"

// 立体匹配与三维测距输出
struct StereoResult {
    cv::Mat disparity;          // CV_32FC1：视差图（像素；有效区以 depthMap > 0 为准，会聚模式允许负视差）
    cv::Mat depthMap;           // CV_32FC1：深度图 Z（米），<=0 表示无效
    cv::Mat points3D;           // CV_32FC3：每像素 (X, Y, Z) 相机坐标系 3D 坐标（米）

    double validRatioPct = 0.0; // 有效像素百分比（%）
    double medianDepthM = 0.0;  // 有效深度中位数（米）
    int usedMinDisp = 0;        // 实际使用的最小视差起点（会聚双目自动估计）
    int usedNumDisp = 0;        // 实际使用的视差搜索宽度
    StereoAlgorithm usedAlgorithm = StereoAlgorithm::SGBM; // 本次实际使用的匹配算法
    bool usedWls = false;       // 本次是否启用了 WLS 滤波
    cv::Rect roiRect;           // 命中自动激光区时为裁切矩形，否则为空（全图）
};

// 立体匹配器：内部缓存 OpenCV SGBM 与 WLS 滤波器实例，参数不变时不重复创建
class StereoMatcher {
public:
    // 自动检测校正左图中的绿色激光投射区域（无明显绿激光时返回 false 回退全图）
    static bool detectGreenLaserRoi(const cv::Mat& bgrL,
                                    cv::Mat& outMask,
                                    cv::Rect& outRect);

    // 极保守的保边小针孔修补：仅对窄缝且两侧视差连续的像素线性插值，不跨深度断层、不扩散大洞
    static void fillSmallPinholes(cv::Mat& disparity,
                                  cv::Mat& validMask,
                                  const cv::Mat& allowedMask = cv::Mat(),
                                  int maxGapPx = 5,
                                  float maxDispDiff = 2.5f);

    StereoResult compute(const cv::Mat& smallL,
                         const cv::Mat& smallR,
                         const StereoCalibData& calib,
                         double scale,
                         const MatcherParams& params);

private:
    void ensureMatchers(const MatcherParams& params, int minDisp, int numDisp);
    static void estimateDisparityWindow(const cv::Mat& grayL,
                                        const cv::Mat& grayR,
                                        const cv::Mat& Qscaled,
                                        bool isConvergent,
                                        bool autoNumDisp,
                                        int manualNumDisp,
                                        int& outMinDisp,
                                        int& outNumDisp,
                                        const cv::Mat& roiMask = cv::Mat(),
                                        const cv::Mat& validBorderMask = cv::Mat(),
                                        cv::Mat* outCoarseDisp = nullptr,
                                        float* outCoarseInvalid = nullptr);

    bool initialized_ = false;
    MatcherParams cachedParams_;
    int cachedMinDisp_ = 0;
    int cachedNumDisp_ = 0;
    cv::Ptr<cv::StereoSGBM> leftMatcher_;
    cv::Ptr<cv::StereoMatcher> rightMatcher_;
    cv::Ptr<cv::ximgproc::DisparityWLSFilter> wlsFilter_;
};
