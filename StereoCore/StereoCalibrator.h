#pragma once
// =====================================================================
//  StereoCalibrator.h —— 单/双目标定、缓存读写与立体校正模块
// =====================================================================

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/core.hpp>

#include <string>
#include <vector>

// 双目标定与立体校正全套几何参数
struct StereoCalibData {
    cv::Size imgSize;                // 标定图像原始分辨率

    // 单目标定结果（1 = 左相机，2 = 右相机）
    cv::Mat K1, D1;
    cv::Mat K2, D2;
    double rmsL = 0.0;
    double rmsR = 0.0;

    // 双目外参（左相机 -> 右相机）
    cv::Mat R, T;
    double stereoRms = 0.0;

    // 立体校正矩阵与严格基线
    cv::Mat R1, R2;
    cv::Mat P1, P2;
    cv::Mat Q;
    double baselineM = 0.0;

    // 去畸变 + 立体校正像素重映射查找表
    cv::Mat map1x, map1y;
    cv::Mat map2x, map2y;
};

class StereoCalibrator {
public:
    StereoCalibrator(cv::Size boardSize, float squareSizeM);

    // 优先从缓存加载标定参数；无缓存或强制重标定时执行标定并写入缓存，最后计算立体校正映射表
    bool loadOrCalibrate(const std::string& calibDirL,
                         const std::string& calibDirR,
                         const std::string& cachePath,
                         bool forceRecalibrate,
                         StereoCalibData& outData,
                         bool& outLoadedFromCache,
                         std::string& errorMsg) const;

    // 对一对原始图像执行去畸变与立体校正（同时校验尺寸是否与标定一致）
    bool rectifyImagePair(const StereoCalibData& calib,
                          const cv::Mat& rawL, const cv::Mat& rawR,
                          cv::Mat& rectL, cv::Mat& rectR,
                          std::string& errorMsg) const;

private:
    cv::Size boardSize_;
    float squareSizeM_;

    std::vector<cv::Point3f> makeObjectPoints() const;
    bool findCorners(const cv::Mat& gray, std::vector<cv::Point2f>& corners) const;

    bool calibrateMono(const std::string& imgDir,
                       const char* sideName,
                       cv::Mat& K, cv::Mat& D, double& rms, cv::Size& imgSize,
                       std::vector<std::vector<cv::Point2f>>& allCorners,
                       std::string& errorMsg) const;

    bool calibrateStereo(const std::vector<std::vector<cv::Point2f>>& cornersL,
                         const std::vector<std::vector<cv::Point2f>>& cornersR,
                         StereoCalibData& data,
                         std::string& errorMsg) const;

    void computeRectification(StereoCalibData& data) const;
    bool saveCache(const std::string& cachePath, const StereoCalibData& data) const;
    bool loadCache(const std::string& cachePath, StereoCalibData& data) const;
};
