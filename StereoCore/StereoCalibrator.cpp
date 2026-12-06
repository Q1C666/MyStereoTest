// =====================================================================
//  StereoCalibrator.cpp —— 单/双目标定、缓存读写与立体校正实现
// =====================================================================

#include "StereoCalibrator.h"
#include "AppConfig.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>

namespace fs = std::filesystem;

StereoCalibrator::StereoCalibrator(cv::Size boardSize, float squareSizeM)
    : boardSize_(boardSize), squareSizeM_(squareSizeM) {}

std::vector<cv::Point3f> StereoCalibrator::makeObjectPoints() const {
    std::vector<cv::Point3f> pts;
    pts.reserve(static_cast<size_t>(boardSize_.width) * static_cast<size_t>(boardSize_.height));
    for (int y = 0; y < boardSize_.height; ++y) {
        for (int x = 0; x < boardSize_.width; ++x) {
            pts.emplace_back(x * squareSizeM_, y * squareSizeM_, 0.0f);
        }
    }
    return pts;
}

bool StereoCalibrator::findCorners(const cv::Mat& gray,
                                   std::vector<cv::Point2f>& corners) const {
    const int flags = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE;
    if (!cv::findChessboardCorners(gray, boardSize_, corners, flags)) {
        return false;
    }

    cv::cornerSubPix(
        gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
        cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.001));
    return true;
}

bool StereoCalibrator::calibrateMono(const std::string& imgDir,
                                     const char* sideName,
                                     cv::Mat& K, cv::Mat& D, double& rms, cv::Size& imgSize,
                                     std::vector<std::vector<cv::Point2f>>& allCorners,
                                     std::string& errorMsg) const {
    const std::vector<std::string> files = listImages(imgDir);
    if (files.size() < 6) {
        errorMsg = std::string(sideName) + "标定图少于 6 张：" + imgDir;
        return false;
    }

    allCorners.assign(files.size(), {});
    std::vector<std::vector<cv::Point3f>> objectPoints;
    std::vector<std::vector<cv::Point2f>> imagePoints;
    const std::vector<cv::Point3f> board3d = makeObjectPoints();

    for (size_t i = 0; i < files.size(); ++i) {
        cv::Mat gray = cv::imread(files[i], cv::IMREAD_GRAYSCALE);
        if (gray.empty()) continue;
        if (imgSize.width == 0) imgSize = gray.size();
        if (gray.size() != imgSize) continue;

        std::vector<cv::Point2f> corners;
        if (!findCorners(gray, corners)) continue;

        allCorners[i] = corners;
        objectPoints.push_back(board3d);
        imagePoints.push_back(corners);
    }

    if (imagePoints.size() < 6) {
        errorMsg = std::string(sideName) + "成功检出角点的标定图不足 6 张";
        return false;
    }

    K = cv::Mat::eye(3, 3, CV_64F);
    D = cv::Mat::zeros(5, 1, CV_64F);
    std::vector<cv::Mat> rvecs, tvecs;

    // 固定高阶畸变 k3 = 0，防止常规镜头过拟合
    rms = cv::calibrateCamera(
        objectPoints, imagePoints, imgSize, K, D, rvecs, tvecs, cv::CALIB_FIX_K3);
    return true;
}

bool StereoCalibrator::calibrateStereo(const std::vector<std::vector<cv::Point2f>>& cornersL,
                                       const std::vector<std::vector<cv::Point2f>>& cornersR,
                                       StereoCalibData& data,
                                       std::string& errorMsg) const {
    std::vector<std::vector<cv::Point3f>> objCommon;
    std::vector<std::vector<cv::Point2f>> ptsL, ptsR;
    const std::vector<cv::Point3f> board3d = makeObjectPoints();

    if (cornersL.size() != cornersR.size()) {
        errorMsg = "左右标定图数量不一致（左 " + std::to_string(cornersL.size()) +
                   " 张，右 " + std::to_string(cornersR.size()) + " 张），请先核对配对后再标定";
        return false;
    }

    for (size_t i = 0; i < cornersL.size(); ++i) {
        if (!cornersL[i].empty() && !cornersR[i].empty()) {
            objCommon.push_back(board3d);
            ptsL.push_back(cornersL[i]);
            ptsR.push_back(cornersR[i]);
        }
    }

    if (objCommon.size() < 6) {
        errorMsg = "左右相机同时检出角点的公共帧不足 6 对，无法完成双目标定";
        return false;
    }

    cv::Mat E, F;
    // 固定已求得的单目内参，专注求解外参 R 与 T
    data.stereoRms = cv::stereoCalibrate(
        objCommon, ptsL, ptsR,
        data.K1, data.D1, data.K2, data.D2, data.imgSize,
        data.R, data.T, E, F, cv::CALIB_FIX_INTRINSIC);
    return true;
}

void StereoCalibrator::computeRectification(StereoCalibData& data) const {
    cv::stereoRectify(
        data.K1, data.D1, data.K2, data.D2, data.imgSize, data.R, data.T,
        data.R1, data.R2, data.P1, data.P2, data.Q,
        cv::CALIB_ZERO_DISPARITY, 0.0);

    // P2(0, 3) = -f_rect * B（当右相机在右侧时为负），取绝对值得到物理基线（米）
    data.baselineM = std::abs(data.P2.at<double>(0, 3) / data.P2.at<double>(0, 0));

    cv::initUndistortRectifyMap(
        data.K1, data.D1, data.R1, data.P1, data.imgSize, CV_32FC1, data.map1x, data.map1y);
    cv::initUndistortRectifyMap(
        data.K2, data.D2, data.R2, data.P2, data.imgSize, CV_32FC1, data.map2x, data.map2y);
}

bool StereoCalibrator::saveCache(const std::string& cachePath, const StereoCalibData& data) const {
    cv::FileStorage storage(cachePath, cv::FileStorage::WRITE);
    if (!storage.isOpened()) return false;

    storage << "imgWidth"  << data.imgSize.width;
    storage << "imgHeight" << data.imgSize.height;
    storage << "K1"        << data.K1;
    storage << "D1"        << data.D1;
    storage << "K2"        << data.K2;
    storage << "D2"        << data.D2;
    storage << "R"         << data.R;
    storage << "T"         << data.T;
    storage << "rmsL"      << data.rmsL;
    storage << "rmsR"      << data.rmsR;
    storage << "stereoRms" << data.stereoRms;
    return true;
}

bool StereoCalibrator::loadCache(const std::string& cachePath, StereoCalibData& data) const {
    if (!fs::exists(cachePath)) return false;

    try {
        cv::FileStorage storage(cachePath, cv::FileStorage::READ);
        if (!storage.isOpened()) return false;

        int w = 0, h = 0;
        storage["imgWidth"]  >> w;
        storage["imgHeight"] >> h;
        storage["K1"]        >> data.K1;
        storage["D1"]        >> data.D1;
        storage["K2"]        >> data.K2;
        storage["D2"]        >> data.D2;
        storage["R"]         >> data.R;
        storage["T"]         >> data.T;
        storage["rmsL"]      >> data.rmsL;
        storage["rmsR"]      >> data.rmsR;
        storage["stereoRms"] >> data.stereoRms;

        data.imgSize = cv::Size(w, h);
        return w > 0 && h > 0 && !data.K1.empty() && !data.K2.empty() &&
               !data.R.empty() && !data.T.empty();
    } catch (const cv::Exception&) {
        data = StereoCalibData{};
        return false;
    }
}

bool StereoCalibrator::loadOrCalibrate(const std::string& calibDirL,
                                       const std::string& calibDirR,
                                       const std::string& cachePath,
                                       bool forceRecalibrate,
                                       StereoCalibData& outData,
                                       bool& outLoadedFromCache,
                                       std::string& errorMsg) const {
    outLoadedFromCache = false;
    if (!forceRecalibrate && loadCache(cachePath, outData)) {
        outLoadedFromCache = true;
    } else {
        std::vector<std::vector<cv::Point2f>> cornersL, cornersR;
        cv::Size sizeL, sizeR;

        if (!calibrateMono(calibDirL, "左相机", outData.K1, outData.D1, outData.rmsL, sizeL, cornersL, errorMsg)) {
            return false;
        }
        if (!calibrateMono(calibDirR, "右相机", outData.K2, outData.D2, outData.rmsR, sizeR, cornersR, errorMsg)) {
            return false;
        }
        if (sizeL != sizeR) {
            errorMsg = "左右相机标定图片分辨率不一致";
            return false;
        }
        outData.imgSize = sizeL;

        if (!calibrateStereo(cornersL, cornersR, outData, errorMsg)) {
            return false;
        }
        saveCache(cachePath, outData);
    }

    computeRectification(outData);
    return true;
}

bool StereoCalibrator::rectifyImagePair(const StereoCalibData& calib,
                                        const cv::Mat& rawL, const cv::Mat& rawR,
                                        cv::Mat& rectL, cv::Mat& rectR,
                                        std::string& errorMsg) const {
    if (rawL.empty() || rawR.empty()) {
        errorMsg = "输入图像为空，无法校正";
        return false;
    }
    if (rawL.size() != rawR.size()) {
        errorMsg = "左右图像分辨率不一致";
        return false;
    }
    if (rawL.size() != calib.imgSize) {
        errorMsg = "输入图像分辨率 (" + std::to_string(rawL.cols) + "x" + std::to_string(rawL.rows) +
                   ") 与标定分辨率 (" + std::to_string(calib.imgSize.width) + "x" +
                   std::to_string(calib.imgSize.height) + ") 不一致";
        return false;
    }

    cv::remap(rawL, rectL, calib.map1x, calib.map1y, cv::INTER_LINEAR);
    cv::remap(rawR, rectR, calib.map2x, calib.map2y, cv::INTER_LINEAR);
    return true;
}
