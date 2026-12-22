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
    // 对高分辨率图像先等比缩放到 <=1280 px 做粗检，同时滤除屏幕摩尔纹并大幅提速
    constexpr int kDetectMaxDim = 1280;
    const int maxDim = std::max(gray.cols, gray.rows);
    const double scale = (maxDim > kDetectMaxDim)
        ? (static_cast<double>(kDetectMaxDim) / static_cast<double>(maxDim))
        : 1.0;

    cv::Mat work;
    if (scale < 1.0) {
        cv::resize(gray, work, cv::Size(), scale, scale, cv::INTER_AREA);
    } else {
        work = gray;
    }

    // 1. 优先在降采样图上使用经典检测器（INTER_AREA 已抹平高分屏幕摩尔纹，且 FILTER_QUADS 抗背景格栅误检）
    const int classicFlags =
        cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FILTER_QUADS;
    bool found = cv::findChessboardCorners(work, boardSize_, corners, classicFlags);
    bool usedClassic = found;

    // 2. 兜底使用 OpenCV 4 SB 检测器（应对强反光、大畸变或轻微失焦导致黑格轮廓断裂的场景）
    if (!found) {
        const int sbFlags = cv::CALIB_CB_NORMALIZE_IMAGE | (scale < 1.0 ? 0 : cv::CALIB_CB_ACCURACY);
        found = cv::findChessboardCornersSB(work, boardSize_, corners, sbFlags);
    }
    if (!found || corners.size() < 2) {
        return false;
    }

    // 将缩放图角点精确映射回原图坐标系
    if (scale < 1.0) {
        const float invScaleX = static_cast<float>(gray.cols) / static_cast<float>(work.cols);
        const float invScaleY = static_cast<float>(gray.rows) / static_cast<float>(work.rows);
        for (cv::Point2f& pt : corners) {
            pt.x = (pt.x + 0.5f) * invScaleX - 0.5f;
            pt.y = (pt.y + 0.5f) * invScaleY - 0.5f;
        }
    }

    // 3. 在原图分辨率上做自适应窗口亚像素精修（仅在缩图映射或经典算法检出时执行）
    if (scale < 1.0 || usedClassic) {
        // 按相邻角点间距的 1/4 限制搜索半径，防止小方格越界或大分辨率搜索窗口过小
        float minStep = static_cast<float>(maxDim);
        for (int y = 0; y < boardSize_.height; ++y) {
            for (int x = 0; x + 1 < boardSize_.width; ++x) {
                const size_t idx = static_cast<size_t>(y) * boardSize_.width + x;
                minStep = std::min(minStep, static_cast<float>(cv::norm(corners[idx] - corners[idx + 1])));
            }
        }
        const int winRadius = std::clamp(static_cast<int>(minStep * 0.25f), 5, 25);

        cv::Mat refineImg = gray;
        if (scale < 0.7) {
            // 超高分原图轻度平滑以抑制屏幕子像素点阵对梯度精修的干扰
            cv::GaussianBlur(gray, refineImg, cv::Size(5, 5), 1.0);
        }
        cv::cornerSubPix(
            refineImg, corners, cv::Size(winRadius, winRadius), cv::Size(-1, -1),
            cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.001));
    }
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
                                       size_t& outFirstPairIdx,
                                       std::vector<cv::Point2f>& outFirstCornersL,
                                       std::vector<cv::Point2f>& outFirstCornersR,
                                       std::string& errorMsg) const {
    std::vector<std::vector<cv::Point3f>> objCommon;
    std::vector<std::vector<cv::Point2f>> ptsL, ptsR;
    const std::vector<cv::Point3f> board3d = makeObjectPoints();
    outFirstPairIdx = static_cast<size_t>(-1);

    if (cornersL.size() != cornersR.size()) {
        errorMsg = "左右标定图数量不一致（左 " + std::to_string(cornersL.size()) +
                   " 张，右 " + std::to_string(cornersR.size()) + " 张），请先核对配对后再标定";
        return false;
    }

    const int cols = boardSize_.width;
    const int rows = boardSize_.height;
    const size_t expected = static_cast<size_t>(cols) * static_cast<size_t>(rows);

    for (size_t i = 0; i < cornersL.size(); ++i) {
        if (cornersL[i].size() == expected && cornersR[i].size() == expected) {
            std::vector<cv::Point2f> alignedR = cornersR[i];
            // 对齐左右角点网格方向，防止对称棋盘格在 SB 检测下左右首尾颠倒 180°
            const cv::Point2f rowL = cornersL[i][cols - 1] - cornersL[i][0];
            const cv::Point2f colL = cornersL[i][static_cast<size_t>(rows - 1) * cols] - cornersL[i][0];
            const cv::Point2f rowR = alignedR[cols - 1] - alignedR[0];
            const cv::Point2f colR = alignedR[static_cast<size_t>(rows - 1) * cols] - alignedR[0];

            const bool flipRow = (rowL.x * rowR.x + rowL.y * rowR.y) < 0.0f;
            const bool flipCol = (colL.x * colR.x + colL.y * colR.y) < 0.0f;
            if (flipRow) {
                for (int r = 0; r < rows; ++r) {
                    std::reverse(alignedR.begin() + r * cols, alignedR.begin() + (r + 1) * cols);
                }
            }
            if (flipCol) {
                for (int r = 0; r < rows / 2; ++r) {
                    const int opp = rows - 1 - r;
                    std::swap_ranges(
                        alignedR.begin() + r * cols,
                        alignedR.begin() + (r + 1) * cols,
                        alignedR.begin() + opp * cols);
                }
            }

            if (outFirstPairIdx == static_cast<size_t>(-1)) {
                outFirstPairIdx = i;
            }
            objCommon.push_back(board3d);
            ptsL.push_back(cornersL[i]);
            ptsR.push_back(std::move(alignedR));
        }
    }

    if (objCommon.size() < 6) {
        errorMsg = "左右相机同时检出角点的公共帧不足 6 对，无法完成双目标定";
        return false;
    }

    outFirstCornersL = ptsL.front();
    outFirstCornersR = ptsR.front();

    cv::Mat E, F;
    // 固定已求得的单目内参，专注求解外参 R 与 T
    data.stereoRms = cv::stereoCalibrate(
        objCommon, ptsL, ptsR,
        data.K1, data.D1, data.K2, data.D2, data.imgSize,
        data.R, data.T, E, F, cv::CALIB_FIX_INTRINSIC);
    data.validPairCount = static_cast<int>(objCommon.size());
    return true;
}

cv::Mat StereoCalibrator::buildCornerPreview(const std::string& pathL,
                                             const std::string& pathR,
                                             const std::vector<cv::Point2f>& cornersL,
                                             const std::vector<cv::Point2f>& cornersR) const {
    cv::Mat imgL = cv::imread(pathL);
    cv::Mat imgR = cv::imread(pathR);
    if (imgL.empty() || imgR.empty() || imgL.size() != imgR.size()) {
        return {};
    }

    constexpr int kSideMaxWidth = 800;
    const double scale = (imgL.cols > kSideMaxWidth)
        ? (static_cast<double>(kSideMaxWidth) / static_cast<double>(imgL.cols))
        : 1.0;

    auto drawOne = [&](const cv::Mat& src, const std::vector<cv::Point2f>& pts, const char* tag) {
        cv::Mat vis;
        if (scale < 1.0) {
            cv::resize(src, vis, cv::Size(), scale, scale, cv::INTER_AREA);
        } else {
            vis = src.clone();
        }
        const float sx = static_cast<float>(vis.cols) / static_cast<float>(src.cols);
        const float sy = static_cast<float>(vis.rows) / static_cast<float>(src.rows);
        std::vector<cv::Point2f> scaledPts;
        scaledPts.reserve(pts.size());
        for (const cv::Point2f& p : pts) {
            scaledPts.emplace_back(p.x * sx, p.y * sy);
        }
        cv::drawChessboardCorners(vis, boardSize_, scaledPts, true);
        if (!scaledPts.empty()) {
            // 高亮标注 0 号起点，便于肉眼核对左右角点顺序是否一致
            cv::circle(vis, scaledPts.front(), 9, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
            cv::putText(vis, "0", scaledPts.front() + cv::Point2f(8.0f, -8.0f),
                        cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
        }
        cv::putText(vis, tag, cv::Point(14, 30),
                    cv::FONT_HERSHEY_SIMPLEX, 0.85, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
        return vis;
    };

    cv::Mat visL = drawOne(imgL, cornersL, "L");
    cv::Mat visR = drawOne(imgR, cornersR, "R");
    cv::Mat combined;
    cv::hconcat(visL, visR, combined);
    return combined;
}

void StereoCalibrator::computeRectification(StereoCalibData& data) {
    // 兼容旧版未纠偏的缓存文件：若 Tx > 0 说明物理左右绑反，自动在内存完成严格外参对调
    if (!data.T.empty() && data.T.at<double>(0) > 0.0) {
        std::swap(data.K1, data.K2);
        std::swap(data.D1, data.D2);
        std::swap(data.rmsL, data.rmsR);
        data.R = data.R.t();
        data.T = -data.R * data.T;
        data.swapLeftRight = !data.swapLeftRight;
    }

    // 计算两相机光轴相对夹角（度）
    const double traceR = data.R.at<double>(0, 0) + data.R.at<double>(1, 1) + data.R.at<double>(2, 2);
    const double cosAngle = std::clamp((traceR - 1.0) * 0.5, -1.0, 1.0);
    data.convergenceAngleDeg = std::acos(cosAngle) * (180.0 / CV_PI);
    data.isConvergent = (data.convergenceAngleDeg >= 10.0);

    if (!data.isConvergent) {
        // 常规平行双目：保持标准零视差无黑边校正，保证远中距场景与基准完全一致
        cv::stereoRectify(
            data.K1, data.D1, data.K2, data.D2, data.imgSize, data.R, data.T,
            data.R1, data.R2, data.P1, data.P2, data.Q,
            cv::CALIB_ZERO_DISPARITY, 0.0);
        data.baselineM = std::abs(data.P2.at<double>(0, 3) / data.P2.at<double>(0, 0));
    } else {
        // 大夹角会聚双目（如固定内八字微距支架）：
        // 先求严格极线旋转 R1/R2，再按原图投影包围盒重建统一焦距、共同 cy 与对齐光心的 cx1/cx2，
        // 避免标准 CALIB_ZERO_DISPARITY 将有效画面甩出视口外
        cv::stereoRectify(
            data.K1, data.D1, data.K2, data.D2, data.imgSize, data.R, data.T,
            data.R1, data.R2, data.P1, data.P2, data.Q,
            0, 1.0, data.imgSize);

        const int w = data.imgSize.width;
        const int h = data.imgSize.height;
        auto computeBounds = [&](const cv::Mat& K, const cv::Mat& D, const cv::Mat& Rrect,
                                 double& minX, double& maxX, double& minY, double& maxY,
                                 cv::Point2f& centerNorm) {
            std::vector<cv::Point2f> pts;
            pts.reserve(85);
            for (int i = 0; i <= 20; ++i) {
                const float x = i * static_cast<float>(w - 1) / 20.0f;
                pts.emplace_back(x, 0.0f);
                pts.emplace_back(x, static_cast<float>(h - 1));
            }
            for (int i = 0; i <= 20; ++i) {
                const float y = i * static_cast<float>(h - 1) / 20.0f;
                pts.emplace_back(0.0f, y);
                pts.emplace_back(static_cast<float>(w - 1), y);
            }
            pts.emplace_back(w * 0.5f, h * 0.5f);

            std::vector<cv::Point2f> normPts;
            cv::undistortPoints(pts, normPts, K, D, Rrect);
            centerNorm = normPts.back();

            minX = minY = 1e9;
            maxX = maxY = -1e9;
            for (size_t i = 0; i + 1 < normPts.size(); ++i) {
                minX = std::min(minX, static_cast<double>(normPts[i].x));
                maxX = std::max(maxX, static_cast<double>(normPts[i].x));
                minY = std::min(minY, static_cast<double>(normPts[i].y));
                maxY = std::max(maxY, static_cast<double>(normPts[i].y));
            }
        };

        double minXL, maxXL, minYL, maxYL, minXR, maxXR, minYR, maxYR;
        cv::Point2f cL, cR;
        computeBounds(data.K1, data.D1, data.R1, minXL, maxXL, minYL, maxYL, cL);
        computeBounds(data.K2, data.D2, data.R2, minXR, maxXR, minYR, maxYR, cR);

        const double halfSpanX = std::max({
            std::abs(maxXL - cL.x), std::abs(cL.x - minXL),
            std::abs(maxXR - cR.x), std::abs(cR.x - minXR)
        });
        const double spanY = std::max(maxYL, maxYR) - std::min(minYL, minYR);
        const double fNew = std::min((w - 1) / std::max(1e-6, 2.0 * halfSpanX),
                                     (h - 1) / std::max(1e-6, spanY));

        const double cy  = -std::min(minYL, minYR) * fNew + 0.5 * ((h - 1) - spanY * fNew);
        const double cx1 = 0.5 * (w - 1) - static_cast<double>(cL.x) * fNew;
        const double cx2 = 0.5 * (w - 1) - static_cast<double>(cR.x) * fNew;
        const double B   = cv::norm(data.T);

        data.baselineM = B;
        data.P1 = cv::Mat(cv::Matx34d(
            fNew, 0.0,  cx1, 0.0,
            0.0,  fNew, cy,  0.0,
            0.0,  0.0,  1.0, 0.0));
        data.P2 = cv::Mat(cv::Matx34d(
            fNew, 0.0,  cx2, -fNew * B,
            0.0,  fNew, cy,  0.0,
            0.0,  0.0,  1.0, 0.0));
        // 与 P1/P2 严格对应的 Q：Z = fNew * B / (d + cx2 - cx1)
        data.Q = cv::Mat(cv::Matx44d(
            1.0, 0.0, 0.0,     -cx1,
            0.0, 1.0, 0.0,     -cy,
            0.0, 0.0, 0.0,     fNew,
            0.0, 0.0, 1.0 / B, (cx2 - cx1) / B));
    }

    cv::initUndistortRectifyMap(
        data.K1, data.D1, data.R1, data.P1, data.imgSize, CV_32FC1, data.map1x, data.map1y);
    cv::initUndistortRectifyMap(
        data.K2, data.D2, data.R2, data.P2, data.imgSize, CV_32FC1, data.map2x, data.map2y);
}

bool StereoCalibrator::saveCache(const std::string& cachePath, const StereoCalibData& data) {
    std::error_code ec;
    const fs::path parent = fs::path(cachePath).parent_path();
    if (!parent.empty()) {
        fs::create_directories(parent, ec);
        if (ec) return false;
    }

    try {
        cv::FileStorage storage(cachePath, cv::FileStorage::WRITE);
        if (!storage.isOpened()) return false;

        storage << "imgWidth"       << data.imgSize.width;
        storage << "imgHeight"      << data.imgSize.height;
        storage << "boardWidth"     << data.boardSize.width;
        storage << "boardHeight"    << data.boardSize.height;
        storage << "squareSizeM"    << data.squareSizeM;
        storage << "validPairCount" << data.validPairCount;
        storage << "K1"             << data.K1;
        storage << "D1"             << data.D1;
        storage << "K2"             << data.K2;
        storage << "D2"             << data.D2;
        storage << "R"              << data.R;
        storage << "T"              << data.T;
        storage << "rmsL"           << data.rmsL;
        storage << "rmsR"           << data.rmsR;
        storage << "stereoRms"      << data.stereoRms;
        storage << "swapLeftRight"  << (data.swapLeftRight ? 1 : 0);
        return true;
    } catch (const cv::Exception&) {
        return false;
    }
}

bool StereoCalibrator::loadCache(const std::string& cachePath, StereoCalibData& data) {
    if (!fs::exists(cachePath)) return false;

    try {
        cv::FileStorage storage(cachePath, cv::FileStorage::READ);
        if (!storage.isOpened()) return false;

        int w = 0, h = 0;
        int bw = 0, bh = 0;
        int swapped = 0;
        storage["imgWidth"]  >> w;
        storage["imgHeight"] >> h;
        if (!storage["boardWidth"].empty())     storage["boardWidth"]     >> bw;
        if (!storage["boardHeight"].empty())    storage["boardHeight"]    >> bh;
        if (!storage["squareSizeM"].empty())    storage["squareSizeM"]    >> data.squareSizeM;
        if (!storage["validPairCount"].empty()) storage["validPairCount"] >> data.validPairCount;
        if (!storage["swapLeftRight"].empty())  storage["swapLeftRight"]  >> swapped;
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
        data.boardSize = (bw >= 2 && bh >= 2) ? cv::Size(bw, bh) : cv::Size();
        data.swapLeftRight = (swapped != 0);
        return w > 0 && h > 0 && !data.K1.empty() && !data.K2.empty() &&
               !data.R.empty() && !data.T.empty();
    } catch (const cv::Exception&) {
        data = StereoCalibData{};
        return false;
    }
}

bool StereoCalibrator::loadCacheAndRectify(const std::string& cachePath,
                                           StereoCalibData& outData,
                                           std::string& errorMsg) {
    outData = StereoCalibData{};
    if (!loadCache(cachePath, outData)) {
        errorMsg = "未找到有效标定文件：" + cachePath;
        return false;
    }
    computeRectification(outData);
    return true;
}

bool StereoCalibrator::calibrateAndSave(const std::string& calibDirL,
                                        const std::string& calibDirR,
                                        const std::string& cachePath,
                                        StereoCalibData& outData,
                                        std::string& errorMsg) const {
    outData = StereoCalibData{};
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
    outData.imgSize     = sizeL;
    outData.boardSize   = boardSize_;
    outData.squareSizeM = squareSizeM_;

    size_t firstPairIdx = static_cast<size_t>(-1);
    std::vector<cv::Point2f> firstCornersL, firstCornersR;
    if (!calibrateStereo(cornersL, cornersR, outData,
                         firstPairIdx, firstCornersL, firstCornersR, errorMsg)) {
        return false;
    }

    // 计算立体校正（若检测到 Tx > 0 左右绑反，内部会自动完成物理外参对调并置 swapLeftRight=true）
    computeRectification(outData);

    if (!saveCache(cachePath, outData)) {
        errorMsg = "标定完成，但写入标定文件失败：" + cachePath;
        return false;
    }

    // 读取第一对有效标定图生成角点可视化示例（仅内存，不写盘）
    const std::vector<std::string> filesL = listImages(calibDirL);
    const std::vector<std::string> filesR = listImages(calibDirR);
    if (firstPairIdx < filesL.size() && firstPairIdx < filesR.size()) {
        outData.cornerPreviewBgr = buildCornerPreview(
            filesL[firstPairIdx], filesR[firstPairIdx], firstCornersL, firstCornersR);
        outData.cornerPreviewName =
            fs::path(filesL[firstPairIdx]).filename().string() + " <-> " +
            fs::path(filesR[firstPairIdx]).filename().string();
    }
    return true;
}

bool StereoCalibrator::loadOrCalibrate(const std::string& calibDirL,
                                       const std::string& calibDirR,
                                       const std::string& cachePath,
                                       bool forceRecalibrate,
                                       StereoCalibData& outData,
                                       bool& outLoadedFromCache,
                                       std::string& errorMsg) const {
    outLoadedFromCache = false;
    std::string cacheErr;
    if (!forceRecalibrate && loadCacheAndRectify(cachePath, outData, cacheErr)) {
        outLoadedFromCache = true;
        return true;
    }
    return calibrateAndSave(calibDirL, calibDirR, cachePath, outData, errorMsg);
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

    // 若标定检测到物理左右绑反，自动对调输入帧后再送入校正映射表
    const cv::Mat& srcL = calib.swapLeftRight ? rawR : rawL;
    const cv::Mat& srcR = calib.swapLeftRight ? rawL : rawR;
    cv::remap(srcL, rectL, calib.map1x, calib.map1y, cv::INTER_LINEAR);
    cv::remap(srcR, rectR, calib.map2x, calib.map2y, cv::INTER_LINEAR);
    return true;
}
