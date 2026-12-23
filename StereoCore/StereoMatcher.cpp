// =====================================================================
//  StereoMatcher.cpp —— SGBM + 可选 WLS 滤波 + cv::reprojectImageTo3D
// =====================================================================

#include "StereoMatcher.h"
#include "PatchMatchMatcher.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

// OpenCV StereoSGBM 要求 numDisparities 严格小于图像宽度，否则触发无符号下溢内存崩溃
int maxSafeNumDisp(int cols) {
    return std::max(16, ((cols - 32) / 16) * 16);
}

// 局部零均值方差归一化（削弱左右视角光照差异与镜面反光，同时提升自然光与主动光匹配稳定性）
cv::Mat normalizeLocalContrast(const cv::Mat& gray) {
    cv::Mat f, mean, sq, var, stdImg, out;
    gray.convertTo(f, CV_32F);
    cv::GaussianBlur(f, mean, cv::Size(0, 0), 9.0);
    cv::GaussianBlur(f.mul(f), sq, cv::Size(0, 0), 9.0);
    cv::max(sq - mean.mul(mean), 0.0f, var);
    cv::sqrt(var, stdImg);
    cv::Mat norm = ((f - mean) / (stdImg + 12.0f)) * 45.0f + 128.0f;
    norm.convertTo(out, CV_8U);
    return out;
}

}  // namespace

void StereoMatcher::ensureMatchers(const MatcherParams& params, int minDisp, int numDisp) {
    if (initialized_ && params == cachedParams_ &&
        minDisp == cachedMinDisp_ && numDisp == cachedNumDisp_) {
        return;
    }

    const int bs = params.blockSize;
    const int cn = 1;
    // 启用 WLS 时设 disp12MaxDiff = -1，由 WLS 滤波器的左右一致性置信度统一处理遮挡区
    const int disp12MaxDiff = params.useWlsFilter ? -1 : 1;

    // shortcut: MODE_HH holds a full 3D cost volume (~1GB at 1400x933x384); fall back to MODE_SGBM_3WAY if high procWidth causes memory pressure.
    leftMatcher_ = cv::StereoSGBM::create(
        minDisp,
        numDisp,
        bs,
        8 * cn * bs * bs,
        48 * cn * bs * bs,
        disp12MaxDiff,
        63,
        10,
        100,
        2,
        cv::StereoSGBM::MODE_HH);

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
    cachedMinDisp_ = minDisp;
    cachedNumDisp_ = numDisp;
    initialized_ = true;
}

bool StereoMatcher::detectGreenLaserRoi(const cv::Mat& bgrL,
                                        cv::Mat& outMask,
                                        cv::Rect& outRect) {
    outMask.release();
    outRect = cv::Rect();
    if (bgrL.empty() || bgrL.type() != CV_8UC3 || bgrL.cols < 64 || bgrL.rows < 64) {
        return false;
    }

    // shortcut: assumes green active-light laser (G > max(R,B)); extend to selectable hue if red/IR laser is added.
    cv::Mat ch[3];
    cv::split(bgrL, ch);
    cv::Mat maxRB, greenExcess;
    cv::max(ch[0], ch[2], maxRB);
    cv::subtract(ch[1], maxRB, greenExcess);

    const int minStrongPx = std::max(64, static_cast<int>(bgrL.total() * 0.0015));
    if (cv::countNonZero(greenExcess >= 25) < minStrongPx) {
        return false;
    }

    cv::Mat bin;
    const double otsuT = cv::threshold(greenExcess, bin, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
    const double thresh = std::clamp(otsuT, 22.0, 75.0);
    cv::threshold(greenExcess, bin, thresh, 255, cv::THRESH_BINARY);

    // 闭运算将网格细线粘连为整块，再保留显著主块并求凸包贴合斜四边形激光区
    const int closeK = (std::clamp(bgrL.cols / 55, 11, 31) | 1);
    cv::Mat closed;
    cv::morphologyEx(
        bin, closed, cv::MORPH_CLOSE,
        cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(closeK, closeK)));

    cv::Mat labels, stats, centroids;
    const int numLabels = cv::connectedComponentsWithStats(closed, labels, stats, centroids, 8, CV_32S);
    int maxArea = 0;
    for (int i = 1; i < numLabels; ++i) {
        maxArea = std::max(maxArea, stats.at<int>(i, cv::CC_STAT_AREA));
    }
    if (maxArea < 64) {
        return false;
    }

    const int keepArea = std::max(64, static_cast<int>(maxArea * 0.15));
    std::vector<cv::Point> pts;
    pts.reserve(static_cast<size_t>(maxArea));
    for (int r = 0; r < labels.rows; ++r) {
        const int* pl = labels.ptr<int>(r);
        for (int c = 0; c < labels.cols; ++c) {
            const int lbl = pl[c];
            if (lbl > 0 && stats.at<int>(lbl, cv::CC_STAT_AREA) >= keepArea) {
                pts.emplace_back(c, r);
            }
        }
    }
    if (pts.size() < 3) {
        return false;
    }

    std::vector<cv::Point> hull;
    cv::convexHull(pts, hull);
    outMask = cv::Mat::zeros(bgrL.size(), CV_8UC1);
    cv::fillConvexPoly(outMask, hull, cv::Scalar(255));

    const int pad = std::clamp(bgrL.cols / 70, 10, 24);
    cv::dilate(
        outMask, outMask,
        cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(2 * pad + 1, 2 * pad + 1)));

    const int maskArea = cv::countNonZero(outMask);
    if (maskArea < 64 || maskArea > static_cast<int>(bgrL.total() * 0.85)) {
        outMask.release();
        return false;
    }

    outRect = cv::boundingRect(outMask) & cv::Rect(0, 0, bgrL.cols, bgrL.rows);
    if (outRect.width < 32 || outRect.height < 32) {
        outMask.release();
        outRect = cv::Rect();
        return false;
    }
    return true;
}

void StereoMatcher::fillSmallPinholes(cv::Mat& disparity,
                                      cv::Mat& validMask,
                                      const cv::Mat& allowedMask,
                                      int maxGapPx,
                                      float maxDispDiff) {
    if (disparity.empty() || validMask.empty() ||
        disparity.size() != validMask.size() || maxGapPx <= 0) {
        return;
    }

    const int rows = disparity.rows;
    const int cols = disparity.cols;
    const bool hasAllowed = !allowedMask.empty() && allowedMask.size() == validMask.size();

    cv::Mat outDisp = disparity.clone();
    cv::Mat outMask = validMask.clone();

    for (int r = 0; r < rows; ++r) {
        const uchar* vm = validMask.ptr<uchar>(r);
        const uchar* am = hasAllowed ? allowedMask.ptr<uchar>(r) : nullptr;
        const float* dr = disparity.ptr<float>(r);
        float* od = outDisp.ptr<float>(r);
        uchar* om = outMask.ptr<uchar>(r);

        for (int c = 0; c < cols; ++c) {
            if (vm[c] != 0 || (am && am[c] == 0)) {
                continue;
            }

            float sumVal = 0.0f;
            int dirs = 0;

            // 水平方向：寻找左右最近有效点，总缝宽 <= maxGapPx 且两侧视差连续
            int lDist = 0;
            for (int d = 1; d <= maxGapPx && c - d >= 0; ++d) {
                if (vm[c - d] != 0) { lDist = d; break; }
            }
            if (lDist > 0) {
                const int maxR = maxGapPx + 1 - lDist;
                int rDist = 0;
                for (int d = 1; d <= maxR && c + d < cols; ++d) {
                    if (vm[c + d] != 0) { rDist = d; break; }
                }
                if (rDist > 0) {
                    const float dL = dr[c - lDist];
                    const float dR = dr[c + rDist];
                    if (std::abs(dL - dR) <= maxDispDiff) {
                        sumVal += (dL * rDist + dR * lDist) / static_cast<float>(lDist + rDist);
                        ++dirs;
                    }
                }
            }

            // 竖直方向：寻找上下最近有效点，总缝宽 <= maxGapPx 且两侧视差连续
            int uDist = 0;
            for (int d = 1; d <= maxGapPx && r - d >= 0; ++d) {
                if (validMask.at<uchar>(r - d, c) != 0) { uDist = d; break; }
            }
            if (uDist > 0) {
                const int maxD = maxGapPx + 1 - uDist;
                int dDist = 0;
                for (int d = 1; d <= maxD && r + d < rows; ++d) {
                    if (validMask.at<uchar>(r + d, c) != 0) { dDist = d; break; }
                }
                if (dDist > 0) {
                    const float dU = disparity.at<float>(r - uDist, c);
                    const float dD = disparity.at<float>(r + dDist, c);
                    if (std::abs(dU - dD) <= maxDispDiff) {
                        sumVal += (dU * dDist + dD * uDist) / static_cast<float>(uDist + dDist);
                        ++dirs;
                    }
                }
            }

            if (dirs > 0) {
                od[c] = sumVal / static_cast<float>(dirs);
                om[c] = 255;
            }
        }
    }

    disparity = std::move(outDisp);
    validMask = std::move(outMask);
}

void StereoMatcher::estimateDisparityWindow(const cv::Mat& grayL,
                                            const cv::Mat& grayR,
                                            const cv::Mat& Qscaled,
                                            bool isConvergent,
                                            bool autoNumDisp,
                                            int manualNumDisp,
                                            int& outMinDisp,
                                            int& outNumDisp,
                                            const cv::Mat& roiMask,
                                            const cv::Mat& validBorderMask,
                                            cv::Mat* outCoarseDisp,
                                            float* outCoarseInvalid) {
    if (outCoarseDisp) {
        outCoarseDisp->release();
    }
    if (outCoarseInvalid) {
        *outCoarseInvalid = -1e8f;
    }
    const int maxFullNum = maxSafeNumDisp(grayL.cols);

    // 缩小到 1/4（约 350 px 宽）做宽视差粗搜，耗时约 10~25 ms，同时兼容平行近/远景与任意会聚夹角
    constexpr double kCoarseScale = 0.25;
    cv::Mat cL, cR, cRoiMask, cBorderMask;
    cv::resize(grayL, cL, cv::Size(), kCoarseScale, kCoarseScale, cv::INTER_AREA);
    cv::resize(grayR, cR, cv::Size(), kCoarseScale, kCoarseScale, cv::INTER_AREA);
    if (!roiMask.empty()) {
        cv::resize(roiMask, cRoiMask, cL.size(), 0.0, 0.0, cv::INTER_NEAREST);
    }
    if (!validBorderMask.empty()) {
        cv::resize(validBorderMask, cBorderMask, cL.size(), 0.0, 0.0, cv::INTER_NEAREST);
    }

    if (cL.cols < 48 || cL.rows < 16) {
        outNumDisp = std::clamp(manualNumDisp, 16, maxFullNum);
        outMinDisp = isConvergent ? -((outNumDisp / 2) / 16) * 16 : 0;
        return;
    }

    // SGBM 要求 numDisparities 严格小于图像宽度，按粗图实际宽度动态封顶防止小图内存溢出
    const int maxCoarseNum = maxSafeNumDisp(cL.cols);
    const int cNum = std::min(304, maxCoarseNum);
    const int cMin = isConvergent ? -((cNum / 2) / 16) * 16 : 0;
    const int cBs = 5;
    auto coarse = cv::StereoSGBM::create(
        cMin, cNum, cBs, 8 * cBs * cBs, 32 * cBs * cBs, 1, 63, 10, 50, 2,
        cv::StereoSGBM::MODE_SGBM_3WAY);

    cv::Mat disp16;
    coarse->compute(cL, cR, disp16);
    if (outCoarseDisp) {
        disp16.convertTo(*outCoarseDisp, CV_32FC1, 1.0 / 16.0);
        if (outCoarseInvalid) {
            *outCoarseInvalid = static_cast<float>(cMin) + 1.0f;
        }
    }

    const double q23 = Qscaled.at<double>(2, 3);  // fScaled
    const double q32 = Qscaled.at<double>(3, 2);  // 1 / B
    const double q33 = Qscaled.at<double>(3, 3);  // (cx2 - cx1)_scaled / B

    auto collectDisps = [&](bool useRoiMask) {
        std::vector<float> disps;
        disps.reserve(cL.total() / 2);
        for (int r = 0; r < cL.rows; ++r) {
            const uchar* pBorder = !cBorderMask.empty() ? cBorderMask.ptr<uchar>(r) : nullptr;
            const uchar* pRoi = (useRoiMask && !cRoiMask.empty()) ? cRoiMask.ptr<uchar>(r) : nullptr;
            const int16_t* pd = disp16.ptr<int16_t>(r);
            for (int c = 0; c < cL.cols; ++c) {
                if (pBorder && pBorder[c] == 0) continue;
                if (pRoi && pRoi[c] == 0) continue;
                const float dCoarse = static_cast<float>(pd[c]) / 16.0f;
                if (dCoarse <= static_cast<float>(cMin) + 1.0f) continue;

                const float dFull = dCoarse / static_cast<float>(kCoarseScale);
                const double w = q32 * dFull + q33;
                if (w <= 1e-6) continue;
                const double z = q23 / w;
                if (z > 0.03 && z < 20.0) {
                    disps.push_back(dFull);
                }
            }
        }
        return disps;
    };

    std::vector<float> validDisps = collectDisps(!cRoiMask.empty());
    if (validDisps.size() < 64 && !cRoiMask.empty()) {
        validDisps = collectDisps(false);
    }

    if (validDisps.size() < 64) {
        outNumDisp = std::clamp(manualNumDisp, 16, maxFullNum);
        outMinDisp = isConvergent ? -((outNumDisp / 2) / 16) * 16 : 0;
        return;
    }

    // 用 10%~90% 分位抑制弱纹理/反光粗搜尾部的离群噪点
    const size_t iLow  = validDisps.size() * 10 / 100;
    const size_t iMid  = validDisps.size() / 2;
    const size_t iHigh = validDisps.size() * 90 / 100;
    std::nth_element(validDisps.begin(), validDisps.begin() + iLow, validDisps.end());
    const float dLow = validDisps[iLow];
    std::nth_element(validDisps.begin() + iLow + 1, validDisps.begin() + iMid, validDisps.end());
    const float dMid = validDisps[iMid];
    std::nth_element(validDisps.begin() + iMid + 1, validDisps.begin() + iHigh, validDisps.end());
    const float dHigh = validDisps[iHigh];

    // 高分辨率裁带时允许视差上限适度放宽至 448，同时保持严格小于图像宽度
    const int safeMaxNum = std::min((!roiMask.empty() && grayL.cols > 1600) ? 448 : 384, maxFullNum);

    if (autoNumDisp) {
        if (!isConvergent && dHigh <= static_cast<float>(safeMaxNum - 48)) {
            // 平行双目下若全场景都在 [0, safeMaxNum) 内，固定 minDisp=0 避免裁切远景背景
            outMinDisp = 0;
            const int needNum = static_cast<int>(std::ceil((dHigh + 48.0f) / 16.0f)) * 16;
            outNumDisp = std::clamp(needNum, std::min(128, safeMaxNum), safeMaxNum);
        } else {
            // 按 [dLow, dHigh] 真实非对称区间居中定窗，避免小前景偏在一侧时对称倍增把搜索框撑爆
            const float span = std::max(0.0f, dHigh - dLow);
            const float margin = std::max(48.0f, span * 0.35f);
            const float lo = dLow - margin;
            const float hi = dHigh + margin;
            const float center = 0.5f * (lo + hi);
            const int rawNum = static_cast<int>(std::ceil((hi - lo) / 16.0f)) * 16;
            outNumDisp = std::clamp(rawNum, std::min(128, safeMaxNum), safeMaxNum);

            int rawMin = static_cast<int>(std::floor((center - outNumDisp * 0.5f) / 16.0f)) * 16;
            if (!isConvergent) {
                rawMin = std::max(0, rawMin);
            }
            outMinDisp = std::clamp(rawMin, -1536, 1536);
        }
    } else {
        outNumDisp = std::min(manualNumDisp, maxFullNum);
        const int rawMin = static_cast<int>(std::floor((dMid - outNumDisp * 0.5f) / 16.0f)) * 16;
        outMinDisp = isConvergent ? std::clamp(rawMin, -1536, 1536) : 0;
    }
}

StereoResult StereoMatcher::compute(const cv::Mat& smallL,
                                    const cv::Mat& smallR,
                                    const StereoCalibData& calib,
                                    double scale,
                                    const MatcherParams& params) {
    MatcherParams safeParams = params;
    safeParams.sanitize();

    cv::Mat rawGrayL, rawGrayR;
    cv::cvtColor(smallL, rawGrayL, cv::COLOR_BGR2GRAY);
    cv::cvtColor(smallR, rawGrayR, cv::COLOR_BGR2GRAY);

    // 预构建缩放后的重投影矩阵 Q（会聚模式粗搜估计视差中心也会用到）
    cv::Mat Qscaled = calib.Q.clone();
    Qscaled.col(3) *= scale;
    if (Qscaled.at<double>(3, 2) < 0.0) {
        Qscaled.row(3) = -Qscaled.row(3);
    }

    cv::Mat laserMask;
    cv::Rect laserRect;
    const bool useLaserRoi = safeParams.autoLaserRoi &&
                             detectGreenLaserRoi(smallL, laserMask, laserRect);

    // 极线校正后左右图行严格对齐，命中激光区时仅按行裁带送入匹配提速，不裁列宽以免丢视差
    cv::Rect rowBand(0, 0, smallL.cols, smallL.rows);
    if (useLaserRoi) {
        const int y0 = std::max(0, laserRect.y - 16);
        const int y1 = std::min(smallL.rows, laserRect.y + laserRect.height + 16);
        rowBand = cv::Rect(0, y0, smallL.cols, y1 - y0);
    }
    // 局部对比度归一化仅作用于行带以节省耗时；会聚黑边掩码始终基于未归一化的 rawGrayL
    const cv::Mat rawBandL   = rawGrayL(rowBand);
    const cv::Mat bandGrayL  = normalizeLocalContrast(rawBandL);
    const cv::Mat bandGrayR  = normalizeLocalContrast(rawGrayR(rowBand));
    const cv::Mat bandSmallL = smallL(rowBand);
    const cv::Mat bandLaserMask  = useLaserRoi ? laserMask(rowBand) : cv::Mat();
    const cv::Mat bandBorderMask = calib.isConvergent ? cv::Mat(rawBandL > 4) : cv::Mat();
    cv::Mat bandMask;
    if (!bandLaserMask.empty() && !bandBorderMask.empty()) {
        bandMask = bandLaserMask & bandBorderMask;
    } else if (!bandLaserMask.empty()) {
        bandMask = bandLaserMask;
    } else {
        bandMask = bandBorderMask;
    }

    const bool usePatchMatch = (safeParams.algorithm == StereoAlgorithm::PatchMatch);
    const bool useHybrid     = (safeParams.algorithm == StereoAlgorithm::Hybrid);

    int minDisp = 0;
    int numDisp = safeParams.numDisp;
    cv::Mat coarseDisp;
    float coarseInvalid = -1e8f;
    if (calib.isConvergent || safeParams.autoNumDisp) {
        estimateDisparityWindow(
            bandGrayL, bandGrayR, Qscaled, calib.isConvergent,
            safeParams.autoNumDisp, safeParams.numDisp, minDisp, numDisp,
            bandLaserMask, bandBorderMask,
            usePatchMatch ? &coarseDisp : nullptr,
            usePatchMatch ? &coarseInvalid : nullptr);
    }
    numDisp = std::clamp(numDisp, 16, maxSafeNumDisp(rawGrayL.cols));

    StereoResult result;
    result.usedAlgorithm = safeParams.algorithm;
    result.usedWls = (!usePatchMatch && !useHybrid && safeParams.useWlsFilter);
    result.usedMinDisp = minDisp;
    result.usedNumDisp = numDisp;
    if (useLaserRoi) {
        result.roiRect = laserRect;
    }

    cv::Mat bandDisp;
    cv::Mat validMask = cv::Mat::zeros(smallL.size(), CV_8UC1);
    if (usePatchMatch || useHybrid) {
        cv::Mat seedDisp = coarseDisp;
        float seedInvalid = coarseInvalid;
        if (useHybrid) {
            // 混合模式：先跑全分辨率 SGBM（内置 disp12=1 左右检验）稳住弱纹理与规则网格，再交 PatchMatch 精修斜面与补洞
            MatcherParams sgbmParams = safeParams;
            sgbmParams.algorithm = StereoAlgorithm::SGBM;
            sgbmParams.useWlsFilter = false;
            ensureMatchers(sgbmParams, minDisp, numDisp);
            cv::Mat disp16s;
            leftMatcher_->compute(bandGrayL, bandGrayR, disp16s);
            disp16s.convertTo(seedDisp, CV_32FC1, 1.0 / 16.0);
            seedInvalid = static_cast<float>(minDisp) + 0.5f;
        }
        cv::Mat bandValid;
        PatchMatchMatcher::compute(
            bandSmallL, smallR(rowBand), bandGrayL, bandGrayR,
            minDisp, numDisp, bandDisp, bandValid,
            seedDisp, seedInvalid,
            bandMask,
            useLaserRoi,
            useHybrid);
        result.disparity = cv::Mat(smallL.size(), CV_32FC1, cv::Scalar(static_cast<float>(minDisp)));
        bandDisp.copyTo(result.disparity(rowBand));
        bandValid.copyTo(validMask(rowBand));
    } else {
        ensureMatchers(safeParams, minDisp, numDisp);

        cv::Mat disp16s;
        leftMatcher_->compute(bandGrayL, bandGrayR, disp16s);

        const float invalidThresh = static_cast<float>(minDisp) + 0.5f;
        if (safeParams.useWlsFilter && rightMatcher_ && wlsFilter_) {
            cv::Mat dispRight16s, filtered16s;
            rightMatcher_->compute(bandGrayR, bandGrayL, dispRight16s);
            cv::Mat wlsGuide = bandSmallL;
            if (useLaserRoi) {
                // 抹平高频激光网格线，避免 WLS 将激光条纹误判为物体几何边界
                cv::GaussianBlur(bandSmallL, wlsGuide, cv::Size(0, 0), 3.0);
            }
            wlsFilter_->filter(disp16s, wlsGuide, filtered16s, dispRight16s);
            filtered16s.convertTo(bandDisp, CV_32FC1, 1.0 / 16.0);
        } else {
            disp16s.convertTo(bandDisp, CV_32FC1, 1.0 / 16.0);
            const cv::Mat preValid = (bandDisp >= invalidThresh);
            bandDisp.setTo(static_cast<float>(minDisp), ~preValid);
            cv::medianBlur(bandDisp, bandDisp, 3);
            bandDisp.setTo(static_cast<float>(minDisp), ~preValid);
        }

        // 将行带视差填回全图坐标，确保 reprojectImageTo3D 沿用原图 Q 矩阵主点 cy 无偏移
        result.disparity = cv::Mat(smallL.size(), CV_32FC1, cv::Scalar(static_cast<float>(minDisp)));
        bandDisp.copyTo(result.disparity(rowBand));

        // 剔除未匹配像素、WLS 低置信度遮挡区、激光外背景及校正黑边外区域
        validMask(rowBand) = (bandDisp >= invalidThresh);
        if (safeParams.useWlsFilter && wlsFilter_ && safeParams.wlsConfidenceThresh > 0.0) {
            const cv::Mat confMap = wlsFilter_->getConfidenceMap();
            if (!confMap.empty() && confMap.size() == bandDisp.size()) {
                validMask(rowBand) &= (confMap >= static_cast<float>(safeParams.wlsConfidenceThresh));
            }
        }
    }
    cv::Mat allowedMask;
    if (useLaserRoi) {
        validMask &= laserMask;
        allowedMask = laserMask;
    }
    if (calib.isConvergent) {
        cv::Mat insideLeft = (rawGrayL > 2);
        cv::erode(insideLeft, insideLeft, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5)));
        validMask &= insideLeft;
        allowedMask = allowedMask.empty() ? insideLeft : (allowedMask & insideLeft);
    }

    fillSmallPinholes(result.disparity, validMask, allowedMask);

    cv::reprojectImageTo3D(result.disparity, result.points3D, Qscaled, false, CV_32F);
    cv::extractChannel(result.points3D, result.depthMap, 2);

    // 同步剔除反投影后无效/无穷/负深度的像素
    validMask &= (result.depthMap > 0.01f) & (result.depthMap < 100.0f);
    result.disparity.setTo(0.0f, ~validMask);
    result.points3D.setTo(cv::Vec3f(0.0f, 0.0f, 0.0f), ~validMask);
    result.depthMap.setTo(0.0f, ~validMask);

    // 收集有效深度并计算占比与中位数（命中激光区时以激光区为分母，否则以非黑边区域为分母）
    std::vector<float> validDepths;
    validDepths.reserve(result.depthMap.total());
    size_t areaPixels = 0;
    for (int r = 0; r < result.depthMap.rows; ++r) {
        const float* pz = result.depthMap.ptr<float>(r);
        const uchar* pg = rawGrayL.ptr<uchar>(r);
        const uchar* pm = useLaserRoi ? laserMask.ptr<uchar>(r) : nullptr;
        for (int c = 0; c < result.depthMap.cols; ++c) {
            if (pm) {
                if (pm[c] > 0 && (!calib.isConvergent || pg[c] > 2)) {
                    ++areaPixels;
                }
            } else if (!calib.isConvergent || pg[c] > 2) {
                ++areaPixels;
            }
            const float z = pz[c];
            if (z > 0.0f && std::isfinite(z)) {
                validDepths.push_back(z);
            }
        }
    }

    result.validRatioPct = (areaPixels > 0)
        ? (100.0 * static_cast<double>(validDepths.size()) / static_cast<double>(areaPixels))
        : 0.0;
    if (!validDepths.empty()) {
        const size_t mid = validDepths.size() / 2;
        std::nth_element(validDepths.begin(), validDepths.begin() + mid, validDepths.end());
        result.medianDepthM = validDepths[mid];
    }

    return result;
}
