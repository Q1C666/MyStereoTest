// =====================================================================
//  main.cpp —— 极简命令行回归测试入口（链接 StereoCore）
// =====================================================================

#include "AppConfig.h"
#include "PatchMatchMatcher.h"
#include "StereoPipeline.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

bool runSelfChecks(std::string& errOut) {
    // 1. 验证 numDisp >= 图像宽度 时能自动封顶而不触发 OpenCV SGBM 无符号下溢崩溃
    {
        StereoCalibData dummyCalib;
        dummyCalib.isConvergent = false;
        dummyCalib.Q = cv::Mat(cv::Matx44d(
            1.0, 0.0, 0.0, -96.0,
            0.0, 1.0, 0.0, -64.0,
            0.0, 0.0, 0.0, 400.0,
            0.0, 0.0, 1.0 / 0.10, 0.0));
        cv::Mat imgL(128, 192, CV_8UC3, cv::Scalar(120, 120, 120));
        cv::Mat imgR(128, 192, CV_8UC3, cv::Scalar(120, 120, 120));

        MatcherParams p;
        p.autoNumDisp = false;
        p.numDisp = 512;  // 故意大于图像宽度 192
        p.useWlsFilter = false;
        StereoMatcher matcher;
        const StereoResult res = matcher.compute(imgL, imgR, dummyCalib, 1.0, p);
        if (res.usedNumDisp <= 0 || res.usedNumDisp >= imgL.cols) {
            errOut = "自检失败：numDisp 未封顶至小于图像宽度";
            return false;
        }
    }

    // 2. 验证会聚双目 Q 矩阵反投影精度（含非零 cx2 - cx1 与负视差）
    {
        const double f = 1200.0, B = 0.15, cx1 = 600.0, cx2 = 900.0, cy = 400.0;
        const cv::Mat Q(cv::Matx44d(
            1.0, 0.0, 0.0, -cx1,
            0.0, 1.0, 0.0, -cy,
            0.0, 0.0, 0.0, f,
            0.0, 0.0, 1.0 / B, (cx2 - cx1) / B));
        const double X = 0.05, Y = -0.02, Z = 0.25;
        const float u1 = static_cast<float>(f * X / Z + cx1);
        const float v1 = static_cast<float>(f * Y / Z + cy);
        const float d = static_cast<float>(f * B / Z + (cx1 - cx2));
        const int px = static_cast<int>(std::lround(u1));
        const int py = static_cast<int>(std::lround(v1));
        cv::Mat disp(py + 2, px + 2, CV_32FC1, cv::Scalar(0.0f));
        disp.at<float>(py, px) = d;
        cv::Mat pts3d;
        cv::reprojectImageTo3D(disp, pts3d, Q, false, CV_32F);
        const cv::Vec3f got = pts3d.at<cv::Vec3f>(py, px);
        const double errZ = std::abs(got[2] - Z);
        if (!std::isfinite(got[2]) || errZ > 1e-4) {
            errOut = "自检失败：会聚 Q 矩阵反投影深度偏差过大";
            return false;
        }
    }

    // 3. 验证点云提取会过滤 NaN / Inf / 深度跳变飞点，且尺寸不匹配时安全返回空
    {
        StereoVisualizer vis;
        const float qnan = std::numeric_limits<float>::quiet_NaN();
        const float inf = std::numeric_limits<float>::infinity();
        cv::Mat pts(1, 4, CV_32FC3);
        pts.at<cv::Vec3f>(0, 0) = cv::Vec3f(0.0f, 0.0f, 1.00f);
        pts.at<cv::Vec3f>(0, 1) = cv::Vec3f(0.0f, 0.0f, 1.01f);  // 与左右邻域连续（跳过跳变点外）
        pts.at<cv::Vec3f>(0, 2) = cv::Vec3f(0.0f, 0.0f, qnan);
        pts.at<cv::Vec3f>(0, 3) = cv::Vec3f(0.0f, 0.0f, inf);
        cv::Mat color(1, 4, CV_8UC3, cv::Scalar(10, 20, 30));
        const auto cloud = vis.extractPointCloud(pts, color, 5.0f, 1, 2.0f);
        if (cloud.size() != 2 || cloud[0].r != 30 || cloud[0].b != 10) {
            errOut = "自检失败：点云提取未正确过滤 NaN/Inf 或颜色通道转换错误";
            return false;
        }
        cv::Mat wrongColor(2, 2, CV_8UC3, cv::Scalar(0, 0, 0));
        if (!vis.extractPointCloud(pts, wrongColor, 5.0f, 1, 0.0f).empty()) {
            errOut = "自检失败：尺寸不匹配时未安全返回空点云";
            return false;
        }
    }

    // 4. 验证 listImages 遇到普通文件路径时不抛异常
    {
        AppConfig tmp;
        const auto files = listImages(tmp.configPath());
        if (!files.empty()) {
            errOut = "自检失败：listImages 对非目录路径返回了非空结果";
            return false;
        }
    }

    // 5. 验证绿色激光区域自动检测：白底绿网能框出且无激光白底安全回退
    {
        cv::Mat mask;
        cv::Rect rect;
        cv::Mat neutral(240, 320, CV_8UC3, cv::Scalar(180, 180, 180));
        if (StereoMatcher::detectGreenLaserRoi(neutral, mask, rect)) {
            errOut = "自检失败：无激光中性图误检出了激光 ROI";
            return false;
        }
        cv::Mat withLaser = neutral.clone();
        for (int y = 70; y <= 170; y += 10) {
            withLaser.row(y).colRange(100, 220).setTo(cv::Scalar(40, 210, 45));
        }
        for (int x = 100; x <= 220; x += 10) {
            withLaser.col(x).rowRange(70, 170).setTo(cv::Scalar(40, 210, 45));
        }
        if (!StereoMatcher::detectGreenLaserRoi(withLaser, mask, rect) ||
            rect.x > 100 || rect.y > 70 ||
            rect.x + rect.width < 220 || rect.y + rect.height < 170) {
            errOut = "自检失败：未能准确包围合成绿色激光网格区域";
            return false;
        }
    }

    // 6. 验证保边小针孔修补：连续表面 3px 缝能补全，深度断层处绝不跨边乱补
    {
        cv::Mat disp(1, 20, CV_32FC1, cv::Scalar(100.0f));
        cv::Mat mask(1, 20, CV_8UC1, cv::Scalar(255));
        // 连续表面 3px 针孔 [4..6]
        for (int c = 4; c <= 6; ++c) { disp.at<float>(0, c) = 0.0f; mask.at<uchar>(0, c) = 0; }
        // 深度断层处 2px 缝 [12..13]，左侧 100、右侧 130
        for (int c = 14; c < 20; ++c) { disp.at<float>(0, c) = 130.0f; }
        for (int c = 12; c <= 13; ++c) { disp.at<float>(0, c) = 0.0f; mask.at<uchar>(0, c) = 0; }
        StereoMatcher::fillSmallPinholes(disp, mask);
        if (mask.at<uchar>(0, 5) == 0 || std::abs(disp.at<float>(0, 5) - 100.0f) > 1e-3f ||
            mask.at<uchar>(0, 12) != 0 || mask.at<uchar>(0, 13) != 0) {
            errOut = "自检失败：保边小针孔修补行为不符合预期";
            return false;
        }
    }

    // 7. 验证 PatchMatch 斜平面恢复精度（右图透视压缩至 0.55x 的大坡度斜面）
    {
        const int W = 200, H = 120;
        cv::Mat texR(H, W, CV_8UC3);
        cv::RNG rng(42);
        rng.fill(texR, cv::RNG::UNIFORM, 30, 230);
        cv::GaussianBlur(texR, texR, cv::Size(3, 3), 0.9);

        const float aGt = 0.45f, bGt = 0.12f, dCenter = 18.0f;
        cv::Mat mapX(H, W, CV_32FC1), mapY(H, W, CV_32FC1);
        for (int r = 0; r < H; ++r) {
            for (int c = 0; c < W; ++c) {
                const float d = dCenter + aGt * static_cast<float>(c - W / 2)
                                        + bGt * static_cast<float>(r - H / 2);
                mapX.at<float>(r, c) = static_cast<float>(c) - d;
                mapY.at<float>(r, c) = static_cast<float>(r);
            }
        }
        cv::Mat imgL;
        cv::remap(texR, imgL, mapX, mapY, cv::INTER_LINEAR, cv::BORDER_REFLECT);

        cv::Mat grayL, grayR, dispOut, validOut;
        cv::cvtColor(imgL, grayL, cv::COLOR_BGR2GRAY);
        cv::cvtColor(texR, grayR, cv::COLOR_BGR2GRAY);
        PatchMatchMatcher::compute(imgL, texR, grayL, grayR, -32, 112, dispOut, validOut);

        std::vector<float> errs;
        int totalIn = 0;
        for (int r = 20; r < H - 20; ++r) {
            for (int c = 60; c < W - 30; ++c) {
                ++totalIn;
                if (validOut.at<uchar>(r, c) != 0) {
                    const float gt = dCenter + aGt * static_cast<float>(c - W / 2)
                                             + bGt * static_cast<float>(r - H / 2);
                    errs.push_back(std::abs(dispOut.at<float>(r, c) - gt));
                }
            }
        }
        if (errs.size() < static_cast<size_t>(totalIn * 0.85)) {
            errOut = "自检失败：PatchMatch 大坡度斜面有效率过低";
            return false;
        }
        std::nth_element(errs.begin(), errs.begin() + errs.size() / 2, errs.end());
        if (errs[errs.size() / 2] > 0.4f) {
            errOut = "自检失败：PatchMatch 大坡度斜面亚像素恢复误差过大";
            return false;
        }
    }

    // 8. 验证 PatchMatch 前景阶跃物体保边与单目遮挡带剔除
    {
        const int W = 220, H = 120;
        const int dBg = 8, dFg = 26;
        const int fgX0 = 96, fgX1 = 160, fgY0 = 26, fgY1 = 94;
        cv::RNG rng(123);
        cv::Mat bgTex(H, W, CV_8UC3), fgTex(H, W, CV_8UC3);
        rng.fill(bgTex, cv::RNG::UNIFORM, cv::Scalar(130, 110, 80), cv::Scalar(220, 200, 160));
        rng.fill(fgTex, cv::RNG::UNIFORM, cv::Scalar(40, 100, 170), cv::Scalar(110, 190, 250));
        cv::GaussianBlur(bgTex, bgTex, cv::Size(3, 3), 0.8);
        cv::GaussianBlur(fgTex, fgTex, cv::Size(3, 3), 0.8);

        cv::Mat imgR = bgTex.clone();
        fgTex(cv::Rect(fgX0 - dFg, fgY0, fgX1 - fgX0, fgY1 - fgY0))
            .copyTo(imgR(cv::Rect(fgX0 - dFg, fgY0, fgX1 - fgX0, fgY1 - fgY0)));

        cv::Mat imgL(H, W, CV_8UC3);
        for (int r = 0; r < H; ++r) {
            for (int c = 0; c < W; ++c) {
                const bool inFg = (r >= fgY0 && r < fgY1 && c >= fgX0 && c < fgX1);
                if (inFg) {
                    imgL.at<cv::Vec3b>(r, c) = fgTex.at<cv::Vec3b>(r, c - dFg);
                } else {
                    const int cx = std::clamp(c - dBg, 0, W - 1);
                    imgL.at<cv::Vec3b>(r, c) = bgTex.at<cv::Vec3b>(r, cx);
                }
            }
        }

        cv::Mat grayL, grayR, dispOut, validOut;
        cv::cvtColor(imgL, grayL, cv::COLOR_BGR2GRAY);
        cv::cvtColor(imgR, grayR, cv::COLOR_BGR2GRAY);
        PatchMatchMatcher::compute(imgL, imgR, grayL, grayR, 0, 48, dispOut, validOut);

        auto checkRegion = [&](int x0, int x1, int y0, int y1, float expectedD) -> bool {
            std::vector<float> errs;
            int tot = 0;
            for (int r = y0; r < y1; ++r) {
                for (int c = x0; c < x1; ++c) {
                    ++tot;
                    if (validOut.at<uchar>(r, c) != 0) {
                        errs.push_back(std::abs(dispOut.at<float>(r, c) - expectedD));
                    }
                }
            }
            if (errs.size() < static_cast<size_t>(tot * 0.85)) return false;
            std::nth_element(errs.begin(), errs.begin() + errs.size() / 2, errs.end());
            return errs[errs.size() / 2] <= 0.4f;
        };

        if (!checkRegion(fgX0 + 8, fgX1 - 8, fgY0 + 8, fgY1 - 8, static_cast<float>(dFg)) ||
            !checkRegion(24, fgX0 - 28, 20, H - 20, static_cast<float>(dBg))) {
            errOut = "自检失败：PatchMatch 阶跃前景或背景深度恢复异常";
            return false;
        }
        // 左图 [fgX0 - (dFg - dBg), fgX0) 在右图被前景遮挡，验证 LR-Check 正确将其大部分置空
        int occValid = 0, occTotal = 0;
        for (int r = fgY0 + 10; r < fgY1 - 10; ++r) {
            for (int c = fgX0 - (dFg - dBg) + 2; c < fgX0 - 2; ++c) {
                ++occTotal;
                if (validOut.at<uchar>(r, c) != 0) ++occValid;
            }
        }
        if (occValid > occTotal / 4) {
            errOut = "自检失败：PatchMatch 未有效剔除前景阶跃单目遮挡带";
            return false;
        }
    }

    // 9. 验证 computeDepthStats 在 16~20 个有效像素临界点安全计算不越界
    {
        StereoVisualizer vis;
        for (int nValid : {16, 20}) {
            cv::Mat depth = cv::Mat::zeros(1, 24, CV_32FC1);
            for (int c = 0; c < nValid; ++c) {
                depth.at<float>(0, c) = 0.20f + 0.05f * static_cast<float>(c);
            }
            const DepthStats st = vis.computeDepthStats(depth);
            if (!st.valid || !(st.p05M > 0.0f && st.p95M >= st.p05M && st.autoMaxCloudM >= 0.10f)) {
                errOut = "自检失败：computeDepthStats 在 16~20 有效像素边界返回异常";
                return false;
            }
        }
    }

    // 10. 验证窄带（rows < 120）混合模式 denseFullSeed + roiMaskL 精修与补洞
    {
        const int W = 200, H = 96;
        cv::Mat texR(H, W, CV_8UC3);
        cv::RNG rng(321);
        rng.fill(texR, cv::RNG::UNIFORM, 35, 225);
        cv::GaussianBlur(texR, texR, cv::Size(3, 3), 0.9);

        const float aGt = 0.35f, bGt = 0.08f, dCenter = 18.0f;
        cv::Mat mapX(H, W, CV_32FC1), mapY(H, W, CV_32FC1);
        cv::Mat seedDisp(H, W, CV_32FC1, cv::Scalar(-1.0f));
        for (int r = 0; r < H; ++r) {
            for (int c = 0; c < W; ++c) {
                const float d = dCenter + aGt * static_cast<float>(c - W / 2)
                                        + bGt * static_cast<float>(r - H / 2);
                mapX.at<float>(r, c) = static_cast<float>(c) - d;
                mapY.at<float>(r, c) = static_cast<float>(r);
                // 中心留出 12x12 空洞模拟 SGBM 漏检，验证 PatchMatch 既保留种子又能补洞
                const bool inHole = (r >= 42 && r < 54 && c >= 94 && c < 106);
                if (!inHole && d > 0.5f) {
                    seedDisp.at<float>(r, c) = std::round(d);
                }
            }
        }
        cv::Mat imgL;
        cv::remap(texR, imgL, mapX, mapY, cv::INTER_LINEAR, cv::BORDER_REFLECT);

        cv::Mat roiMask = cv::Mat::zeros(H, W, CV_8UC1);
        roiMask(cv::Rect(44, 14, 120, 68)).setTo(255);

        cv::Mat grayL, grayR, dispOut, validOut;
        cv::cvtColor(imgL, grayL, cv::COLOR_BGR2GRAY);
        cv::cvtColor(texR, grayR, cv::COLOR_BGR2GRAY);
        PatchMatchMatcher::compute(
            imgL, texR, grayL, grayR, 0, 64, dispOut, validOut,
            seedDisp, 0.5f, roiMask, false, true);

        std::vector<float> errs;
        int totalIn = 0;
        for (int r = 22; r < 74; ++r) {
            for (int c = 56; c < 152; ++c) {
                ++totalIn;
                if (validOut.at<uchar>(r, c) != 0) {
                    const float gt = dCenter + aGt * static_cast<float>(c - W / 2)
                                             + bGt * static_cast<float>(r - H / 2);
                    errs.push_back(std::abs(dispOut.at<float>(r, c) - gt));
                }
            }
        }
        if (errs.size() < static_cast<size_t>(totalIn * 0.90)) {
            errOut = "自检失败：窄带混合模式有效率过低";
            return false;
        }
        std::nth_element(errs.begin(), errs.begin() + errs.size() / 2, errs.end());
        if (errs[errs.size() / 2] > 0.4f) {
            errOut = "自检失败：窄带混合模式亚像素恢复误差过大";
            return false;
        }
    }

    // 11. 验证会聚双目自动负视差定窗（含大黑边过滤及激光 ROI 粗搜不足时的安全回退）
    {
        const int W = 400, H = 160;
        const int dTrue = -28;
        const double f = 400.0, B = 0.10, cx1 = 160.0, cx2 = 360.0, cy = 80.0;
        const double expectedZ = f * B / (static_cast<double>(dTrue) + (cx2 - cx1));

        StereoCalibData convCalib;
        convCalib.isConvergent = true;
        convCalib.Q = cv::Mat(cv::Matx44d(
            1.0, 0.0, 0.0, -cx1,
            0.0, 1.0, 0.0, -cy,
            0.0, 0.0, 0.0, f,
            0.0, 0.0, 1.0 / B, (cx2 - cx1) / B));

        cv::Mat tex(H, W, CV_8UC3);
        cv::RNG rng(77);
        rng.fill(tex, cv::RNG::UNIFORM, 50, 210);
        cv::GaussianBlur(tex, tex, cv::Size(3, 3), 0.8);

        cv::Mat imgL = cv::Mat::zeros(H, W, CV_8UC3);
        cv::Mat imgR = cv::Mat::zeros(H, W, CV_8UC3);
        // 左右保留 80 px 纯黑校正边界，中间纹理区按 uR = uL - dTrue = uL + 28 严格对应
        tex(cv::Rect(108, 12, 240, 136)).copyTo(imgR(cv::Rect(108, 12, 240, 136)));
        for (int r = 12; r < 148; ++r) {
            for (int c = 80; c < 310; ++c) {
                imgL.at<cv::Vec3b>(r, c) = imgR.at<cv::Vec3b>(r, c - dTrue);
            }
        }

        MatcherParams p;
        p.algorithm = StereoAlgorithm::SGBM;
        p.autoNumDisp = true;
        p.useWlsFilter = false;
        p.autoLaserRoi = false;
        StereoMatcher matcher;
        const StereoResult res = matcher.compute(imgL, imgR, convCalib, 1.0, p);
        if (!(res.usedMinDisp <= dTrue && dTrue < res.usedMinDisp + res.usedNumDisp) ||
            res.validRatioPct < 50.0 || std::abs(res.medianDepthM - expectedZ) > 0.02) {
            errOut = "自检失败：会聚双目自动负视差定窗或深度还原异常";
            return false;
        }

        // 在左图叠加一块无纹理纯绿块触发激光 ROI 粗搜不足回退，确认回退仍能排除黑边并锁定负视差窗
        cv::Mat imgLFallback = imgL.clone();
        imgLFallback(cv::Rect(170, 55, 44, 44)).setTo(cv::Scalar(20, 210, 20));
        p.autoLaserRoi = true;
        const StereoResult resFb = matcher.compute(imgLFallback, imgR, convCalib, 1.0, p);
        if (resFb.roiRect.empty() ||
            !(resFb.usedMinDisp <= dTrue && dTrue < resFb.usedMinDisp + resFb.usedNumDisp)) {
            errOut = "自检失败：会聚双目激光 ROI 回退定窗未能锁定有效负视差区间";
            return false;
        }
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    bool useDataDataset = false;
    bool hasAlgoFlag = false;
    StereoAlgorithm algoFlagValue = StereoAlgorithm::SGBM;
    bool hasWlsFlag = false;
    bool wlsFlagValue = false;
    bool hasLaserRoiFlag = false;
    bool laserRoiFlagValue = false;
    bool hasPairFlag = false;
    int pairFlagValue = 0;
    bool recalib = false;
    bool saveConfig = false;
    bool skipExport = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--patchmatch") {
            hasAlgoFlag = true;
            algoFlagValue = StereoAlgorithm::PatchMatch;
        } else if (arg == "--hybrid") {
            hasAlgoFlag = true;
            algoFlagValue = StereoAlgorithm::Hybrid;
        } else if (arg == "--sgbm") {
            hasAlgoFlag = true;
            algoFlagValue = StereoAlgorithm::SGBM;
        } else if (arg == "--wls") {
            hasWlsFlag = true;
            wlsFlagValue = true;
        } else if (arg == "--no-wls") {
            hasWlsFlag = true;
            wlsFlagValue = false;
        } else if (arg == "--laser-roi") {
            hasLaserRoiFlag = true;
            laserRoiFlagValue = true;
        } else if (arg == "--no-laser-roi") {
            hasLaserRoiFlag = true;
            laserRoiFlagValue = false;
        } else if (arg == "--recalib") {
            recalib = true;
        } else if (arg == "--save-config") {
            saveConfig = true;
        } else if (arg == "--no-export") {
            skipExport = true;
        } else if (arg == "--pair" && i + 1 < argc) {
            hasPairFlag = true;
            pairFlagValue = std::max(0, std::atoi(argv[++i]));
        } else if (arg == "--dataset" && i + 1 < argc) {
            const std::string ds = argv[++i];
            useDataDataset = (ds == "data");
        }
    }

    // 默认回归面向 demo_data/ 时使用干净基准默认参数，避免被 GUI 保存的实拍 data/ config.yml 污染
    AppConfig cfg;
    if (useDataDataset) {
        cfg.loadFromFile(cfg.configPath());
        cfg.datasetDir = "data";
    } else {
        cfg.datasetDir = "demo_data";
    }
    if (hasAlgoFlag) {
        cfg.matcher.algorithm = algoFlagValue;
    }
    if (hasWlsFlag) {
        cfg.matcher.useWlsFilter = wlsFlagValue;
    }
    if (hasLaserRoiFlag) {
        cfg.matcher.autoLaserRoi = laserRoiFlagValue;
    }
    if (hasPairFlag) {
        cfg.testPairIndex = pairFlagValue;
    }
    if (recalib) {
        cfg.forceRecalibrate = true;
    }
    cfg.matcher.sanitize();

    if (saveConfig) {
        if (!cfg.saveToFile(cfg.configPath())) {
            std::cerr << "[错误] 无法保存配置文件：" << cfg.configPath() << std::endl;
            return 1;
        }
        std::cout << "已保存配置：" << cfg.configPath() << "\n";
    }

    std::string checkErr;
    if (!runSelfChecks(checkErr)) {
        std::cerr << "[错误] " << checkErr << std::endl;
        return 1;
    }

    StereoPipeline pipeline;
    StereoFrameOutput frame;
    std::string errorMsg;
    if (!pipeline.processTestPair(cfg, frame, errorMsg, true)) {
        std::cerr << "[错误] " << errorMsg << std::endl;
        return 1;
    }

    const char* modeLabel = (frame.stereo.usedAlgorithm == StereoAlgorithm::Hybrid)
        ? "Hybrid (SGBM + PatchMatch)"
        : (frame.stereo.usedAlgorithm == StereoAlgorithm::PatchMatch
               ? "PatchMatch Stereo"
               : (frame.stereo.usedWls ? "SGBM + WLS 滤波" : "SGBM"));
    std::cout << std::fixed << std::setprecision(2)
              << "========== 双目视觉命令行回归 ==========\n"
              << "  OpenCV   : " << cv::getVersionString() << "\n"
              << "  根目录   : " << cfg.projectRoot() << " (数据源: " << cfg.datasetDir << ")\n"
              << "  测试对   : " << frame.pairName << "\n"
              << "  标定来源 : " << (frame.calibFromCache ? "缓存" : "重新标定")
              << " | 基线 B=" << (frame.calib.baselineM * 100.0) << " cm"
              << " | 双目 RMS=" << std::setprecision(3) << frame.calib.stereoRms << " px\n"
              << std::setprecision(2)
              << "  匹配模式 : " << modeLabel
              << " | 宽=" << frame.procSize.width << "x" << frame.procSize.height
              << " | 视差=[" << frame.stereo.usedMinDisp << ", "
              << (frame.stereo.usedMinDisp + frame.stereo.usedNumDisp) << ")"
              << " | 块=" << cfg.matcher.blockSize << "\n"
              << "  有效像素 : " << std::setprecision(1) << frame.stereo.validRatioPct << " %"
              << " | 深度中位数=" << std::setprecision(2) << frame.stereo.medianDepthM << " m"
              << " | 耗时=" << frame.elapsedSec << " 秒\n";
    if (!frame.stereo.roiRect.empty()) {
        std::cout << "  激光区域 : (" << frame.stereo.roiRect.x << ", " << frame.stereo.roiRect.y
                  << ") " << frame.stereo.roiRect.width << "x" << frame.stereo.roiRect.height
                  << " (深度图已裁切)\n";
    }

    const int cr = frame.stereo.points3D.rows / 2;
    const int cc = frame.stereo.points3D.cols / 2;
    const cv::Vec3f centerPt = frame.stereo.points3D.at<cv::Vec3f>(cr, cc);
    if (centerPt[2] > 0.0f) {
        std::cout << std::setprecision(3)
                  << "  中心 3D  : (" << centerPt[0] << ", " << centerPt[1] << ", " << centerPt[2] << ") m\n";
    } else {
        std::cout << "  中心 3D  : 无效像素\n";
    }

    // 回归底线断言：确保标定几何与深度结果未静默失效
    if (!(frame.calib.baselineM > 0.01 && frame.calib.baselineM < 5.0) ||
        !(frame.calib.stereoRms > 0.0 && frame.calib.stereoRms < 5.0) ||
        !(frame.stereo.usedNumDisp > 0 && frame.stereo.usedNumDisp < frame.procSize.width) ||
        !(frame.stereo.validRatioPct > 0.0 && frame.stereo.medianDepthM > 0.0)) {
        std::cerr << "[错误] 回归断言失败：标定参数或深度统计超出合理范围\n";
        return 1;
    }
    if (cfg.datasetDir == "demo_data" && cfg.testPairIndex == 0 &&
        (frame.stereo.validRatioPct < 20.0 ||
         frame.stereo.medianDepthM < 1.5 || frame.stereo.medianDepthM > 6.0)) {
        std::cerr << "[错误] 回归断言失败：demo_data pair 0 有效像素或深度中位数偏离基准\n";
        return 1;
    }

    if (!skipExport) {
        size_t cloudCount = 0;
        if (!pipeline.exportOutputs(cfg.outDir(), cfg, frame, cloudCount, errorMsg)) {
            std::cerr << "[错误] " << errorMsg << std::endl;
            return 1;
        }
        std::cout << "  已导出   : " << cfg.outDir() << " (点云 " << cloudCount << " 点)\n";
    }

    std::cout << "  回归自检 : PASS\n";
    return 0;
}
