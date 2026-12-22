// =====================================================================
//  main.cpp —— 极简命令行回归测试入口（链接 StereoCore）
// =====================================================================

#include "AppConfig.h"
#include "StereoPipeline.h"

#include <opencv2/core.hpp>

#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    AppConfig cfg;
    cfg.loadFromFile(cfg.configPath());
    // 命令行回归默认面向 demo_data/，避免受实拍 data/ 空白状态影响
    cfg.datasetDir = "demo_data";

    bool saveConfig = false;
    bool skipExport = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--wls") {
            cfg.matcher.useWlsFilter = true;
        } else if (arg == "--no-wls") {
            cfg.matcher.useWlsFilter = false;
        } else if (arg == "--recalib") {
            cfg.forceRecalibrate = true;
        } else if (arg == "--save-config") {
            saveConfig = true;
        } else if (arg == "--no-export") {
            skipExport = true;
        } else if (arg == "--pair" && i + 1 < argc) {
            cfg.testPairIndex = std::max(0, std::atoi(argv[++i]));
        } else if (arg == "--dataset" && i + 1 < argc) {
            const std::string ds = argv[++i];
            cfg.datasetDir = (ds == "data") ? "data" : "demo_data";
        }
    }
    cfg.matcher.sanitize();

    if (saveConfig) {
        if (!cfg.saveToFile(cfg.configPath())) {
            std::cerr << "[错误] 无法保存配置文件：" << cfg.configPath() << std::endl;
            return 1;
        }
        std::cout << "已保存配置：" << cfg.configPath() << "\n";
    }

    StereoPipeline pipeline;
    StereoFrameOutput frame;
    std::string errorMsg;
    if (!pipeline.processTestPair(cfg, frame, errorMsg, true)) {
        std::cerr << "[错误] " << errorMsg << std::endl;
        return 1;
    }

    std::cout << std::fixed << std::setprecision(2)
              << "========== 双目视觉命令行回归 ==========\n"
              << "  OpenCV   : " << cv::getVersionString() << "\n"
              << "  根目录   : " << cfg.projectRoot() << " (数据源: " << cfg.datasetDir << ")\n"
              << "  测试对   : " << frame.pairName << "\n"
              << "  标定来源 : " << (frame.calibFromCache ? "缓存" : "重新标定")
              << " | 基线 B=" << (frame.calib.baselineM * 100.0) << " cm"
              << " | 双目 RMS=" << std::setprecision(3) << frame.calib.stereoRms << " px\n"
              << std::setprecision(2)
              << "  匹配模式 : " << (frame.stereo.usedWls ? "SGBM + WLS 滤波" : "SGBM")
              << " | 宽=" << frame.procSize.width << "x" << frame.procSize.height
              << " | 视差=[" << frame.stereo.usedMinDisp << ", "
              << (frame.stereo.usedMinDisp + frame.stereo.usedNumDisp) << ")"
              << " | 块=" << cfg.matcher.blockSize << "\n"
              << "  有效像素 : " << std::setprecision(1) << frame.stereo.validRatioPct << " %"
              << " | 深度中位数=" << std::setprecision(2) << frame.stereo.medianDepthM << " m"
              << " | 耗时=" << frame.elapsedSec << " 秒\n";

    const int cr = frame.stereo.points3D.rows / 2;
    const int cc = frame.stereo.points3D.cols / 2;
    const cv::Vec3f centerPt = frame.stereo.points3D.at<cv::Vec3f>(cr, cc);
    if (centerPt[2] > 0.0f) {
        std::cout << std::setprecision(3)
                  << "  中心 3D  : (" << centerPt[0] << ", " << centerPt[1] << ", " << centerPt[2] << ") m\n";
    } else {
        std::cout << "  中心 3D  : 无效像素\n";
    }

    if (!skipExport) {
        size_t cloudCount = 0;
        if (!pipeline.exportOutputs(cfg.outDir(), cfg, frame, cloudCount, errorMsg)) {
            std::cerr << "[错误] " << errorMsg << std::endl;
            return 1;
        }
        std::cout << "  已导出   : " << cfg.outDir() << " (点云 " << cloudCount << " 点)\n";
    }

    return 0;
}
