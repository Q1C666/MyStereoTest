// =====================================================================
//  AppConfig.cpp —— 配置持久化与路径扫描实现
// =====================================================================

#include "AppConfig.h"

#include <algorithm>
#include <cctype>
#include <filesystem>

namespace fs = std::filesystem;

void MatcherParams::sanitize() {
    numDisp = std::max(16, (numDisp / 16) * 16);
    blockSize = std::clamp(blockSize, 3, 21);
    if (blockSize % 2 == 0) {
        ++blockSize;
    }
    wlsLambda = std::max(100.0, wlsLambda);
    wlsSigma  = std::clamp(wlsSigma, 0.1, 5.0);
    wlsConfidenceThresh = std::clamp(wlsConfidenceThresh, 0.0, 255.0);
}

std::string AppConfig::projectRoot() const {
    std::error_code ec;
    for (const char* candidate : {".", "..", "../.."}) {
        const fs::path p(candidate);
        if (fs::exists(p / "data", ec) || fs::exists(p / "demo_data", ec) || fs::exists(p / "config.yml", ec)) {
            const fs::path canon = fs::weakly_canonical(p, ec);
            return (ec ? p : canon).string();
        }
    }
    const fs::path cur = fs::current_path(ec);
    return ec ? std::string(".") : cur.string();
}

namespace {

std::string normalizeDatasetDir(const std::string& raw) {
    return (raw == "demo_data") ? "demo_data" : "data";
}

}  // namespace

std::string AppConfig::calibDirLeft()  const { return (fs::path(projectRoot()) / normalizeDatasetDir(datasetDir) / "calib" / "left").string(); }
std::string AppConfig::calibDirRight() const { return (fs::path(projectRoot()) / normalizeDatasetDir(datasetDir) / "calib" / "right").string(); }
std::string AppConfig::testDirLeft()   const { return (fs::path(projectRoot()) / normalizeDatasetDir(datasetDir) / "test"  / "left").string(); }
std::string AppConfig::testDirRight()  const { return (fs::path(projectRoot()) / normalizeDatasetDir(datasetDir) / "test"  / "right").string(); }
std::string AppConfig::outDir()        const { return (fs::path(projectRoot()) / "out").string(); }
std::string AppConfig::calibCachePath() const {
    const char* fileName = (normalizeDatasetDir(datasetDir) == "demo_data") ? "calib_demo.yml" : "calib_data.yml";
    return (fs::path(outDir()) / fileName).string();
}
std::string AppConfig::configPath()       const { return (fs::path(projectRoot()) / "config.yml").string(); }
std::string AppConfig::dataCalibDirLeft()  const { return (fs::path(projectRoot()) / "data" / "calib" / "left").string(); }
std::string AppConfig::dataCalibDirRight() const { return (fs::path(projectRoot()) / "data" / "calib" / "right").string(); }
std::string AppConfig::dataTestDirLeft()   const { return (fs::path(projectRoot()) / "data" / "test"  / "left").string(); }
std::string AppConfig::dataTestDirRight()  const { return (fs::path(projectRoot()) / "data" / "test"  / "right").string(); }

namespace {

template <typename T>
void readIfPresent(const cv::FileStorage& fs, const char* key, T& dst) {
    const cv::FileNode node = fs[key];
    if (!node.empty()) {
        node >> dst;
    }
}

void readBoolIfPresent(const cv::FileStorage& fs, const char* key, bool& dst) {
    const cv::FileNode node = fs[key];
    if (!node.empty()) {
        int val = dst ? 1 : 0;
        node >> val;
        dst = (val != 0);
    }
}

}  // namespace

bool AppConfig::loadFromFile(const std::string& path) {
    if (!fs::exists(path)) {
        return false;
    }

    try {
        cv::FileStorage storage(path, cv::FileStorage::READ);
        if (!storage.isOpened()) {
            return false;
        }

        int bw = boardSize.width;
        int bh = boardSize.height;
        readIfPresent(storage, "boardWidth", bw);
        readIfPresent(storage, "boardHeight", bh);
        if (bw >= 2 && bh >= 2) {
            boardSize = cv::Size(bw, bh);
        }

        readIfPresent(storage, "squareSizeM", squareSizeM);
        readIfPresent(storage, "procWidth", procWidth);
        procWidth = std::max(192, procWidth);

        int algoVal = static_cast<int>(matcher.algorithm);
        readIfPresent(storage, "stereoAlgorithm", algoVal);
        if (algoVal == static_cast<int>(StereoAlgorithm::PatchMatch)) {
            matcher.algorithm = StereoAlgorithm::PatchMatch;
        } else if (algoVal == static_cast<int>(StereoAlgorithm::Hybrid)) {
            matcher.algorithm = StereoAlgorithm::Hybrid;
        } else {
            matcher.algorithm = StereoAlgorithm::SGBM;
        }
        readBoolIfPresent(storage, "autoNumDisp", matcher.autoNumDisp);
        readIfPresent(storage, "numDisp", matcher.numDisp);
        readIfPresent(storage, "blockSize", matcher.blockSize);
        readBoolIfPresent(storage, "useWlsFilter", matcher.useWlsFilter);
        readBoolIfPresent(storage, "autoLaserRoi", matcher.autoLaserRoi);
        readIfPresent(storage, "wlsLambda", matcher.wlsLambda);
        readIfPresent(storage, "wlsSigma", matcher.wlsSigma);
        readIfPresent(storage, "wlsConfidenceThresh", matcher.wlsConfidenceThresh);
        matcher.sanitize();

        readBoolIfPresent(storage, "autoDepthRange", autoDepthRange);
        readIfPresent(storage, "depthNearM", depthNearM);
        readIfPresent(storage, "depthFarM", depthFarM);
        readBoolIfPresent(storage, "autoMaxCloudDepth", autoMaxCloudDepth);
        readIfPresent(storage, "maxCloudDepthM", maxCloudDepthM);
        readIfPresent(storage, "plyStride", plyStride);
        plyStride = std::max(1, plyStride);
        readIfPresent(storage, "plyEdgeJumpPct", plyEdgeJumpPct);
        plyEdgeJumpPct = std::clamp(plyEdgeJumpPct, 0.0f, 50.0f);

        readIfPresent(storage, "datasetDir", datasetDir);
        datasetDir = normalizeDatasetDir(datasetDir);
        readIfPresent(storage, "testPairIndex", testPairIndex);
        testPairIndex = std::max(0, testPairIndex);
        readBoolIfPresent(storage, "forceRecalibrate", forceRecalibrate);

        readIfPresent(storage, "leftCameraSerial", leftCameraSerial);
        readIfPresent(storage, "rightCameraSerial", rightCameraSerial);
        readIfPresent(storage, "cameraPreviewFps", cameraPreviewFps);
        cameraPreviewFps = std::clamp(cameraPreviewFps, 0.5, 60.0);

        return true;
    } catch (const cv::Exception&) {
        return false;
    }
}

bool AppConfig::saveToFile(const std::string& path) const {
    try {
        cv::FileStorage storage(path, cv::FileStorage::WRITE);
        if (!storage.isOpened()) {
            return false;
        }

        MatcherParams safeMatcher = matcher;
        safeMatcher.sanitize();

        storage << "boardWidth"        << boardSize.width;
        storage << "boardHeight"       << boardSize.height;
        storage << "squareSizeM"       << squareSizeM;
        storage << "procWidth"         << std::max(192, procWidth);
        storage << "stereoAlgorithm"   << static_cast<int>(safeMatcher.algorithm);
        storage << "autoNumDisp"       << (safeMatcher.autoNumDisp ? 1 : 0);
        storage << "numDisp"           << safeMatcher.numDisp;
        storage << "blockSize"         << safeMatcher.blockSize;
        storage << "useWlsFilter"      << (safeMatcher.useWlsFilter ? 1 : 0);
        storage << "autoLaserRoi"      << (safeMatcher.autoLaserRoi ? 1 : 0);
        storage << "wlsLambda"         << safeMatcher.wlsLambda;
        storage << "wlsSigma"          << safeMatcher.wlsSigma;
        storage << "wlsConfidenceThresh" << safeMatcher.wlsConfidenceThresh;
        storage << "autoDepthRange"    << (autoDepthRange ? 1 : 0);
        storage << "depthNearM"        << depthNearM;
        storage << "depthFarM"         << depthFarM;
        storage << "autoMaxCloudDepth" << (autoMaxCloudDepth ? 1 : 0);
        storage << "maxCloudDepthM"    << maxCloudDepthM;
        storage << "plyStride"         << std::max(1, plyStride);
        storage << "plyEdgeJumpPct"    << std::clamp(plyEdgeJumpPct, 0.0f, 50.0f);
        storage << "datasetDir"        << normalizeDatasetDir(datasetDir);
        storage << "testPairIndex"     << std::max(0, testPairIndex);
        storage << "forceRecalibrate"  << (forceRecalibrate ? 1 : 0);
        storage << "leftCameraSerial"  << leftCameraSerial;
        storage << "rightCameraSerial" << rightCameraSerial;
        storage << "cameraPreviewFps"  << std::clamp(cameraPreviewFps, 0.5, 60.0);

        return true;
    } catch (const cv::Exception&) {
        return false;
    }
}

std::vector<std::string> listImages(const std::string& dir) {
    std::vector<std::string> files;
    std::error_code ec;
    if (!fs::is_directory(dir, ec) || ec) {
        return files;
    }

    for (const auto& entry : fs::directory_iterator(dir, ec)) {
        if (ec) {
            break;
        }
        std::error_code entryEc;
        if (!entry.is_regular_file(entryEc) || entryEc) {
            continue;
        }
        std::string ext = entry.path().extension().string();
        for (char& ch : ext) {
            ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        }
        if (ext == ".jpg" || ext == ".jpeg" || ext == ".png") {
            files.push_back(entry.path().string());
        }
    }

    std::sort(files.begin(), files.end());
    return files;
}
