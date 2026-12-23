#pragma once
// =====================================================================
//  AppConfig.h —— 全局配置、匹配参数与文件路径工具
// =====================================================================

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/core.hpp>

#include <string>
#include <vector>

// 立体匹配算法后端
enum class StereoAlgorithm {
    SGBM = 0,       // OpenCV StereoSGBM（默认，支持可选 WLS 滤波）
    PatchMatch = 1, // 通用倾斜平面立体匹配（PatchMatch Stereo，自适应斜面/曲面与物体边界）
    Hybrid = 2      // 混合模式：全分辨率 SGBM 全局打底 + PatchMatch 斜平面精修与补洞
};

// 立体匹配算法参数（后续扩展新算法可在此追加参数字段）
struct MatcherParams {
    StereoAlgorithm algorithm = StereoAlgorithm::SGBM; // 立体匹配算法选择
    bool autoNumDisp = true;    // 是否自动估计视差搜索起点与宽度（同时适配平行与会聚双目）
    int numDisp      = 256;     // 手动视差搜索范围（必须是 16 的正整数倍）
    int blockSize    = 5;       // 匹配窗口边长（必须是 >= 3 的奇数）
    bool useWlsFilter = false;  // 是否启用 OpenCV ximgproc WLS 边缘引导去噪滤波
    bool autoLaserRoi = false;  // 是否自动检测绿色激光区域并裁切深度图/过滤背景
    double wlsLambda = 8000.0;  // WLS 平滑正则强度
    double wlsSigma  = 1.5;     // WLS 对原图边缘的颜色敏感度
    double wlsConfidenceThresh = 128.0; // WLS 置信度过滤阈值（0~255，0=关闭）

    bool operator==(const MatcherParams&) const = default;

    // 规范化参数到 OpenCV 合法范围
    void sanitize();
};

// 软件全局配置（支持默认值运行与 config.yml 持久化）
struct AppConfig {
    // 1. 标定板物理尺寸
    cv::Size boardSize = cv::Size(6, 4);  // 棋盘格内角点排布（列 x 行）
    float squareSizeM  = 0.06f;           // 单格实际边长（米）

    // 2. 图像缩放与匹配参数
    int procWidth = 1400;                 // 匹配前等比缩放的目标宽度（像素）
    MatcherParams matcher;

    // 3. 可视化与点云导出
    bool autoDepthRange  = true;          // 是否按当前帧 5%~95% 有效深度自动适配伪彩色标
    float depthNearM     = 0.5f;          // 手动深度伪彩最近端（米）
    float depthFarM      = 10.0f;         // 手动深度伪彩最远端（米）
    bool autoMaxCloudDepth = true;        // 是否按当前帧 98% 有效深度自动截断远处飞点
    float maxCloudDepthM = 6.0f;          // 手动导出点云保留的最大深度（米）
    int plyStride        = 2;             // 点云下采样步长（每 N 个有效点保存 1 个）
    float plyEdgeJumpPct = 2.0f;          // 点云边缘深度跳变剔除阈值（占当前深度 %，0=关闭）

    // 4. 运行与数据源控制
    std::string datasetDir = "data";      // 当前活动数据源目录（"data" 或 "demo_data"）
    int testPairIndex      = 0;           // 默认测试图对序号（0 起）
    bool forceRecalibrate  = false;       // 命令行兼容：是否忽略标定缓存强制重标定

    // 5. 双目相机预览配置（序列号持久化与默认帧率上限）
    std::string leftCameraSerial;
    std::string rightCameraSerial;
    double cameraPreviewFps = 2.0;

    // 自动定位包含 data/、demo_data/ 或 config.yml 的项目根目录
    std::string projectRoot() const;

    // 当前活动数据源的标定/测试目录与对应默认标定缓存
    std::string calibDirLeft()     const;
    std::string calibDirRight()    const;
    std::string testDirLeft()      const;
    std::string testDirRight()     const;
    std::string outDir()           const;
    std::string calibCachePath()   const;
    std::string configPath()       const;

    // 实拍数据目录（供双目相机预览抓拍固定写入 data/）
    std::string dataCalibDirLeft()  const;
    std::string dataCalibDirRight() const;
    std::string dataTestDirLeft()   const;
    std::string dataTestDirRight()  const;

    // 使用 OpenCV FileStorage 读写 config.yml
    bool loadFromFile(const std::string& path);
    bool saveToFile(const std::string& path) const;
};

// 列出目录下所有 jpg / jpeg / png 图片并按文件名升序排列
std::vector<std::string> listImages(const std::string& dir);
