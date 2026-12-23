// =====================================================================
//  PatchMatchMatcher.cpp —— 两层粗到精倾斜平面立体匹配（OpenCV 多核并行）
// =====================================================================

#include "PatchMatchMatcher.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace {

// 局部中心化斜平面：在视图像素 (u0, v0) 处表示 d(u, v) = d + a*(u - u0) + b*(v - v0)
// 统一视差约定：d = uL - uR（左视图对应 uR = uL - d；右视图对应 uL = uR + d）
struct Plane {
    float d = 0.0f;
    float a = 0.0f;
    float b = 0.0f;
    float cost = std::numeric_limits<float>::max();
};

// 物理单调无自遮挡斜率约束（左图 1 - aL > 0，右图 1 + aR > 0，对称区间）
constexpr float kMinSlopeLeft  = -1.5f;
constexpr float kMaxSlopeLeft  =  0.72f;
constexpr float kMinSlopeRight = -0.72f;
constexpr float kMaxSlopeRight =  1.5f;
constexpr float kMaxSlopeY     =  1.5f;

// 匹配代价截断参数（normGray 已做局部零均值归一化，亮度与梯度取均衡权重以兼顾自然光与主动光）
constexpr float kAlphaGrad = 0.55f;
constexpr float kTauInt    = 32.0f;
constexpr float kTauGrad   = 12.0f;
constexpr float kGradGain  = 2.2f;
constexpr float kOutCost   = (1.0f - kAlphaGrad) * kTauInt + kAlphaGrad * kGradGain * kTauGrad;
constexpr float kAswGamma  = 30.0f;  // BGR 三通道 L1 颜色距离衰减系数

// 轻量确定性随机数（无锁、零开销、结果可复现）
inline uint32_t nextRand(uint32_t& state) {
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return state;
}

inline float randUnit(uint32_t& state) {
    return static_cast<float>(nextRand(state) & 0x00FFFFFFu) * (1.0f / 16777216.0f);
}

inline float randSigned(uint32_t& state) {
    return randUnit(state) * 2.0f - 1.0f;
}

inline uint32_t makeSeed(int r, int c, int tag) {
    uint32_t s = static_cast<uint32_t>(r * 73856093) ^
                 static_cast<uint32_t>(c * 19349663) ^
                 static_cast<uint32_t>(tag * 83492791 + 0x9E3779B9u);
    return s == 0 ? 1u : s;
}

struct ViewFeatures {
    cv::Mat guideBgr;  // CV_8UC3，ASW 引导图
    cv::Mat gray;      // CV_8UC1，局部归一化灰度
    cv::Mat gx;        // CV_32FC1，水平梯度
    cv::Mat gy;        // CV_32FC1，竖直梯度

    void build(const cv::Mat& bgr, const cv::Mat& normGray, bool smoothGuide) {
        if (smoothGuide) {
            cv::GaussianBlur(bgr, guideBgr, cv::Size(0, 0), 2.5);
        } else {
            guideBgr = bgr;
        }
        gray = normGray;
        cv::Sobel(normGray, gx, CV_32F, 1, 0, 3, 1.0 / 8.0);
        cv::Sobel(normGray, gy, CV_32F, 0, 1, 3, 1.0 / 8.0);
    }
};

struct ExpLut {
    std::array<float, 766> table{};
    ExpLut() {
        for (int i = 0; i <= 765; ++i) {
            table[i] = std::exp(-static_cast<float>(i) / kAswGamma);
        }
    }
};

const ExpLut kExpLut;

// 单像素源窗口缓存：在空间传播与多轮微调中复用同一 (r, c) 的 25/49 个 ASW 颜色权重与源图特征
constexpr int kMaxPatchRows = 8;
constexpr int kMaxPatchPts  = 64;

struct PatchRow {
    const uchar* dstGray = nullptr;
    const float* dstGx   = nullptr;
    const float* dstGy   = nullptr;
    float dy = 0.0f;
    uint16_t start = 0;
    uint16_t count = 0;
};

struct PatchPoint {
    float x   = 0.0f;
    float dx  = 0.0f;
    float w   = 0.0f;
    float sI  = 0.0f;
    float sGx = 0.0f;
    float sGy = 0.0f;
};

struct CachedPatch {
    std::array<PatchRow, kMaxPatchRows> rows{};
    std::array<PatchPoint, kMaxPatchPts> pts{};
    int numRows = 0;
    float invSumW = 0.0f;
};

void buildCachedPatch(int r,
                      int c,
                      int radius,
                      int step,
                      const ViewFeatures& src,
                      const ViewFeatures& dst,
                      CachedPatch& out) {
    const int rows = src.gray.rows;
    const int cols = src.gray.cols;
    const auto& lut = kExpLut.table;

    const cv::Vec3b centerCol = src.guideBgr.at<cv::Vec3b>(r, c);
    const int cb = centerCol[0];
    const int cg = centerCol[1];
    const int cr = centerCol[2];

    float sumW = 0.0f;
    int numRows = 0;
    int numPts = 0;

    for (int dy = -radius; dy <= radius && numRows < kMaxPatchRows; dy += step) {
        const int y = r + dy;
        if (y < 0 || y >= rows) continue;

        const cv::Vec3b* srcBgrRow = src.guideBgr.ptr<cv::Vec3b>(y);
        const uchar* srcGrayRow    = src.gray.ptr<uchar>(y);
        const float* srcGxRow      = src.gx.ptr<float>(y);
        const float* srcGyRow      = src.gy.ptr<float>(y);

        const int rowStart = numPts;
        for (int dx = -radius; dx <= radius && numPts < kMaxPatchPts; dx += step) {
            const int x = c + dx;
            if (x < 0 || x >= cols) continue;

            const cv::Vec3b& sc = srcBgrRow[x];
            const int l1 = std::abs(static_cast<int>(sc[0]) - cb) +
                           std::abs(static_cast<int>(sc[1]) - cg) +
                           std::abs(static_cast<int>(sc[2]) - cr);
            const float w = lut[l1];
            sumW += w;

            out.pts[numPts++] = {
                static_cast<float>(x),
                static_cast<float>(dx),
                w,
                static_cast<float>(srcGrayRow[x]),
                srcGxRow[x],
                srcGyRow[x]
            };
        }

        if (numPts > rowStart) {
            out.rows[numRows++] = {
                dst.gray.ptr<uchar>(y),
                dst.gx.ptr<float>(y),
                dst.gy.ptr<float>(y),
                static_cast<float>(dy),
                static_cast<uint16_t>(rowStart),
                static_cast<uint16_t>(numPts - rowStart)
            };
        }
    }

    out.numRows = numRows;
    out.invSumW = (sumW > 1e-5f) ? (1.0f / sumW) : 0.0f;
}

inline float evalCachedPlaneCost(const CachedPatch& patch,
                                 int cols,
                                 float d0,
                                 float a,
                                 float b,
                                 int dirSign) {
    if (patch.invSumW == 0.0f) {
        return kOutCost;
    }

    const float fDir = static_cast<float>(dirSign);
    const float maxX = static_cast<float>(cols - 1);
    float sumC = 0.0f;

    for (int ri = 0; ri < patch.numRows; ++ri) {
        const PatchRow& row = patch.rows[ri];
        const uchar* dstGrayRow = row.dstGray;
        const float* dstGxRow   = row.dstGx;
        const float* dstGyRow   = row.dstGy;
        const float dRowBase = d0 + b * row.dy;
        const int end = static_cast<int>(row.start) + static_cast<int>(row.count);

        for (int pi = row.start; pi < end; ++pi) {
            const PatchPoint& pt = patch.pts[pi];
            const float disp = dRowBase + a * pt.dx;
            const float xOther = pt.x + fDir * disp;
            if (xOther < 0.0f || xOther >= maxX) {
                sumC += pt.w * kOutCost;
                continue;
            }

            const int x0 = static_cast<int>(xOther);
            const float fx = xOther - static_cast<float>(x0);
            const float f0 = 1.0f - fx;

            const float dI  = f0 * static_cast<float>(dstGrayRow[x0]) + fx * static_cast<float>(dstGrayRow[x0 + 1]);
            const float dGx = f0 * dstGxRow[x0] + fx * dstGxRow[x0 + 1];
            const float dGy = f0 * dstGyRow[x0] + fx * dstGyRow[x0 + 1];

            const float diffI = std::min(std::abs(pt.sI - dI), kTauInt);
            const float diffG = std::min(std::abs(pt.sGx - dGx) + std::abs(pt.sGy - dGy), kTauGrad);
            sumC += pt.w * ((1.0f - kAlphaGrad) * diffI + kAlphaGrad * kGradGain * diffG);
        }
    }

    return sumC * patch.invSumW;
}

// 计算单像素斜平面窗口匹配代价（供单次评估路径如视角传播使用；dirSign = -1 左→右，+1 右→左）
float evalPlaneCost(int r,
                    int c,
                    float d0,
                    float a,
                    float b,
                    int radius,
                    int step,
                    int dirSign,
                    const ViewFeatures& src,
                    const ViewFeatures& dst) {
    const int rows = src.gray.rows;
    const int cols = src.gray.cols;
    const auto& lut = kExpLut.table;

    const cv::Vec3b centerCol = src.guideBgr.at<cv::Vec3b>(r, c);
    const int cb = centerCol[0];
    const int cg = centerCol[1];
    const int cr = centerCol[2];

    float sumW = 0.0f;
    float sumC = 0.0f;
    const float fDir = static_cast<float>(dirSign);

    for (int dy = -radius; dy <= radius; dy += step) {
        const int y = r + dy;
        if (y < 0 || y >= rows) continue;

        const cv::Vec3b* srcBgrRow = src.guideBgr.ptr<cv::Vec3b>(y);
        const uchar* srcGrayRow    = src.gray.ptr<uchar>(y);
        const float* srcGxRow      = src.gx.ptr<float>(y);
        const float* srcGyRow      = src.gy.ptr<float>(y);

        const uchar* dstGrayRow    = dst.gray.ptr<uchar>(y);
        const float* dstGxRow      = dst.gx.ptr<float>(y);
        const float* dstGyRow      = dst.gy.ptr<float>(y);

        const float dRowBase = d0 + b * static_cast<float>(dy);

        for (int dx = -radius; dx <= radius; dx += step) {
            const int x = c + dx;
            if (x < 0 || x >= cols) continue;

            const cv::Vec3b& sc = srcBgrRow[x];
            const int l1 = std::abs(static_cast<int>(sc[0]) - cb) +
                           std::abs(static_cast<int>(sc[1]) - cg) +
                           std::abs(static_cast<int>(sc[2]) - cr);
            const float w = lut[l1];
            sumW += w;

            const float disp = dRowBase + a * static_cast<float>(dx);
            const float xOther = static_cast<float>(x) + fDir * disp;
            if (xOther < 0.0f || xOther >= static_cast<float>(cols - 1)) {
                sumC += w * kOutCost;
                continue;
            }

            const int x0 = static_cast<int>(xOther);
            const float fx = xOther - static_cast<float>(x0);
            const float f0 = 1.0f - fx;

            const float dI  = f0 * static_cast<float>(dstGrayRow[x0]) + fx * static_cast<float>(dstGrayRow[x0 + 1]);
            const float dGx = f0 * dstGxRow[x0] + fx * dstGxRow[x0 + 1];
            const float dGy = f0 * dstGyRow[x0] + fx * dstGyRow[x0 + 1];

            const float diffI = std::min(std::abs(static_cast<float>(srcGrayRow[x]) - dI), kTauInt);
            const float diffG = std::min(std::abs(srcGxRow[x] - dGx) + std::abs(srcGyRow[x] - dGy), kTauGrad);
            sumC += w * ((1.0f - kAlphaGrad) * diffI + kAlphaGrad * kGradGain * diffG);
        }
    }

    return (sumW > 1e-5f) ? (sumC / sumW) : kOutCost;
}

inline bool isSlopeValid(float a, float b, bool isLeft) {
    const float aMin = isLeft ? kMinSlopeLeft : kMinSlopeRight;
    const float aMax = isLeft ? kMaxSlopeLeft : kMaxSlopeRight;
    return a >= aMin && a <= aMax && b >= -kMaxSlopeY && b <= kMaxSlopeY;
}

inline void clampSlope(float& a, float& b, bool isLeft) {
    a = std::clamp(a, isLeft ? kMinSlopeLeft : kMinSlopeRight,
                      isLeft ? kMaxSlopeLeft : kMaxSlopeRight);
    b = std::clamp(b, -kMaxSlopeY, kMaxSlopeY);
}

// 将左图视差种子按 Z-buffer（前景大视差优先）投影到右图，并修补取整造成的 1px 离散空隙
cv::Mat projectSeedLeftToRight(const cv::Mat& seedL, float invalidSeedThresh, bool fill1pxGaps) {
    cv::Mat seedR(seedL.size(), CV_32FC1, cv::Scalar(invalidSeedThresh - 10.0f));
    for (int sr = 0; sr < seedL.rows; ++sr) {
        const float* sRow = seedL.ptr<float>(sr);
        float* rRow = seedR.ptr<float>(sr);
        for (int sc = 0; sc < seedL.cols; ++sc) {
            const float d = sRow[sc];
            if (d <= invalidSeedThresh) continue;
            const int rc = static_cast<int>(std::lround(static_cast<float>(sc) - d));
            if (rc >= 0 && rc < seedL.cols &&
                (rRow[rc] <= invalidSeedThresh || d > rRow[rc])) {
                rRow[rc] = d;
            }
        }
        if (fill1pxGaps) {
            for (int c = 1; c < seedL.cols - 1; ++c) {
                if (rRow[c] <= invalidSeedThresh &&
                    rRow[c - 1] > invalidSeedThresh && rRow[c + 1] > invalidSeedThresh &&
                    std::abs(rRow[c - 1] - rRow[c + 1]) <= 2.5f) {
                    rRow[c] = 0.5f * (rRow[c - 1] + rRow[c + 1]);
                }
            }
        }
    }
    return seedR;
}

// 从稠密视差种子邻域估计初始局部斜率 (a, b)，避免在台阶边跨断层求导
void estimateSeedSlope(const cv::Mat& seed,
                       int r,
                       int c,
                       float invalidSeedThresh,
                       bool isLeft,
                       float& outA,
                       float& outB) {
    outA = 0.0f;
    outB = 0.0f;
    const int k = 2;
    if (c >= k && c + k < seed.cols) {
        const float dl = seed.at<float>(r, c - k);
        const float dr = seed.at<float>(r, c + k);
        if (dl > invalidSeedThresh && dr > invalidSeedThresh && std::abs(dr - dl) <= 3.5f) {
            outA = (dr - dl) / static_cast<float>(2 * k);
        }
    }
    if (r >= k && r + k < seed.rows) {
        const float du = seed.at<float>(r - k, c);
        const float dd = seed.at<float>(r + k, c);
        if (du > invalidSeedThresh && dd > invalidSeedThresh && std::abs(dd - du) <= 3.5f) {
            outB = (dd - du) / static_cast<float>(2 * k);
        }
    }
    clampSlope(outA, outB, isLeft);
}

// 在单个尺度上运行双视角红黑 PatchMatch 迭代（支持上层平面引导与左右对称粗搜/全分辨率种子）
void runLevel(const ViewFeatures& featL,
              const ViewFeatures& featR,
              float minDisp,
              float maxDisp,
              int radius,
              int step,
              int iterations,
              const cv::Mat& activeMaskL,
              int colR0,
              int colR1,
              const std::vector<Plane>* initPlanesL,
              const std::vector<Plane>* initPlanesR,
              const cv::Mat& seedDispCoarse,
              float invalidSeedThresh,
              bool denseFineSeed,
              std::vector<Plane>& planesL,
              std::vector<Plane>& planesR) {
    const int rows = featL.gray.rows;
    const int cols = featL.gray.cols;
    const size_t total = static_cast<size_t>(rows) * static_cast<size_t>(cols);
    planesL.resize(total);
    planesR.resize(total);

    const bool hasMaskL = !activeMaskL.empty() && activeMaskL.size() == featL.gray.size();
    const bool hasSeed  = !seedDispCoarse.empty() && seedDispCoarse.type() == CV_32FC1;
    const float seedScaleX = hasSeed ? (static_cast<float>(cols) / static_cast<float>(seedDispCoarse.cols)) : 1.0f;
    const float seedScaleY = hasSeed ? (static_cast<float>(rows) / static_cast<float>(seedDispCoarse.rows)) : 1.0f;
    const float dispSpan = std::max(1.0f, maxDisp - minDisp);

    // 将左图视差种子投影一份给右图，消除左右起手不对称
    cv::Mat seedDispRight;
    if (hasSeed && (!initPlanesR || denseFineSeed)) {
        seedDispRight = projectSeedLeftToRight(seedDispCoarse, invalidSeedThresh, denseFineSeed);
    }

    auto initView = [&](bool isLeft) {
        const ViewFeatures& src = isLeft ? featL : featR;
        const ViewFeatures& dst = isLeft ? featR : featL;
        const int dirSign = isLeft ? -1 : +1;
        const std::vector<Plane>* initFromPrev = isLeft ? initPlanesL : initPlanesR;
        std::vector<Plane>& dstPlanes = isLeft ? planesL : planesR;
        const cv::Mat& viewSeed = isLeft ? seedDispCoarse : seedDispRight;
        const bool hasViewSeed = !viewSeed.empty();

        cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
            for (int r = range.start; r < range.end; ++r) {
                const uchar* mRow = (isLeft && hasMaskL) ? activeMaskL.ptr<uchar>(r) : nullptr;
                const int cStart = isLeft ? 0 : colR0;
                const int cEnd   = isLeft ? cols : colR1;
                const int sr = hasViewSeed ? std::clamp(static_cast<int>(r / seedScaleY), 0, viewSeed.rows - 1) : 0;
                const float* seedRow = hasViewSeed ? viewSeed.ptr<float>(sr) : nullptr;

                for (int c = cStart; c < cEnd; ++c) {
                    if (mRow && mRow[c] == 0) continue;

                    uint32_t rng = makeSeed(r, c, isLeft ? 11 : 29);
                    Plane p;
                    if (initFromPrev) {
                        CachedPatch patch;
                        buildCachedPatch(r, c, radius, step, src, dst, patch);

                        // 细层：继承粗层上采样斜平面
                        p = (*initFromPrev)[static_cast<size_t>(r) * cols + c];
                        p.d = std::clamp(p.d, minDisp, maxDisp);
                        clampSlope(p.a, p.b, isLeft);
                        p.cost = evalCachedPlaneCost(patch, cols, p.d, p.a, p.b, dirSign);

                        // 混合模式双源择优：若全分辨率 SGBM 有效，仅当粗层斜平面代价显著更低时才推翻 SGBM，
                        // 从而在纯色/弱纹理平局区保持左右一致，在斜面/错配区由斜平面胜出
                        bool anchoredBySeed = false;
                        if (denseFineSeed && seedRow) {
                            const float sd = seedRow[c];
                            if (sd > invalidSeedThresh && sd >= minDisp && sd <= maxDisp) {
                                float sa = 0.0f, sb = 0.0f;
                                estimateSeedSlope(viewSeed, r, c, invalidSeedThresh, isLeft, sa, sb);
                                const float sc = evalCachedPlaneCost(patch, cols, sd, sa, sb, dirSign);
                                if (sc <= p.cost + 0.15f) {
                                    p = {sd, sa, sb, sc};
                                    anchoredBySeed = true;
                                }
                            }
                        }

                        // 每 4 个像素额外探测一次随机平面，防止粗层局部误区锁死
                        if (!anchoredBySeed && ((r + c) & 3) == 0) {
                            const float rd = minDisp + randUnit(rng) * dispSpan;
                            const float ra = randSigned(rng) * 0.45f;
                            const float rb = randSigned(rng) * 0.45f;
                            const float rc = evalCachedPlaneCost(patch, cols, rd, ra, rb, dirSign);
                            if (rc < p.cost) {
                                p = {rd, ra, rb, rc};
                            }
                        }
                    } else {
                        // 无粗层初值时：窄带混合模式保留全部有效全分辨率 SGBM 种子与局部斜率；普通粗层按半数棋盘混入种子+随机探索
                        bool usedSeed = false;
                        if (denseFineSeed && seedRow) {
                            const float sd = seedRow[c];
                            if (sd > invalidSeedThresh && sd >= minDisp && sd <= maxDisp) {
                                p.d = sd;
                                estimateSeedSlope(viewSeed, r, c, invalidSeedThresh, isLeft, p.a, p.b);
                                usedSeed = true;
                            }
                        } else if (seedRow && ((r + c) & 1) == 0) {
                            const int sc = std::clamp(static_cast<int>(c / seedScaleX), 0, viewSeed.cols - 1);
                            const float rawSeed = seedRow[sc];
                            if (rawSeed > invalidSeedThresh) {
                                const float sd = rawSeed * seedScaleX;
                                if (sd >= minDisp && sd <= maxDisp) {
                                    p.d = sd;
                                    p.a = randSigned(rng) * 0.15f;
                                    p.b = randSigned(rng) * 0.15f;
                                    usedSeed = true;
                                }
                            }
                        }
                        if (!usedSeed) {
                            p.d = minDisp + randUnit(rng) * dispSpan;
                            p.a = randSigned(rng) * 0.5f;
                            p.b = randSigned(rng) * 0.5f;
                        }
                        clampSlope(p.a, p.b, isLeft);
                        p.cost = evalPlaneCost(r, c, p.d, p.a, p.b, radius, step, dirSign, src, dst);
                    }
                    dstPlanes[static_cast<size_t>(r) * cols + c] = p;
                }
            }
        });
    };

    initView(true);
    initView(false);

    // 多尺度异色棋盘格邻居（dr + dc 均为奇数，100% 无锁并行；粗层含 ±21 远跳跨过大块弱纹理/过曝斑）
    static constexpr int kFineOffsets[12][2] = {
        {-1, 0}, {1, 0}, {0, -1}, {0, 1},
        {-3, 0}, {3, 0}, {0, -3}, {0, 3},
        {-9, 0}, {9, 0}, {0, -9}, {0, 9}
    };
    static constexpr int kCoarseOffsets[16][2] = {
        {-1, 0}, {1, 0}, {0, -1}, {0, 1},
        {-3, 0}, {3, 0}, {0, -3}, {0, 3},
        {-9, 0}, {9, 0}, {0, -9}, {0, 9},
        {-21, 0}, {21, 0}, {0, -21}, {0, 21}
    };
    const bool hasInitPlanes = (initPlanesL != nullptr);
    const bool anchoredFine  = hasInitPlanes || denseFineSeed;
    const int (*offsets)[2]  = hasInitPlanes ? kFineOffsets : kCoarseOffsets;
    const int numOffsets     = hasInitPlanes ? 12 : 16;

    // 混合模式下要求候选平面严格优于当前代价一个极小容差，防止纯色无纹理区随机平局破坏左右一致的 SGBM 初值
    const float improveEps = denseFineSeed ? 0.02f : 0.0f;

    const float initDeltaD = anchoredFine ? std::max(4.0f, dispSpan * 0.08f) : (dispSpan * 0.45f);
    const float initDeltaS = anchoredFine ? 0.40f : 0.60f;
    const int refineSteps  = anchoredFine ? 4 : 5;

    for (int iter = 0; iter < iterations; ++iter) {
        // 1. 红黑棋盘格空间传播 + 逐级平面微调（左右视图各自执行）
        auto spatialAndRefine = [&](bool isLeft) {
            const ViewFeatures& src = isLeft ? featL : featR;
            const ViewFeatures& dst = isLeft ? featR : featL;
            const int dirSign = isLeft ? -1 : +1;
            std::vector<Plane>& planes = isLeft ? planesL : planesR;
            const int cStart = isLeft ? 0 : colR0;
            const int cEnd   = isLeft ? cols : colR1;

            for (int parity = 0; parity < 2; ++parity) {
                cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
                    CachedPatch patch;
                    for (int r = range.start; r < range.end; ++r) {
                        const uchar* mRow = (isLeft && hasMaskL) ? activeMaskL.ptr<uchar>(r) : nullptr;
                        int c = cStart + (((r + cStart) & 1) == parity ? 0 : 1);
                        for (; c < cEnd; c += 2) {
                            if (mRow && mRow[c] == 0) continue;

                            Plane& cur = planes[static_cast<size_t>(r) * cols + c];
                            buildCachedPatch(r, c, radius, step, src, dst, patch);

                            // 多尺度异色空间传播：将近邻与远距好平面延伸到当前像素 (r, c)
                            for (int oi = 0; oi < numOffsets; ++oi) {
                                const int nr = r + offsets[oi][0];
                                const int nc = c + offsets[oi][1];
                                if (nr < 0 || nr >= rows || nc < cStart || nc >= cEnd) continue;
                                if (isLeft && hasMaskL && activeMaskL.at<uchar>(nr, nc) == 0) continue;

                                const Plane& nb = planes[static_cast<size_t>(nr) * cols + nc];
                                if (nb.cost >= std::numeric_limits<float>::max() * 0.5f) continue;

                                const float candD = nb.d + nb.a * static_cast<float>(c - nc)
                                                         + nb.b * static_cast<float>(r - nr);
                                if (candD < minDisp || candD > maxDisp) continue;

                                const float candCost = evalCachedPlaneCost(
                                    patch, cols, candD, nb.a, nb.b, dirSign);
                                if (candCost + improveEps < cur.cost) {
                                    cur = {candD, nb.a, nb.b, candCost};
                                }
                            }

                            // 逐轮衰减随机微调（同时微调中心视差与斜率）
                            uint32_t rng = makeSeed(r, c, (iter * 4 + parity * 2 + (isLeft ? 1 : 0)) * 97);
                            float dRange = initDeltaD * std::pow(0.5f, static_cast<float>(iter));
                            float sRange = initDeltaS * std::pow(0.5f, static_cast<float>(iter));
                            for (int k = 0; k < refineSteps; ++k) {
                                const float candD = std::clamp(cur.d + randSigned(rng) * dRange, minDisp, maxDisp);
                                float candA = cur.a + randSigned(rng) * sRange;
                                float candB = cur.b + randSigned(rng) * sRange;
                                clampSlope(candA, candB, isLeft);

                                const float candCost = evalCachedPlaneCost(
                                    patch, cols, candD, candA, candB, dirSign);
                                if (candCost + improveEps < cur.cost) {
                                    cur = {candD, candA, candB, candCost};
                                }
                                dRange *= 0.5f;
                                sRange *= 0.5f;
                            }
                        }
                    }
                });
            }
        };

        spatialAndRefine(true);
        spatialAndRefine(false);

        // 2. 视角传播（极线同行严格对齐，按行并行零锁竞争）
        // 左→右：aR = aL / (1 - aL), bR = bL / (1 - aL)；右→左：aL = aR / (1 + aR), bL = bR / (1 + aR)
        auto viewPropagate = [&](bool leftToRight) {
            const ViewFeatures& dstSrcFeat = leftToRight ? featR : featL;
            const ViewFeatures& dstRefFeat = leftToRight ? featL : featR;
            const int dstDirSign = leftToRight ? +1 : -1;
            const std::vector<Plane>& srcPlanes = leftToRight ? planesL : planesR;
            std::vector<Plane>& dstPlanes       = leftToRight ? planesR : planesL;
            const int srcC0 = leftToRight ? 0 : colR0;
            const int srcC1 = leftToRight ? cols : colR1;
            const int dstC0 = leftToRight ? colR0 : 0;
            const int dstC1 = leftToRight ? colR1 : cols;

            cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
                for (int r = range.start; r < range.end; ++r) {
                    const uchar* srcMask = (leftToRight && hasMaskL) ? activeMaskL.ptr<uchar>(r) : nullptr;
                    const uchar* dstMask = (!leftToRight && hasMaskL) ? activeMaskL.ptr<uchar>(r) : nullptr;

                    for (int c = srcC0; c < srcC1; ++c) {
                        if (srcMask && srcMask[c] == 0) continue;
                        const Plane& sp = srcPlanes[static_cast<size_t>(r) * cols + c];
                        if (sp.cost >= std::numeric_limits<float>::max() * 0.5f) continue;

                        const float denom = leftToRight ? (1.0f - sp.a) : (1.0f + sp.a);
                        if (denom < 0.2f) continue;

                        const float dstA = sp.a / denom;
                        const float dstB = sp.b / denom;
                        if (!isSlopeValid(dstA, dstB, !leftToRight)) continue;

                        const float xDstF = leftToRight
                            ? (static_cast<float>(c) - sp.d)
                            : (static_cast<float>(c) + sp.d);
                        const int xDst = static_cast<int>(std::lround(xDstF));
                        if (xDst < dstC0 || xDst >= dstC1) continue;
                        if (dstMask && dstMask[xDst] == 0) continue;

                        const float candD = sp.d + dstA * (static_cast<float>(xDst) - xDstF);
                        if (candD < minDisp || candD > maxDisp) continue;

                        Plane& dp = dstPlanes[static_cast<size_t>(r) * cols + xDst];
                        const float candCost = evalPlaneCost(
                            r, xDst, candD, dstA, dstB, radius, step, dstDirSign, dstSrcFeat, dstRefFeat);
                        if (candCost + improveEps < dp.cost) {
                            dp = {candD, dstA, dstB, candCost};
                        }
                    }
                }
            });
        };

        viewPropagate(true);
        viewPropagate(false);
    }
}

// 粗层平面图 2x 上采样到细层（视差放大对应比例，斜率 a/b 尺度不变）
std::vector<Plane> upsamplePlanes(const std::vector<Plane>& coarse,
                                  int cRows,
                                  int cCols,
                                  int fRows,
                                  int fCols) {
    std::vector<Plane> fine(static_cast<size_t>(fRows) * static_cast<size_t>(fCols));
    const float scaleX = static_cast<float>(fCols) / static_cast<float>(cCols);
    const float scaleY = static_cast<float>(fRows) / static_cast<float>(cRows);

    for (int r = 0; r < fRows; ++r) {
        const float srcY = (static_cast<float>(r) + 0.5f) / scaleY - 0.5f;
        const int cr = std::clamp(static_cast<int>(std::lround(srcY)), 0, cRows - 1);
        const float dy = static_cast<float>(r) - (static_cast<float>(cr) + 0.5f) * scaleY + 0.5f;

        for (int c = 0; c < fCols; ++c) {
            const float srcX = (static_cast<float>(c) + 0.5f) / scaleX - 0.5f;
            const int cc = std::clamp(static_cast<int>(std::lround(srcX)), 0, cCols - 1);
            const float dx = static_cast<float>(c) - (static_cast<float>(cc) + 0.5f) * scaleX + 0.5f;

            const Plane& cp = coarse[static_cast<size_t>(cr) * cCols + cc];
            Plane fp;
            fp.a = cp.a;
            fp.b = cp.b;
            fp.d = cp.d * scaleX + fp.a * dx + fp.b * dy;
            fp.cost = std::numeric_limits<float>::max();
            fine[static_cast<size_t>(r) * fCols + c] = fp;
        }
    }
    return fine;
}

}  // namespace

void PatchMatchMatcher::compute(const cv::Mat& bgrL,
                                const cv::Mat& bgrR,
                                const cv::Mat& normGrayL,
                                const cv::Mat& normGrayR,
                                int minDisp,
                                int numDisp,
                                cv::Mat& outDisp,
                                cv::Mat& outValidMask,
                                const cv::Mat& seedDispCoarse,
                                float invalidSeedThresh,
                                const cv::Mat& roiMaskL,
                                bool smoothGuide,
                                bool denseFullSeed) {
    const int rows = normGrayL.rows;
    const int cols = normGrayL.cols;
    outDisp = cv::Mat(rows, cols, CV_32FC1, cv::Scalar(static_cast<float>(minDisp)));
    outValidMask = cv::Mat::zeros(rows, cols, CV_8UC1);
    if (rows < 16 || cols < 16 || numDisp <= 0) {
        return;
    }

    const float fMinDisp = static_cast<float>(minDisp);
    const float fMaxDisp = static_cast<float>(minDisp + numDisp - 1);

    // 若指定左图 ROI，适度外扩以免边界传播截断，并同步收敛右图需计算的列区间提速
    cv::Mat activeMaskL;
    int colR0 = 0;
    int colR1 = cols;
    if (!roiMaskL.empty() && roiMaskL.size() == normGrayL.size()) {
        cv::dilate(roiMaskL, activeMaskL, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(25, 25)));
        const cv::Rect boxL = cv::boundingRect(activeMaskL);
        if (boxL.width > 0 && boxL.height > 0) {
            colR0 = std::clamp(boxL.x - (minDisp + numDisp) - 16, 0, cols);
            colR1 = std::clamp(boxL.x + boxL.width - minDisp + 16, 0, cols);
            if (colR0 >= colR1) {
                colR0 = 0;
                colR1 = cols;
            }
        }
    }

    // 两层粗到精金字塔：尺寸足够大时先在 1/2 缩图跑粗层抓全局轮廓与弱纹理，再回全图精修斜平面
    std::vector<Plane> initL, initR;
    const bool useCoarseLevel = (rows >= 120 && cols >= 160);
    if (useCoarseLevel) {
        const cv::Size cSize(cols / 2, rows / 2);
        cv::Mat cBgrL, cBgrR, cGrayL, cGrayR, cMaskL;
        cv::resize(bgrL, cBgrL, cSize, 0.0, 0.0, cv::INTER_AREA);
        cv::resize(bgrR, cBgrR, cSize, 0.0, 0.0, cv::INTER_AREA);
        cv::resize(normGrayL, cGrayL, cSize, 0.0, 0.0, cv::INTER_AREA);
        cv::resize(normGrayR, cGrayR, cSize, 0.0, 0.0, cv::INTER_AREA);
        if (!activeMaskL.empty()) {
            cv::resize(activeMaskL, cMaskL, cSize, 0.0, 0.0, cv::INTER_NEAREST);
        }

        ViewFeatures cFeatL, cFeatR;
        cFeatL.build(cBgrL, cGrayL, smoothGuide);
        cFeatR.build(cBgrR, cGrayR, smoothGuide);

        const float scaleX = static_cast<float>(cSize.width) / static_cast<float>(cols);
        const int cColR0 = std::clamp(static_cast<int>(std::floor(colR0 * scaleX)) - 4, 0, cSize.width);
        const int cColR1 = std::clamp(static_cast<int>(std::ceil(colR1 * scaleX)) + 4, 0, cSize.width);

        std::vector<Plane> coarseL, coarseR;
        // shortcut: fixed 2-level pyramid (49-pt fine / 25-pt coarse sparse window) balances 2-5s CPU speed and accuracy; add GPU/CUDA backend if real-time FPS is needed.
        runLevel(cFeatL, cFeatR,
                 fMinDisp * scaleX, fMaxDisp * scaleX,
                 4, 2, 3,
                 cMaskL, cColR0, cColR1,
                 nullptr, nullptr,
                 seedDispCoarse, invalidSeedThresh, false,
                 coarseL, coarseR);

        initL = upsamplePlanes(coarseL, cSize.height, cSize.width, rows, cols);
        initR = upsamplePlanes(coarseR, cSize.height, cSize.width, rows, cols);
    }

    ViewFeatures featL, featR;
    featL.build(bgrL, normGrayL, smoothGuide);
    featR.build(bgrR, normGrayR, smoothGuide);

    const bool useDenseFine = denseFullSeed && !seedDispCoarse.empty() &&
                              seedDispCoarse.size() == normGrayL.size();
    const int fineIters = (useDenseFine && useCoarseLevel) ? 2 : 3;

    std::vector<Plane> planesL, planesR;
    runLevel(featL, featR,
             fMinDisp, fMaxDisp,
             6, 2, fineIters,
             activeMaskL, colR0, colR1,
             useCoarseLevel ? &initL : nullptr,
             useCoarseLevel ? &initR : nullptr,
             (useDenseFine || !useCoarseLevel) ? seedDispCoarse : cv::Mat(),
             invalidSeedThresh, useDenseFine,
             planesL, planesR);

    // 严格左右一致性检验（LR-Check）：剔除物体边缘的单目遮挡盲区与错配，宁缺毋滥
    constexpr float kLrThresh = 1.25f;
    const bool hasMaskL = !activeMaskL.empty();
    for (int r = 0; r < rows; ++r) {
        const uchar* mRow = hasMaskL ? activeMaskL.ptr<uchar>(r) : nullptr;
        float* dRow = outDisp.ptr<float>(r);
        uchar* vRow = outValidMask.ptr<uchar>(r);

        for (int c = 0; c < cols; ++c) {
            if (mRow && mRow[c] == 0) continue;

            const Plane& pl = planesL[static_cast<size_t>(r) * cols + c];
            if (pl.cost >= kOutCost * 0.98f) continue;

            const float xR = static_cast<float>(c) - pl.d;
            if (xR < static_cast<float>(colR0) || xR >= static_cast<float>(colR1 - 1)) continue;

            const int xr0 = static_cast<int>(xR);
            const float fx = xR - static_cast<float>(xr0);
            const Plane& pr0 = planesR[static_cast<size_t>(r) * cols + xr0];
            const Plane& pr1 = planesR[static_cast<size_t>(r) * cols + xr0 + 1];
            const float dR = (1.0f - fx) * pr0.d + fx * pr1.d;

            if (std::abs(pl.d - dR) <= kLrThresh) {
                dRow[c] = pl.d;
                vRow[c] = 255;
            }
        }
    }

    // 复用 OpenCV filterSpeckles 剔除孤立悬浮碎点（不破坏连续斜面与物体轮廓）
    constexpr int16_t kInvalidDisp16 = std::numeric_limits<int16_t>::min();
    cv::Mat disp16(rows, cols, CV_16SC1, cv::Scalar(kInvalidDisp16));
    for (int r = 0; r < rows; ++r) {
        const float* dRow = outDisp.ptr<float>(r);
        const uchar* vRow = outValidMask.ptr<uchar>(r);
        int16_t* qRow = disp16.ptr<int16_t>(r);
        for (int c = 0; c < cols; ++c) {
            if (vRow[c] != 0) {
                const float scaled = std::clamp(dRow[c] * 16.0f, -32700.0f, 32700.0f);
                qRow[c] = static_cast<int16_t>(std::lround(scaled));
            }
        }
    }
    cv::filterSpeckles(disp16, kInvalidDisp16, 100, 32);
    for (int r = 0; r < rows; ++r) {
        const int16_t* qRow = disp16.ptr<int16_t>(r);
        float* dRow = outDisp.ptr<float>(r);
        uchar* vRow = outValidMask.ptr<uchar>(r);
        for (int c = 0; c < cols; ++c) {
            if (qRow[c] == kInvalidDisp16) {
                vRow[c] = 0;
                dRow[c] = fMinDisp;
            }
        }
    }
}
