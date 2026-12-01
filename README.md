# MyStereoTest —— 双目立体视觉桌面软件基础框架

## 1. 项目背景与定位

- **项目起源**：本项目最初是一个面向 C++ 初学者、用来理解“相机标定 → 立体校正 → SGBM 立体匹配 → 深度与 3D 点云”基础流程的实验代码；精简的纯学习版本已另行保存在上一级文件夹 `../simple` 中。
- **当前定位**：本仓库不再作为纯语法学习代码，而是作为**后续长期功能迭代的桌面软件基础框架**，主要操作入口为 **Qt 桌面界面（`MyStereoGui`）**，并保留一个极简命令行工具（`MyStereoTest`）供自动回归测试使用。
- **核心设计原则**：
  1. **面向 AI 协作扩展**：模块边界清晰、数据流简单直白，方便后续直接让 AI 往里接入新功能（如双目相机、新匹配算法、交互测距）。
  2. **优先使用现成库**：能用 OpenCV（含 `ximgproc` 扩展模块）和 Qt 6 自带函数解决的逻辑，优先直接调用现成接口，减少手写底层循环。
  3. **简洁克制、便于回看**：不使用晦涩的抽象或过度封装，保持代码体积轻量、中文注释直观，日后随时想回头学习源码也能轻松看懂。

---

## 2. 当前进展与已有功能

目前已完成基础框架重构，整个解决方案分为 3 个 Visual Studio 工程：

| 工程 | 类型 | 职责说明 |
| :--- | :--- | :--- |
| **`StereoCore`** | 静态库（`.lib`） | 核心算法与纯内存流水线，与界面和系统弹窗完全解耦 |
| **`MyStereoGui`** | Qt 6 桌面程序（`.exe`） | 日常使用的图形工作台（主界面 + 按需功能弹窗） |
| **`MyStereoTest`** | 命令行工具（`.exe`） | 极简无界面测试入口，供改完代码后快速跑回归验证 |

### 已实现的核心能力
- **标定与内存缓存**：支持棋盘格单/双目标定与 `out/calib_cache.yml` 磁盘缓存；在单次软件运行期间，标定参数、立体校正映射表及匹配器实例均常驻内存复用，切换图片或微调参数可快速重算。
- **立体匹配与三维重建**：
  - 使用 OpenCV `StereoSGBM`（`MODE_SGBM_3WAY`）计算视差；
  - 支持一键开关 OpenCV `ximgproc` 自带的 **WLS 边缘引导滤波**（显著减少无纹理/遮挡区空洞与噪点）；
  - 使用 `cv::reprojectImageTo3D` 一步算出全图深度图与每像素 `(X, Y, Z)` 3D 坐标；
  - 使用 `cv::applyColorMap` 渲染伪彩图，支持按需导出标准 ASCII `.ply` 彩色点云。
- **极简 Qt 桌面界面（零滚动条）**：
  - **主界面**：顶部双行紧凑工具栏 + 中间占主导面积的「深度图 / 视差图」主视图 + 底部单行核心摘要（基线、有效像素占比、深度中位数、双目 RMS、分辨率、等效焦距、中心 3D、耗时）。
  - **自由选图**：支持切换 `data/test/` 测试图对，或点击「打开左右图…」自选电脑任意图片。
  - **按需弹窗**：将高频操作以外的信息收进独立非模态弹窗——**「参数设置」**（图形化修改并保存 `config.yml`）、**「标定详情」**（三列全览 `K1/D1`、`K2/D2`、`R/T`）、**「绿线校验」**（按需绘制水平绿线检查极线对齐）。
  - **安全后台执行**：匹配计算放在受控后台线程中执行，支持安全退出不闪退；「导出到 out/」为显式按需按钮，日常调参不反复写十几 MB 点云文件。

---

## 3. 开发环境与快速开始

### 环境依赖
- **IDE / 编译器**：Visual Studio（平台工具集 `v145`，C++20）
- **OpenCV 4**：通过 vcpkg 安装于 `G:\vcpkg\installed\x64-windows`（包含 `opencv_calib3d`、`opencv_ximgproc` 等扩展模块）
- **Qt 6**：`6.11.2_msvc2022_64`（`core`、`gui`、`widgets`）

### 启动桌面软件
1. 用 Visual Studio 打开根目录下的 `MyStereoTest.slnx`。
2. 将 **`MyStereoGui`** 设为启动项目，选择 **`Release | x64`**（或 `Debug | x64`），按 **F5** 运行即可。

### 命令行编译与回归测试（PowerShell）
```powershell
# 全量编译 3 个工程（Release | x64）
& "G:\Program Files\Microsoft Visual Studio\18\Community\MSBuild\Current\Bin\MSBuild.exe" MyStereoTest.slnx /p:Configuration=Release /p:Platform=x64 /m

# 运行默认 SGBM 回归测试（使用现有标定缓存并导出到 out/）
.\x64\Release\MyStereoTest.exe

# 运行 WLS 滤波回归测试（--no-export 可跳过写盘）
.\x64\Release\MyStereoTest.exe --wls --no-export
```

---

## 4. 目录与数据约定

```text
MyStereoTest/
├── MyStereoTest.slnx       # Visual Studio 解决方案
├── README.md               # 本文件：项目背景、现状与路线图
├── ARCHITECTURE.md         # 详细模块地图、数据流与 AI 扩展指南
├── config.yml              # 运行时配置文件（也可直接在 Qt“参数设置”中修改）
├── data/
│   ├── calib/left & right/ # 棋盘格标定图
│   └── test/left  & right/ # 实景测试图对
├── out/                    # 标定缓存 (calib_cache.yml)、导出图像与点云 (cloud.ply)
├── StereoCore/             # 核心静态库源码
├── MyStereoGui/            # Qt 6 桌面界面源码
└── MyStereoTest/           # 命令行回归工具源码 (main.cpp)
```

> 具体的代码模块划分、数据流与扩展接口说明，请直接查阅 [ARCHITECTURE.md](ARCHITECTURE.md)。

---

## 5. 后续功能路线图（Roadmap）

1. **近期下一步：接入双目相机**
   - 先实现双目摄像头画面预览与单帧抓拍送入 `StereoPipeline::processPair()` 测距（暂不急于做高帧率实时计算）。
   - 利用现有的「绿线校验」弹窗快速验证新架设双目相机的左右对齐情况与标定效果。
2. **中期功能升级**
   - **点云质量优化**：在 `StereoVisualizer::savePly()` 中增加深度跳变边缘剔除或 WLS 置信度过滤，消除物体边缘的俯视“拉丝飞点”。
   - **算法升级与对比**：在 `StereoMatcher` 中接入更强的传统或深度学习立体匹配方案，改善纯色墙面与远距离重建质量。
   - **界面交互测距**：扩展 `ImageViewWidget`，支持鼠标悬停实时查看像素 `(X, Y, Z)` 3D 坐标、点击两点计算真实空间距离。

---

## 6. 给后续 AI 协作的约定

开始基于本项目添加新功能前，请先阅读 [ARCHITECTURE.md](ARCHITECTURE.md)，并遵守以下约定：
- **核心与界面分离**：纯算法与硬件采图逻辑放进 `StereoCore/`，不要把 `<windows.h>` 弹窗或 Qt 代码混入 `StereoCore`；
- **注意工程注册**：在 `MyStereoGui/` 新增带 `Q_OBJECT` 的头文件时，必须在 `MyStereoGui.vcxproj` 中登记为 `<QtMoc>`；
- **优先级与风格**：优先使用 OpenCV / Qt 现成实现，保持代码结构简单清晰、中文注释简洁易懂；每次改动后用 MSBuild 编译 `Release|x64` 并运行 `MyStereoTest.exe` 验证核心管道未损坏。
