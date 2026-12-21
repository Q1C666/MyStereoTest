# MyStereoTest —— 双目立体视觉桌面软件基础框架

## 1. 项目背景与定位

- **项目起源**：本项目最初是一个面向 C++ 初学者、用来理解“相机标定 → 立体校正 → SGBM 立体匹配 → 深度与 3D 点云”基础流程的实验代码；精简的纯学习版本已另行保存在上一级文件夹 `../simple` 中。
- **当前定位**：本仓库不再作为纯语法学习代码，而是作为**后续长期功能迭代的桌面软件基础框架**，主要操作入口为 **Qt 桌面界面（`MyStereoGui`）**，并保留一个极简命令行工具（`MyStereoTest`）供自动回归测试使用。
- **硬件背景**：当前实机配套两台海康机器人 **MV-CS200-10GC**（2000 万像素 GigE 彩色工业相机），正在从离线图片测试平台逐步演进为可直连双目工业相机的视觉测距工作台。
- **核心设计原则**：
  1. **面向 AI 协作扩展**：模块边界清晰、数据流简单直白，方便后续直接让 AI 往里接入新功能（如双目相机、新匹配算法、交互测距）。
  2. **优先使用现成库**：能用 OpenCV（含 `ximgproc` 扩展模块）、Qt 6 和厂商官方 SDK 解决的逻辑，优先直接调用现成接口，减少手写底层循环。
  3. **简洁克制、便于回看**：不使用晦涩的抽象或过度封装，保持代码体积轻量、中文注释直观，日后随时想回头学习源码也能轻松看懂。

---

## 2. 当前进展与已有功能

整个解决方案分为 3 个 Visual Studio 工程：

| 工程 | 类型 | 职责说明 |
| :--- | :--- | :--- |
| **`StereoCore`** | 静态库（`.lib`） | 核心立体视觉算法与纯内存流水线，纯 C++20 + OpenCV，零界面/零相机 SDK 耦合 |
| **`MyStereoGui`** | Qt 6 桌面程序（`.exe`） | 日常使用的图形工作台（主界面 + 按需功能弹窗 + 海康 MVS 双目预览模块） |
| **`MyStereoTest`** | 命令行工具（`.exe`） | 极简无界面测试入口，供改完核心代码后快速跑回归验证 |

### 核心立体视觉流水线（已完备）
- **独立双目标定与默认档案**：标定与立体匹配已拆分为独立两步——点击主窗口「双目标定」弹出参数窗口（配置标定图目录、内角点列/行数与单格毫米边长）并生成当前数据源的默认标定档案（`data/` ↔ `out/calib_data.yml`、`demo_data/` ↔ `out/calib_demo.yml`），后续对不同物体匹配时直接复用默认标定。
- **立体匹配与三维重建**：
  - 使用 OpenCV `StereoSGBM`（`MODE_SGBM_3WAY`）计算视差；
  - 支持一键开关 OpenCV `ximgproc` 自带的 **WLS 边缘引导滤波**（减少无纹理/遮挡区空洞与噪点）；
  - 使用 `cv::reprojectImageTo3D` 一步算出全图深度图与每像素 `(X, Y, Z)` 3D 坐标；
  - 使用 `cv::applyColorMap` 渲染伪彩图，支持按需导出标准 ASCII `.ply` 彩色点云。
- **极简 Qt 桌面界面（零滚动条）**：
  - **主界面**：顶部双行紧凑工具栏（支持在 `实拍数据 (data)` 与 `示例集 (demo_data)` 间一键切换，实时展示标定状态）+ 中间占主导面积的「深度图 / 视差图」主视图 + 底部单行核心摘要。
  - **自由选图**：支持切换当前数据源 `test/` 图对，或点击「打开左右图…」自选电脑任意图片。
  - **按需弹窗**：将高频操作以外的信息收进独立弹窗——**「双目标定」**（独立填写标定板参数并生成默认标定）、**「参数设置」**（图形化修改深度着色/WLS 并保存 `config.yml`）、**「标定详情」**（三列全览 `K1/D1`、`K2/D2`、`R/T`）、**「绿线校验」**（按需绘制水平绿线检查极线对齐）、**「双目相机」**（MVS 实时预览与分类抓拍）。
  - **安全后台执行**：标定与匹配计算均放在受控后台线程中执行，支持安全退出不闪退；「导出到 out/」为显式按需按钮，日常调参不反复写十几 MB 点云文件。

### 海康 MVS 双目相机实时预览与分类采图
- **设备枚举与序列号持久化**：通过 `MvCameraManager` 枚举在线 GigE / USB3 相机，按序列号分别绑定左/右相机并写入 `config.yml`；支持单路预览调试，并防止左右选择同一台设备。
- **双路高分辨率流畅取流**：每路相机独立后台线程取流，打开时自动配置 GigE 最佳包长（`MV_CC_GetOptimalPacketSize`）与最新帧策略（`LatestImagesOnly`），取流后先降采样再送入界面，保证两台 2000 万像素相机预览不卡顿。
- **常用参数实时调节**：支持「同步左右 / 仅左相机 / 仅右相机」切换调节——**帧率上限**（默认 `2.0 fps`，防止单千兆网口双路并发丢包）、**自动/手动曝光**、**自动/手动增益**、**一键白平衡**。
- **实时状态监测**：左右画面底部各自实时显示分辨率、实测 FPS、累计帧数、丢包数及 GigE 丢帧数。
- **标定图 / 实物图分类抓拍**：支持在预览窗切换「拍摄标定图」或「拍摄实物图」，在后台线程将全分辨率无损 PNG 分别写入 `data/calib/{left,right}/calib_*.png` 与 `data/test/{left,right}/obj_*.png`，并实时统计目标目录已有图对数。

---

## 3. 开发环境、构建与使用说明

### 环境依赖
- **IDE / 编译器**：Visual Studio（平台工具集 `v145`，C++20）
- **OpenCV 4**：通过 vcpkg 安装于 `G:\vcpkg\installed\x64-windows`（包含 `opencv_calib3d`、`opencv_ximgproc` 等扩展模块）
- **Qt 6**：`6.11.2_msvc2022_64`（`core`、`gui`、`widgets`）
- **海康 MVS SDK / Runtime**：通过系统环境变量 `$(MVCAM_COMMON_RUNENV)` 引用头文件与 `MvCameraControl.lib`（仓库内不复制海康 SDK 文件）；运行时从系统 `PATH` 自动加载 `MvCameraControl.dll`

### 启动桌面软件与相机实测
1. 用 Visual Studio 打开根目录下的 `MyStereoTest.slnx`。
2. 将 **`MyStereoGui`** 设为启动项目，选择 **`Release | x64`**（或 `Debug | x64`），按 **F5** 运行。
3. **使用「双目相机」预览前的注意事项**：GigE 工业相机同一时间只能被一个程序独占连接，开启预览前请先在海康官方 **MVS 客户端**中断开设备或关闭 MVS。

### 命令行编译与回归测试（PowerShell）
```powershell
# 全量编译 3 个工程（Release | x64）
& "G:\Program Files\Microsoft Visual Studio\18\Community\MSBuild\Current\Bin\MSBuild.exe" MyStereoTest.slnx /p:Configuration=Release /p:Platform=x64 /m

# 运行默认 SGBM 回归测试（使用现有标定缓存并导出到 out/）
.\x64\Release\MyStereoTest.exe

# 运行 WLS 滤波回归测试（--no-export 可跳过写盘）
.\x64\Release\MyStereoTest.exe --wls --no-export
```

### Git 分支管理约定
- **`main`**：保留稳定可运行的主线基线（离线标定与立体匹配工作台）。
- **`feat/*`**：新功能先在独立分支开发与验证（当前 MVS 相机预览功能位于 `feat/mvs-preview` 分支），验证稳定后再合并回 `main`。
- **`.gitignore`**：自动忽略 `.vs/`、编译输出目录（`x64/`、`*.exe`/`*.pdb` 等）、`/out/` 与 `/data/` 大体积图片，只跟踪源码、工程配置与文档。

---

## 4. 目录与数据约定

```text
MyStereoTest/
├── MyStereoTest.slnx              # Visual Studio 解决方案
├── .gitignore                     # 忽略缓存、编译产物、data/、demo_data/ 与 out/
├── README.md                      # 本文件：项目背景、进展与路线图
├── ARCHITECTURE.md                # 详细模块地图、数据流与 AI 扩展指南
├── config.yml                     # 运行时配置文件（含数据源、匹配参数与相机序列号）
├── data/                          # 实拍双目相机图片目录
│   ├── calib/left & right/        # 实拍棋盘格标定图（calib_*.png）
│   └── test/left  & right/        # 实拍实物测距图对（obj_*.png）
├── demo_data/                     # 现成示例数据集（供算法测试与命令行回归）
│   ├── calib/left & right/        # 示例棋盘格标定图
│   └── test/left  & right/        # 示例实景测试图对
├── out/
│   ├── calib_data.yml             # 实拍数据默认标定档案
│   ├── calib_demo.yml             # 示例集默认标定档案
│   └── ...                        # 导出的深度图 / 视差图 / cloud.ply 点云
├── StereoCore/                    # 核心静态库源码（纯 C++20 + OpenCV）
├── MyStereoGui/                   # Qt 6 桌面界面与 MVS 相机封装源码
│   ├── CalibDialog.{h,cpp}        # 独立双目标定参数弹窗与后台标定执行
│   ├── MvCameraManager.{h,cpp}    # 海康 MVS 设备枚举、取流与调参封装
│   └── CameraPreviewDialog.{h,cpp}# 双目相机实时预览与标定/实物分类抓拍弹窗
└── MyStereoTest/                  # 命令行回归工具源码 (main.cpp)
```

> 具体的代码模块划分、数据流与扩展接口说明，请直接查阅 [ARCHITECTURE.md](ARCHITECTURE.md)。

---

## 5. 后续功能路线图（Roadmap）

### 已完成里程碑
- [x] 基础框架重构：完成 `StereoCore` + `MyStereoGui` + `MyStereoTest` 三工程解耦与纯内存流水线。
- [x] Git & GitHub 版本控制：完成 `.gitignore` 配置、基线存档及功能分支托管。
- [x] 海康 MVS 双目实时预览（`feat/mvs-preview`）：完成设备绑定、帧率限制、曝光/增益/白平衡控制与无损原图抓拍。

### 近期计划
- [ ] **标定采图工作流**：在预览窗口增加实时棋盘格角点检测提示与“一键采集标定图”，直接存入 `data/calib/{left,right}/` 并联动重标定。
- [ ] **预览与测距直连**：在预览窗口增加“一键拍照并计算深度”，将当前左右原图直接送入 `StereoPipeline::processPair()` 出深度图与点云。
- [ ] **按需扩展相机高级控制**：视实际现场需求补充 `.mfs` / `UserSet` 参数导入、2×2 Binning 切换（提升预览帧率与匹配速度）、软/硬件触发同步模式。
- [ ] **离线环境兼容打包**：配置 `/DELAYLOAD:MvCameraControl.dll` 延迟加载，使未安装 MVS 的电脑也能正常打开软件运行离线图片测距。

### 中期计划
- [ ] **点云质量优化**：在 `StereoVisualizer::savePly()` 中增加深度跳变边缘剔除或 WLS 置信度过滤，消除物体边缘的俯视“拉丝飞点”。
- [ ] **算法升级与对比**：在 `StereoMatcher` 中接入更强的传统或深度学习立体匹配方案，改善纯色墙面与远距离重建质量。
- [ ] **界面交互测距**：扩展 `ImageViewWidget`，支持鼠标悬停实时查看像素 `(X, Y, Z)` 3D 坐标、点击两点计算真实空间距离。

---

## 6. 给后续 AI 协作的约定

开始基于本项目添加新功能前，请先阅读 [ARCHITECTURE.md](ARCHITECTURE.md)，并遵守以下约定：
- **核心与界面/硬件分离**：纯立体视觉算法与核心数据结构放进 `StereoCore/`，不要把 Qt 代码、`<windows.h>` 弹窗或第三方相机 SDK 混入 `StereoCore`；海康 MVS 接口统一封装在 `MyStereoGui/MvCameraManager.{h,cpp}`。
- **注意工程注册**：在 `MyStereoGui/` 新增带 `Q_OBJECT` 的头文件时，必须在 `MyStereoGui.vcxproj` 中登记为 `<QtMoc>`。
- **优先级与验证**：优先使用 OpenCV / Qt / MVS SDK 现成实现，保持代码结构简单清晰、中文注释简洁易懂；每次改动后用 MSBuild 编译 `Release|x64` 并运行 `MyStereoTest.exe` 验证核心管道未损坏。
