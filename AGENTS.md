---
description: MyStereoTest 项目的架构边界、海康 MVS SDK 集成、Qt/MSVC 避坑与构建回归规则
---

# MyStereoTest 开发规则

## 1. 模块边界与外部依赖
- **`StereoCore/`**：保持纯 C++20 + OpenCV，严禁引入 Qt、`<windows.h>` 或第三方相机 SDK，确保命令行回归工具 `MyStereoTest` 零硬件依赖。
- **海康 MVS SDK**：通过系统环境变量 `$(MVCAM_COMMON_RUNENV)\Includes` 与 `$(MVCAM_COMMON_RUNENV)\Libraries\win64\MvCameraControl.lib` 引用，**不要将 SDK 头文件或 DLL 复制进仓库**；运行时自动加载系统 `PATH` 中的 `MvCameraControl.dll`。
- **相机封装层**：当前放在 `MyStereoGui/MvCameraManager.{h,cpp}`，内部保持纯 C++（不引入 Qt 头文件），便于未来随时抽成独立 `StereoCamera` 静态库。

## 2. Qt 6 & MSVC 构建避坑
- `MyStereoGui/` 下任何带 `Q_OBJECT` 宏的头文件，必须在 `MyStereoGui.vcxproj` 中登记为 `<QtMoc Include="..." />`（不可用 `<ClInclude>`）。
- 工程在中文 Windows 下以 `/source-charset:utf-8 /execution-charset:.936` 编译：Qt 界面字面量统一用 `QStringLiteral(u"...")`，来自纯 C++ 模块的 `std::string` 中文消息统一用 `QString::fromLocal8Bit(...)` 转换。
- MSVC C++20 + OpenCV 4.14 下避免使用 `cv::Mat_<double>() << ...` 逗号初始化（会报 `C4996`），改用 `cv::Mat(cv::Matx34d(...))` / `cv::Matx44d(...)`。
- 链接 `MyStereoGui.exe` 若报 `LNK1104`，通常是旧版 GUI 窗口仍在运行占用文件，先关闭再编译。
- 在 `MyStereoGui.vcxproj` 新增 `<QtModules>`（如 `opengl;openglwidgets`）后，首次 MSBuild 运行可能因 `qtvars.props` 延迟生效而报缺头文件，**再编一次**即可通过；`QOpenGLWidget::resizeGL(w, h)` 在 Windows 高 DPI 下调用 `glViewport` 必须乘以 `devicePixelRatioF()`。

## 3. 双目 GigE 相机（MV-CS200-10GC）与标定/校正约束
- 两台 2000 万像素 GigE 相机共用千兆网口时，打开连接必须配置 `MV_CC_GetOptimalPacketSize`（`GevSCPSPacketSize`）、`MV_GrabStrategy_LatestImagesOnly` 与默认帧率上限（如 `2.0 fps`），并在后台线程先降采样再送入 Qt 界面。
- 关闭相机必须严格按顺序：`running_ = false` → `join` 取流线程 → `MV_CC_StopGrabbing` → `MV_CC_CloseDevice` → `MV_CC_DestroyHandle`。
- GigE 相机为独占连接，提醒用户在实机测试前先断开/关闭海康官方 MVS 客户端；不要改动 `out/captures/` 下用户已有历史抓拍图。
- 立体校正保持 `<10°` 平行与 `>=10°` 会聚自适应（包围盒重算 `P1/P2/Q`）双路径并保留 `Tx > 0` 左右绑反自动纠偏；立体匹配通过 `1/4` 缩图全角度宽范围粗搜（`10%~90%` 分位围绕中位数定窗，平行远景保持 `minDisp = 0`）自动确定 `[minDisp, numDisp]`，且无论粗图或原图，`StereoSGBM` 的 `numDisparities` 必须严格小于图像宽度（按 `((cols - 32)/16)*16` 动态封顶，防止 OpenCV 无符号下溢 OOM 崩溃）。
- 棋盘格检测必须保持“超 `1280 px` 先 `INTER_AREA` 降采样 → 经典 `findChessboardCorners(FILTER_QUADS)` 优先 → `findChessboardCornersSB` 兜底 → 原图自适应窗口 `cornerSubPix` + 双目左右方向对齐”的顺序（不要把 SB 放首位，否则易误检 `demo_data` 木格栅背景并在对称棋盘格上 180° 翻转）。

## 4. 构建与回归验证
- 改动代码后，在仓库根目录执行：
  1. `& "G:\Program Files\Microsoft Visual Studio\18\Community\MSBuild\Current\Bin\MSBuild.exe" MyStereoTest.slnx /p:Configuration=Release /p:Platform=x64 /m`（要求 0 错误）
  2. `.\x64\Release\MyStereoTest.exe --no-export`（默认面向 `demo_data/` 回归，验证平行双目零回归；可加 `--dataset data` 验证实拍数据）
