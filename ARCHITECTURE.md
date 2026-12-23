# MyStereoTest 项目架构与扩展指南

本文档面向项目维护者及后续协作的 AI 助手，说明工程结构、数据流、构建验证方式，以及后续新增功能的标准扩展位置。

---

## 1. 工程结构（3 个 VS 工程）

```text
MyStereoTest/
├── MyStereoTest.slnx              # Visual Studio 解决方案入口（F5 启动 MyStereoGui）
├── package_release.ps1            # 一键打包绿色免安装分享版（输出至 dist/，含 windeployqt 与数据）
├── ARCHITECTURE.md                # 本说明书
├── config.yml                     # 运行时配置（可选；缺失时自动使用代码默认值）
├── data/                          # 实拍双目图片（相机预览窗直接写入）
│   ├── calib/left & right/        # 实拍棋盘格标定图
│   └── test/left  & right/        # 实拍实物图对
├── demo_data/                     # 外来示例数据集（算法测试与命令行回归默认）
│   ├── calib/left & right/
│   └── test/left  & right/
├── out/                           # calib_data.yml / calib_demo.yml、导出图片与 .ply 点云
│
├── StereoCore/                    # 核心算法静态库（纯 C++20 + OpenCV，无界面/系统弹窗耦合）
│   ├── AppConfig.{h,cpp}          # 参数结构体 + config.yml 读写 + 数据源路径与图片扫描工具
│   ├── StereoCalibrator.{h,cpp}   # 单/双目标定、calib_*.yml 读写、平行/会聚自适应立体校正
│   ├── PatchMatchMatcher.{h,cpp}  # 通用两层粗到精倾斜平面立体匹配（OpenCV 多核并行 + LR-Check）
│   ├── StereoMatcher.{h,cpp}      # 绿激光 ROI + 非对称粗搜定窗 + SGBM/PatchMatch/混合 + 针孔修补 + 3D 重建
│   ├── StereoVisualizer.{h,cpp}   # 自适应色标/最大深度、applyColorMap、绿线图、边缘跳变过滤 savePly
│   └── StereoPipeline.{h,cpp}     # 显式标定管理 + 激光有效区高分补偿 + 纯内存流水线 + 按需写盘导出
│
├── MyStereoGui/                   # Qt 6 桌面主软件（core/gui/widgets/opengl/openglwidgets + 海康 MVS SDK）
│   ├── main.cpp                   # 应用入口与浅色主题样式表
│   ├── MainWindow.{h,cpp}         # 左侧控制栏 + 右侧「深度图 / 3D 点云」双页视图 + 外部点云拉起
│   ├── CalibDialog.{h,cpp}        # 独立双目标定弹窗（目录选择、棋盘格毫米参数、后台标定与角点示例图）
│   ├── ImageViewWidget.{h,cpp}    # 高 DPI 自适应图像控件（5 倍像素放大镜、悬停 3D 与两点测距叠加绘制）
│   ├── PointCloudWidget.{h,cpp}   # Qt OpenGL 3D 点云预览控件（类 CloudCompare 渐变背景，旋转/平移/缩放）
│   ├── SettingsDialog.{h,cpp}     # 图形化参数设置弹窗（三项自动开关联动置灰、即时 `?` 提示与 WLS/点云参数）
│   ├── CalibInfoDialog.{h,cpp}    # 按需打开的标定详情弹窗（K1/D1/K2/D2/R/T）
│   ├── ImagePreviewDialog.{h,cpp} # 按需打开的图像校验弹窗（立体校正绿线图）
│   ├── MvCameraManager.{h,cpp}    # 海康 MVS SDK 设备枚举、双通道取流与调参封装
│   └── CameraPreviewDialog.{h,cpp}# 双目相机实时预览与标定图/实物图分类抓拍弹窗
│
└── MyStereoTest/                  # 极简命令行回归工具（链接 StereoCore）
    └── main.cpp                   # 无界面跑完一次流程并输出指标，供改完代码后自动验证
```

---

## 2. 核心数据流

```text
AppConfig (默认值 / config.yml)
   │
   ▼
StereoPipeline::processPair(rawL, rawR, cfg, pairName, out)
   ├─ 1. loadCalibration()     ──► 优先命中内存缓存，其次 out/calib_data.yml 或 calib_demo.yml
   ├─ 2. rectifyImagePair()    ──► 校验分辨率一致（含 Tx>0 自动对调），执行 cv::remap
   ├─ 3. cv::resize()          ──► 按 cfg.procWidth 等比缩放（命中窄激光 ROI 时自动高分补偿至 <=1760 px）
   ├─ 4. StereoMatcher::compute()
   │      ├─ 自动绿激光 ROI（可选）+ 局部对比度归一化 + 1/4 非对称紧致粗搜定窗
   │      ├─ SGBM（可选 WLS）/ PatchMatch（倾斜平面）/ 混合（SGBM 打底 + PatchMatch 精修）
   │      └─ 保边针孔修补 + cv::reprojectImageTo3D(Qscaled) ──► points3D (CV_32FC3) + depthMap (CV_32FC1)
   └─ 5. StereoVisualizer      ──► depthColorBgr（自动/手动色标，激光区自动裁切）与 dispColorBgr（纯内存返回）
```

- **Qt 界面**：标定与匹配严格分离——点击「双目标定」显式生成当前数据源的默认标定（`out/calib_data.yml` 或 `out/calib_demo.yml`），点击「运行双目匹配」只复用已加载的默认标定；点击「导出到 out/」时才写入 PNG 与 `cloud.ply`。
- **命令行工具**：默认面向 `demo_data/` 跑完 11 项自检与 `testPairIndex` 回归，支持 `--dataset data|demo`、`--sgbm`、`--patchmatch`、`--hybrid`、`--wls`、`--no-wls`、`--laser-roi`、`--no-laser-roi`、`--recalib`、`--pair <N>`、`--save-config`、`--no-export`。

---

## 3. 编译与自动化验证命令

在仓库根目录执行（`Release|x64`）：

```powershell
# 1. 全量编译（StereoCore + MyStereoTest + MyStereoGui）
& "G:\Program Files\Microsoft Visual Studio\18\Community\MSBuild\Current\Bin\MSBuild.exe" MyStereoTest.slnx /p:Configuration=Release /p:Platform=x64 /m

# 2. 命令行回归测试（默认 SGBM）
.\x64\Release\MyStereoTest.exe

# 3. 命令行回归测试（启用 WLS 滤波）
.\x64\Release\MyStereoTest.exe --wls
```

---

## 4. 常见新功能扩展清单（给未来 AI 参考）

### 4.1 接入双目相机（已接入海康 MVS 双目实时预览与分类抓拍，后续可扩展直接测距）
1. 当前已通过 `MyStereoGui/MvCameraManager.{h,cpp}` 封装海康 MVS SDK（枚举、按序列号连接、GigE 最佳包长、帧率限制、曝光/增益/白平衡控制），并在 `MyStereoGui/CameraPreviewDialog.{h,cpp}` 实现双目实时预览与无损 PNG 原图分类抓拍（标定图写入 `data/calib/{left,right}/calib_*.png`，实物图写入 `data/test/{left,right}/obj_*.png`），同时保持 `StereoCore/` 纯 C++20 + OpenCV 零外部相机 SDK 依赖。
2. 后续如需在预览窗口直接触发「采集并计算深度」：通过 `leftChannel_.copyLatestRawBgr(frameL)` 和 `rightChannel_.copyLatestRawBgr(frameR)` 拿到 `(frameL, frameR)` 后直接送入 `pipeline_.processPair(frameL, frameR, cfg, "camera", out, err)` 即可。
   - 注意：`StereoCalibrator::rectifyImagePair` 会检查图像尺寸是否等于 `calib.imgSize`，使用相机分辨率计算深度前需先用对应分辨率拍标定图并重标定。

### 4.2 新增或替换立体匹配算法
1. 在 `StereoCore/AppConfig.h` 的 `MatcherParams` 中补充新算法选项（如算法枚举、新参数），并同步到 `AppConfig.cpp` 的 `loadFromFile` / `saveToFile`。
2. 在 `StereoCore/StereoMatcher.{h,cpp}` 中新增对应匹配分支或内部辅助方法，保持输入 `(smallL, smallR, calib, scale, params)` 和输出 `StereoResult` 结构不变。
3. 在 `MyStereoGui/MainWindow.{h,cpp}` 顶部工具栏补充对应控件即可，其余模块无需改动。

### 4.3 界面鼠标悬停读 3D 与两点测距（已实现，可在此继续扩展框选/多段测距）
1. `MyStereoGui/ImageViewWidget.{h,cpp}` 已实现像素级坐标映射、5 倍清晰像素放大镜、悬停与点击信号（`pixelHovered` / `pixelClicked`）以及两点连线与虚线预览绘制。
2. `MainWindow` 收到像素坐标后直接读取 `lastFrame_.stereo.points3D.at<cv::Vec3f>(y, x)` 计算真实空间距离（`<1 m` 显示 `mm`，`≥1 m` 显示 `m`）。
3. `MyStereoGui/PointCloudWidget.{h,cpp}` 基于 `QOpenGLWidget` 直接渲染内存点云，后续如需扩展 3D 坐标轴或视角预设可在此追加。

### 4.4 修改工程文件的注意事项
- **Qt MOC 规则**：`MyStereoGui/` 下任何带 `Q_OBJECT` 宏的头文件，在 `MyStereoGui.vcxproj` 中必须登记为 `<QtMoc Include="..." />`（不能用 `<ClInclude>`），否则链接会报找不到 `staticMetaObject`。
- **核心算法归属**：通用算法与数据结构一律放进 `StereoCore/`，只在 `StereoCore.vcxproj` 登记一次；不要再写 `<windows.h>` 或 `std::cout` 到 `StereoCore` 中。
