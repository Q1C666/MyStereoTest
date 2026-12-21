# MyStereoTest 项目架构与扩展指南

本文档面向项目维护者及后续协作的 AI 助手，说明工程结构、数据流、构建验证方式，以及后续新增功能的标准扩展位置。

---

## 1. 工程结构（3 个 VS 工程）

```text
MyStereoTest/
├── MyStereoTest.slnx              # Visual Studio 解决方案入口（F5 启动 MyStereoGui）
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
│   ├── StereoCalibrator.{h,cpp}   # 单/双目标定、calib_*.yml 读写、立体校正
│   ├── StereoMatcher.{h,cpp}      # SGBM + 可选 WLS 滤波 + cv::reprojectImageTo3D
│   ├── StereoVisualizer.{h,cpp}   # applyColorMap 伪彩渲染、绿线拼接图、savePly
│   └── StereoPipeline.{h,cpp}     # 显式标定管理 + 纯内存匹配流水线 + 按需写盘导出
│
├── MyStereoGui/                   # Qt 6 桌面主软件（链接 StereoCore + 海康 MVS SDK）
│   ├── main.cpp
│   ├── MainWindow.{h,cpp}         # 数据源切换 + 双目标定/运行匹配 + 深度/视差主视图 + 底部摘要条
│   ├── CalibDialog.{h,cpp}        # 独立双目标定弹窗（目录选择、棋盘格毫米参数、后台标定与结果摘要）
│   ├── ImageViewWidget.{h,cpp}    # 自适应缩放图像控件（鼠标测距等交互扩展点）
│   ├── SettingsDialog.{h,cpp}     # 图形化参数设置弹窗（深度着色、点云与 WLS 参数）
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
   ├─ 1. ensureCalibrated()    ──► 优先命中内存缓存，其次 out/calib_cache.yml，否则重新标定
   ├─ 2. rectifyImagePair()    ──► 校验分辨率一致后执行 cv::remap
   ├─ 3. cv::resize()          ──► 按 cfg.procWidth 等比缩放，计算 scale
   ├─ 4. StereoMatcher::compute()
   │      ├─ SGBM (可选 ximgproc WLS 滤波)
   │      └─ cv::reprojectImageTo3D(Qscaled) ──► points3D (CV_32FC3) + depthMap (CV_32FC1)
   └─ 5. StereoVisualizer      ──► depthColorBgr / dispColorBgr（纯内存返回，不写硬盘）
```

- **Qt 界面**：标定与匹配严格分离——点击「双目标定」显式生成当前数据源的默认标定（`out/calib_data.yml` 或 `out/calib_demo.yml`），点击「运行双目匹配」只复用已加载的默认标定；点击「导出到 out/」时才写入 PNG 与 `cloud.ply`。
- **命令行工具**：默认面向 `demo_data/` 跑完 `testPairIndex` 并导出结果，支持 `--dataset data|demo`、`--wls`、`--no-wls`、`--recalib`、`--pair <N>`、`--save-config`、`--no-export`。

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

### 4.1 接入双目相机（已接入海康 MVS 双目实时预览，后续可扩展直接测距）
1. 当前已通过 `MyStereoGui/MvCameraManager.{h,cpp}` 封装海康 MVS SDK（枚举、按序列号连接、GigE 最佳包长、帧率限制、曝光/增益/白平衡控制），并在 `MyStereoGui/CameraPreviewDialog.{h,cpp}` 实现双目实时预览与无损 PNG 原图抓拍（保存到 `out/captures/{left,right}/`），同时保持 `StereoCore/` 纯 C++20 + OpenCV 零外部相机 SDK 依赖。
2. 后续如需在预览窗口直接触发「采集并计算深度」：通过 `leftChannel_.copyLatestRawBgr(frameL)` 和 `rightChannel_.copyLatestRawBgr(frameR)` 拿到 `(frameL, frameR)` 后直接送入 `pipeline_.processPair(frameL, frameR, cfg, "camera", out, err)` 即可。
   - 注意：`StereoCalibrator::rectifyImagePair` 会检查图像尺寸是否等于 `calib.imgSize`，使用相机分辨率计算深度前需先用对应分辨率拍标定图并重标定。

### 4.2 新增或替换立体匹配算法
1. 在 `StereoCore/AppConfig.h` 的 `MatcherParams` 中补充新算法选项（如算法枚举、新参数），并同步到 `AppConfig.cpp` 的 `loadFromFile` / `saveToFile`。
2. 在 `StereoCore/StereoMatcher.{h,cpp}` 中新增对应匹配分支或内部辅助方法，保持输入 `(smallL, smallR, calib, scale, params)` 和输出 `StereoResult` 结构不变。
3. 在 `MyStereoGui/MainWindow.{h,cpp}` 顶部工具栏补充对应控件即可，其余模块无需改动。

### 4.3 界面鼠标点击/框选测距
1. `MyStereoGui/ImageViewWidget.{h,cpp}` 已封装图像显示与缩放；在此重写 `mouseMoveEvent` / `mousePressEvent`，将控件坐标换算回 `sourcePixmap_` 原图像素坐标 `(row, col)` 并发出信号。
2. `MainWindow` 收到 `(row, col)` 后，直接从 `lastFrame_.stereo.points3D.at<cv::Vec3f>(row, col)` 读取 `(X, Y, Z)`，两点距离即 `cv::norm(ptA - ptB)`。

### 4.4 修改工程文件的注意事项
- **Qt MOC 规则**：`MyStereoGui/` 下任何带 `Q_OBJECT` 宏的头文件，在 `MyStereoGui.vcxproj` 中必须登记为 `<QtMoc Include="..." />`（不能用 `<ClInclude>`），否则链接会报找不到 `staticMetaObject`。
- **核心算法归属**：通用算法与数据结构一律放进 `StereoCore/`，只在 `StereoCore.vcxproj` 登记一次；不要再写 `<windows.h>` 或 `std::cout` 到 `StereoCore` 中。
