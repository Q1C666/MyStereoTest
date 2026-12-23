# MyStereoTest 新对话交接文档（HANDOFF）

> 给下一轮 AI 助手：开始前请先阅读根目录 `README.md`、`ARCHITECTURE.md` 和 `AGENTS.md`，并**务必遵守用户的协作节奏**：**当用户在提问、探讨或描述现象而没有明确下达执行指令时，不要直接改代码或执行写操作，先完整回答问题并列出接下来的具体计划，等用户确认后再动手。**

---

## 1. 仓库、分支与硬件现状
- **工作区路径**：`G:\Code\CPP\MyStereoTest`（解决方案 `MyStereoTest.slnx`，含 `StereoCore`、`MyStereoGui`、`MyStereoTest`）
- **GitHub 仓库**：`https://github.com/Q1C666/MyStereoTest.git`
- **分支结构**：
  - **`main`**：唯一主干，已合并全部历史与本轮成果（旧 `feat/calib-workflow`、`feat/patchmatch-stereo` 已清理）；后续开启大功能时再从 `main` 切新 `feat/*` 分支，**未经用户明确同意，不要主动将新功能分支合并回 `main`**。
- **开发主机硬件**：笔记本配备 **RTX 3060（6 GB 显存）**。
- **实机双目硬件**：两台海康机器人 **MV-CS200-10GC**（`5472×3648` 2000 万像素 GigE 彩色相机，左 `DA4278831`、右 `DA4278938`）
  - **当前物理姿态**：固定约 **`60.4°`** 内八字会聚支架、物理基线 **`14.92 cm`**；目标测量近距离小物件（20~30 cm，当前实拍多在 ~17 cm）；下一步硬件计划调小支架夹角至 `28°~35°`。
  - **主动光硬件**：已加装绿色 **规则网格激光模块**（DOE 衍射交叉网，中心带零级过曝亮斑）；后续计划换用非周期 **DOE 随机散斑片**。
  - **数据与缓存（均被 `.gitignore` 忽略，不入库）**：
    - `demo_data/{calib,test}/{left,right}/`：平行双目示例集（命令行回归默认基准）。
    - `data/{calib,test}/{left,right}/`：实拍目录，当前包含 4 对关键测试图：
      - `pair 0`（`cap_20261221_165415_633.png`）：无激光银行卡；
      - `pair 1`（`obj_20261223_130428_313.png`）：绿激光 + A4 纸底 + OPPO 耳机盒；
      - `pair 2`（`obj_20261223_130719_034.png`）：绿激光 + 平铺 A4 纸；
      - `pair 3`（`obj_20261223_131036_622.png`）：绿激光 + 揉皱的 A4 纸（斜坡变形对照样本）。
    - `out/calib_demo.yml` 与 `out/calib_data.yml`：按数据源隔离的默认标定档案。

---

## 2. 已合并至 `main` 的最新成果（`Release | x64` 0 错误 0 警告，11 项自检 PASS）

### A. 通用倾斜平面 PatchMatch Stereo 与混合模式（`StereoCore` + `MyStereoGui`）
1. **新增 [PatchMatchMatcher.{h,cpp}](StereoCore/PatchMatchMatcher.cpp)**（纯 C++20 + OpenCV `cv::parallel_for_` 多核并行，零额外依赖）：
   - 像素模型：局部中心化斜平面 $d(u, v) = d_0 + a(u - u_0) + b(v - v_0)$，带物理单调无自遮挡斜率约束，自适应任意斜面/曲面透视变形；
   - 两层粗到精金字塔 + 多尺度异色红黑棋盘格并行传播（粗层 `±1/3/9/21`、细层 `±1/3/9`）+ 视角传播严格斜率换算（$a_R = a_L / (1 - a_L)$）+ Z-buffer 左右对称粗搜种子；
   - 匹配代价统一采用局部归一化亮度 + 梯度截断组合（`0.45 / 0.55` 均衡权重）与预计算 LUT 自适应支持权重（ASW），最终执行严格亚像素 LR-Check（单目遮挡盲区诚实留空）+ `filterSpeckles` 去噪。
2. **三算法模式并列可选（`StereoAlgorithm::SGBM / PatchMatch / Hybrid`）**：
   - **`SGBM`**：速度快、`MODE_HH` + 可选 WLS 滤波，弱纹理与平行远景零回归；
   - **`PatchMatch`**：纯斜平面匹配，擅长大夹角斜面/曲面与物体保边；
   - **`Hybrid（混合：SGBM + PatchMatch）`**：全分辨率 SGBM（内置 `disp12=1`）全局打底 + PatchMatch 细层双源择优与 2 轮精修，兼得 SGBM 弱纹理/规则网格稳定性与 PatchMatch 斜面补洞精度，且无拼接缝。
3. **非对称紧致自动视差定窗（[StereoMatcher.cpp](StereoCore/StereoMatcher.cpp)）**：
   - 改为按 1/4 粗搜有效分布 `[dLow, dHigh]` 真实非对称区间居中定窗（替代原中位数对称倍增），解决小前景物体（如耳机盒 `pair 1`）搜索框被拉宽至正视差空气区的问题。
4. **激光有效区自适应高分补偿（[StereoPipeline.cpp](StereoCore/StereoPipeline.cpp)）**：
   - 开启「仅激光区」且有效激光区宽度 `< 0.42 * procWidth` 时，自动利用 2000 万像素原图温和提升缩放宽度（封顶 `1760 px`），将 60° 黑边挤压下的激光区从 `~476×496` 提升至 `~596×621`（面积 +58%），激光细线与点云细腻度明显跃升；黑边少或无激光场景自动不触发。
5. **桌面界面、审查修复与免 MVS 绿色打包**：
   - [MainWindow.cpp](MyStereoGui/MainWindow.cpp) 左侧栏新增「匹配算法」下拉切换（非 SGBM 模式自动置灰 WLS 勾选框），修复侧边栏展开底部状态条时分割线挤压缩略图以及「运行结果」卡片样式级联导致子 `QLabel` 套娃边框的问题；
   - 已落地代码审查 1–10 项修复（commit `afcd01a`：`computeDepthStats` 16~20 点越界、粗搜未归一化黑边过滤、窄激光带混合种子、悬停无效坐标偏移、`savePly` 空点保护、删图对错位保护、运行中锁定控件、PatchMatch 49 点源图栈缓存提速、相机弹窗重新打开刷新图对计数、并扩展至 **11 项自检**）；
   - **免 MVS 离线运行与绿色分享包**：[MyStereoGui.vcxproj](MyStereoGui/MyStereoGui.vcxproj) 接入 `delayimp.lib` + `/DELAYLOAD:MvCameraControl.dll`，配合 `isMvCameraRuntimeAvailable()` 实现未安装海康 MVS 的电脑也能直接双击离线测距与看 3D 点云（仅点「双目相机」时弹友好提示，后续装上 MVS 可直接连实体相机）；新增 [package_release.ps1](package_release.ps1) 一键生成 `dist/MyStereoGui/` 与 `dist/MyStereoGui.zip`（自动跑 `windeployqt` 并打包配置、实拍与示例数据、标定档案及 `使用说明.txt`，`/dist/` 已加入 `.gitignore`）。

### 最新回归基准（`Release | x64` 0 错误 0 警告，11 项自检 PASS）
| 测试样本 | SGBM（标准） | 混合（SGBM + PatchMatch） | 说明 |
| :--- | :--- | :--- | :--- |
| **`demo_data` pair 0** | **`76.6%`** (`3.01 m`, `1.41 s`) | `70.4%` (`3.00 m`, `7.37 s`) | 平行自然光 100% 零回归 |
| **`data` pair 1（耳机盒，激光区）** | `55.1%` (`0.15 m`, 中心 3D 恢复) | **`62.0%`** (`0.15 m`, `596×621`, ~23 万有效点) | 视差锁定 `[-496, -112)`，点云密度 +50% |
| **`data` pair 2（平纸，激光区）** | `99.9%` (`0.17 m`) | **`98.9%`** (`0.17 m`, `2.67 s`) | 中心 `(0.093, 0.003, 0.173) m` |
| **`data` pair 3（揉皱纸，激光区）** | `85.6%` (`0.17 m`, `1.43 s`) | **`99.1%`** (`0.17 m`, `3.43 s`, `599×629`) | 斜坡空洞几乎完全恢复 |
| **`data` pair 0（无激光银行卡）** | `46.9%` (`0.17 m`) | `38.5%` (`0.17 m`, `4.35 s`) | 纯色背景保持诚实留空 |

---

## 3. 阶段性结论与后续重点
- **传统匹配算法已基本逼近当前硬件天花板**：在 `60.4°` 固定大夹角 + 规则周期网格激光下，揉皱纸已达 `99.1%`、平纸 `98.9%`，耳机盒残留约 `35%` 空洞主要源于 60° 大夹角物理单目遮挡与光滑白壳反光，继续魔改传统匹配公式边际收益极低且易过拟合。
- **真正带来下一档质变的路线**：
  1. **硬件调整（首选）**：将支架夹角从 `60.4°` 调小至 **`28°~35°`** 并用哑光棋盘格重标定；把规则网格换成**非周期 DOE 随机散斑片**。
  2. **软件工程体验完善（按需推进）**：
     - 相机预览窗新增「一键拍照并计算深度」直连流水线；
     - 若未来允许引入深度学习，可基于本机 RTX 3060 接入 ONNX 双目模型（如 IGEV / RAFT-Stereo）进一步突破无激光强反光与纯弱纹理上限。

---

## 4. 踩过的坑与避坑清单
1. **粗搜 1/4 缩图勿叠大窗口 `filterSpeckles(40)`**：1/4 图上 40 像素等价原图 640 像素，会误删斜坡/弧面小碎块导致粗搜定窗严重跑偏。
2. **`smallL` 与 `smallR` 缩放调用签名必须完全一致**：同时使用 `cv::resize(..., cv::Size(), scale, scale, interp)`，混用 `dsize` 与 `scale` 会在 `INTER_AREA` 下引入微小亚像素相位差导致 `demo_data` 掉约 1% 有效率。
3. **无激光自然光下勿往 PatchMatch 代价里塞未归一化 raw RGB 绝对差**：左右相机曝光/白平衡差异会同时拉低精度并使耗时翻倍。
4. **Qt `QFrame` 卡片样式用 `.QFrame` 选择器**：因 `QLabel` 继承自 `QFrame`，直接写 `QFrame { border: ... }` 会级联给内部每个 `QLabel` 套上多余边框。
5. **相机帧率带宽红线**：两台 2000 万像素 GigE 相机共用单千兆网口时单帧 ~20 MB，`2.0 fps`（~80 MB/s）最稳，超过 ~2.5 fps 会触发丢包/丢帧并压缩最大曝光时间。
6. **PowerShell 5.1 打包脚本编码**：带中文的 `.ps1` 脚本（如 `package_release.ps1`）须保存为 **UTF-8 with BOM**，运行时用 `powershell -ExecutionPolicy Bypass -File .\package_release.ps1`；同时 `dist/` 为打包输出目录（不入库）。
7. **既有硬性约束**：`StereoCore` 零 Qt / 零 `<windows.h>` / 零相机 SDK；`StereoSGBM` 保持 `numDisparities < cols`；`Q_OBJECT` 头文件登记 `<QtMoc>`；链接遇 `LNK1104` 先请用户正常关闭运行中的 `MyStereoGui.exe`。
