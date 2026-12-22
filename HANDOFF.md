# MyStereoTest 新对话交接文档（HANDOFF）

> 给下一轮 AI 助手：开始前请先阅读根目录 `README.md`、`ARCHITECTURE.md` 和 `AGENTS.md`，并**务必遵守用户的协作节奏**：**当用户在提问、探讨或描述现象而没有明确下达执行指令时，不要直接改代码或执行写操作，先完整回答问题并列出接下来的具体计划，等用户确认后再动手。**

---

## 1. 仓库、分支与硬件现状
- **工作区路径**：`G:\Code\CPP\MyStereoTest`（解决方案 `MyStereoTest.slnx`，含 `StereoCore`、`MyStereoGui`、`MyStereoTest`）
- **GitHub 仓库**：`https://github.com/Q1C666/MyStereoTest.git`
- **当前分支**：`feat/calib-workflow`（从 `main` 切出；`main` 停在 `2b770c1`；**未经用户明确同意，不要将 `feat/calib-workflow` 合并回 `main`**）
- **开发主机硬件**：笔记本配备 **RTX 3060（6 GB 显存）**，具备运行轻量/主流深度学习立体匹配模型（CREStereo / IGEV-Stereo / RAFT-Stereo / FoundationStereo ViT-Small）的条件。
- **实机双目硬件**：两台海康机器人 **MV-CS200-10GC**（`5472×3648` 2000 万像素 GigE 彩色相机，左 `DA4278831`、右 `DA4278938`）
  - **当前物理姿态**：固定约 **`60.4°`** 内八字会聚支架、物理基线 **`14.92 cm`**；后续目标用于测量**近距离小物件（≤1 m，主要 20~30 cm）**，且**未来可能会调小支架夹角**（几何推荐 `28°~35°`，光轴交点落在 `25~30 cm`）。
  - **数据与缓存（均被 `.gitignore` 忽略，不入库）**：
    - `demo_data/{calib,test}/{left,right}/`：平行双目示例集（24 对 `6×4` / `60 mm` 标定图 + 12 对室内 3 m 测试图，命令行回归默认基准）。
    - `data/{calib,test}/{left,right}/`：实拍目录，含 11 对手机屏棋盘格标定图（`9×6` / `4.80 mm`）和 10 对实物图（含 `pair 1` 银行卡、`pair 9` OPPO 纯白耳机盒）。
    - `out/calib_demo.yml` 与 `out/calib_data.yml`：按数据源隔离的默认标定档案；每次点击「导出 out/」覆盖写入 `cloud.ply`、`depth.png`、`disparity.png`、`rectified_pair.png`。

---

## 2. 当前任务定位与核心结论
- **已完成阶段性验证（标定几何已洗清嫌疑）**：
  - 用国标银行卡（`85.60 mm × 53.98 mm`）实测导出点云，平面笔直无碗状弯曲，实测长度 **`84.2 mm`**（误差 ~`1.4 mm / 1.6%`），证明 **60° 标定、`Q` 矩阵、极线校正与 3D 重建几何精度已基本过关**。
- **当前主要方向**：聚焦**提升立体匹配在弱纹理/反光/大夹角小物件上的完整度与质量**（下一步重点评估深度学习立体匹配后端或调整支架夹角），同时保持代码对不同距离与夹角的通用性。

---

## 3. 本轮已完成内容（`Release | x64` 全量编译 0 错误 0 警告并回归通过）

### A. 点云质量与通用自适应算法（`StereoCore`）
1. **WLS 置信度过滤 + PLY 边缘深度跳变剔除**（已合入前序提交 `b207bd2`）
   - `StereoMatcher` 启用 WLS 时读取 `wlsFilter_->getConfidenceMap()`，剔除低于 `wlsConfidenceThresh`（默认 `128`，`0` 关闭）的遮挡盲区与弱纹理涂抹假平面。
   - `StereoVisualizer::savePly()` 增加 4 邻域相对深度跳变检测（`plyEdgeJumpPct` 默认 `2.0%`，按当前深度比例判定，兼顾近距小件与远景），剔除前背景交界拉丝飞点。
2. **全角度自适应 `minDisp` + 自动视差范围（`autoNumDisp`）**
   - `StereoMatcher` 将原先仅限 `>=10°` 的会聚粗搜升级为通用 `estimateDisparityWindow()`：无论平行还是任意会聚夹角，均在 `1/4` 缩图上宽范围粗搜，用 `Q` 矩阵做 `0.03~20 m` 物理过滤，再以 `10%~90%` 分位围绕中位数自动定 `[minDisp, numDisp]`（平行远景自动保持 `minDisp=0` 不裁背景，平行近距微距自动前移 `minDisp`，彻底消除未来支架调到 `<10°` 后拍 20~30 cm 物体变全黑的隐患）。
   - 对粗搜与正式 SGBM 均增加 `numDisparities < cols` 动态封顶保护。
3. **自动点云最大深度（`autoMaxCloudDepth`）**
   - `StereoVisualizer::computeAutoMaxCloudDepth()` 按当前帧有效深度 `98%` 分位 × `1.2` 自动截断远处飞点，在「导出 out/」、「打开点云」及内置 3D 预览中统一生效。
4. **VS 工程 UTF-8 源码编码修复**
   - `StereoCore.vcxproj` 与 `MyStereoTest.vcxproj` 补齐 `/source-charset:utf-8 /execution-charset:.936`，消除 VS IntelliSense 在无 BOM UTF-8 中文注释下的 135 条连锁假红线。

### B. 桌面工作台交互升级（`MyStereoGui`）
1. **内置 OpenGL 3D 点云标签页（`PointCloudWidget.{h,cpp}`）**
   - 借助 Qt 6 自带 `opengl;openglwidgets`（零新增第三方库）实现 GPU VBO 点云预览，采用类 CloudCompare 深蓝竖向渐变背景；支持左键旋转、右键/中键平移、滚轮缩放、双击复位、点大小 `1~8 px` 调节，已适配高 DPI。
   - 右侧主视图移除冗余的「视差图」标签页，精简为「**深度图**」与「**3D 点云**」两页；当前帧视差窗口 `[min, max)` 合并显示在左侧完成状态条。
   - 保留「打开点云」按钮（若当前帧未导出会先自动写出 `out/cloud.ply` 再调用系统默认程序如 CloudCompare 打开）。
2. **深度图鼠标悬停读 3D + 两点直线测距 + 5 倍像素放大镜（`ImageViewWidget` + `MainWindow`）**
   - 悬停深度图自动在光标旁弹出 `125×125` 圆角 5 倍清晰像素放大镜（正中带十字准星与单像素红框，近边缘自动避让）；
   - 左键点两点直接绘制测距线与标签（`<1 m` 显示 `mm`，`≥1 m` 显示 `m`），选第二点时带淡淡红白虚线参考线与状态条实时距离预览，右键清除。
3. **高级参数弹窗精简与联动置灰（`SettingsDialog`）**
   - 「自动视差范围」「自动色标」「自动点云最大深度」统一收进参数设置，勾选时对应手动输入框与标签自动置灰；「WLS 滤波」移至主栏「运行双目匹配」按钮右侧。
   - 去掉参数末尾冒号，隐藏长括号解释，在原带注释项旁保留 `13×13` 淡色圆形 `?` 徽标（重写 `enterEvent` 实现鼠标移入即时弹出说明）。

### 最新回归验证基准（`Release | x64` 0 错误 0 警告）
- `demo_data` pair 0（SGBM，自动 `[0, 208)`）：有效像素 `68.4%` | 深度中位数 `3.00 m` | 耗时 `0.35 s`。
- `demo_data` pair 0（WLS `conf>=128`，自动 `[0, 208)`）：有效像素 `54.3%` | 深度中位数 `3.00 m` | 耗时 `0.50 s`。
- `data` pair 1 银行卡（WLS `conf>=128`，自动 `[-448, -64)`）：有效像素 `31.4%` | 深度中位数 `0.17 m` | 耗时 `0.88 s`。
- `data` pair 9 耳机盒（WLS `conf>=128`，自动 `[-352, 32)`）：有效像素 `4.7%` | 深度中位数 `0.17 m` | 耗时 `0.98 s`。

---

## 4. 当前卡住的问题 / 已知局限
1. **传统 SGBM 在 60° 大夹角 + 纯白/光滑反光物件上仍有天然天花板**：
   - 如纯白耳机盒（`data pair 9`），裸 SGBM 仅能匹配 `18.5%`，开启 `wlsConfidenceThresh=128` 严格去假面后仅剩 `4.7%~7.5%`；调低置信度阈值（如 `0~32`）虽可补密但会重新引入 WLS 涂抹弯曲——本质上是传统 5×5 块匹配无法无中生有，需要在**深度学习立体匹配**或**硬件调整（减小夹角 / 散斑补光）**上治本。
2. **实物抓拍 PNG 体积较大**：
   - `5472×3648` 2000 万像素无损 PNG 单张约 `21~23 MB`（`demo_data` JPG 约 `5.7 MB`）；后续可按需把「拍摄实物图」改为 95 质量 JPG（标定图保持无损 PNG）。
3. **内置 3D 点云兼容性待实机验证**：
   - `PointCloudWidget` 当前使用 GLSL `#version 120` 兼容上下文（大多数 Windows 驱动直接支持），尚未在用户机器上人工启动目测；若遇黑屏需切换为 OpenGL 3.3 Core + VAO。

---

## 5. 踩过的坑与关键经验（下轮避坑必看）
1. **OpenCV `StereoSGBM` 必须满足 `numDisparities < image.cols`**：
   - `1400 px` 缩 1/4 后粗图宽仅 `350 px`，若 `cNum = 384 > 350`，OpenCV 内部无符号整数下溢会直接抛出 `Failed to allocate 18446744073709297913 bytes` 崩溃！必须按 `((cols - 32) / 16) * 16` 动态封顶。
2. **粗搜自动定窗不能用 `2%~98%` 分位**：
   - 弱纹理/白纸图尾部 2%~5% 存在极端误匹配野点，会直接把 `numDisp` 拉爆到上限并拖偏窗口中心；改用 **`10%~90%` 分位 + 以中位数 `dMid` 为中心**才稳健。
3. **平行双目远景切忌轻易抬高 `minDisp`**：
   - 当 `!isConvergent` 且 `dHigh` 未超 `safeMaxNum - 48` 时应固定 `minDisp = 0`，否则会裁掉远景墙面导致 `demo_data` 有效像素骤降。
4. **Qt/MSBuild 新增 `<QtModules>` 的一次延迟坑**：
   - 往 `MyStereoGui.vcxproj` 加 `opengl;openglwidgets` 后，首次 MSBuild 运行时 qmake 生成新的 `qtvars.props` 发生在评估之后，首次会报找不到 `QOpenGLBuffer`；**再编一次**即正常通过。
5. **Qt 6 `QOpenGLWidget::resizeGL(w, h)` 的高 DPI 陷阱**：
   - `resizeGL` 收到的是逻辑像素，Windows 125%/150% 缩放下 `glViewport` 必须乘以 `devicePixelRatioF()`，否则 3D 画面只挤在左下角。
6. **Qt `QToolTip` 默认悬停延迟问题**：
   - 普通 `QLabel::setToolTip` 在 Windows 下延迟较长易被误认为无响应；小问号 `HelpBadge` 通过重写 `enterEvent(QEnterEvent*)` 直接调用 `QToolTip::showText()` 实现移入即显。
7. **老坑备忘**：
   - 棋盘格检测维持“降采样经典 `FILTER_QUADS` 优先 → SB 兜底 → 左右方向对齐”；
   - `StereoCore.vcxproj` / `MyStereoTest.vcxproj` 保持 `/source-charset:utf-8 /execution-charset:.936`；
   - 链接报 `LNK1104` 是旧 `MyStereoGui.exe` 仍在运行，先关窗口再编译。

---

## 6. 下一步计划（按需选择，动手前先和用户确认）
1. **软件治本：接入深度学习立体匹配后端（重点候选，建议先验效果再接 C++）**
   - **第 1 步（低成本验货）**：用 Python + ONNX 拿 `data/test/` 里耳机盒（`pair 9`）与银行卡（`pair 1`）的校正图试跑 **CREStereo / IGEV-Stereo / FoundationStereo (ViT-Small)**（注意：必须先按 `estimateDisparityWindow` 估出的视差中心水平平移右图，把 60° 负视差挪进模型擅长的正视差区间，推理后再加回偏移）。
   - **第 2 步（正式集成，建议用 `/plan` 规划）**：确认效果满意后，在 `StereoCore` 集成 **ONNX Runtime + DirectML**（直接调用笔记本 RTX 3060 6G，免装 CUDA/cuDNN），在界面提供「SGBM / 深度学习」切换。
2. **硬件与实拍优化（等支架可调后）**
   - 将两相机总夹角从 `60°` 调至 **`28°~35°`**（光轴交于 `25~30 cm`），并用哑光硬质打印棋盘格重拍 15~20 对多姿态图重标定；
   - 若仍需稳定扫纯白光滑小件，可评估加装微型散斑纹理投射灯。
3. **小体量体验打磨（随时可做）**
   - 将「拍摄实物图」改为 95 质量 JPG 降低单张体积（22 MB → ~4 MB），标定图保持无损 PNG；
   - 相机预览窗增加「一键拍照并直接匹配」；
   - 视需要决定是否将稳定的 `feat/calib-workflow` 合并回 `main`（必须经用户明确同意）。
