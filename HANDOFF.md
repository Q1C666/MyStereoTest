# MyStereoTest 新对话交接文档（HANDOFF）

> 给下一轮 AI 助手：开始前请先阅读根目录 `README.md`、`ARCHITECTURE.md` 和 `AGENTS.md`，并**务必遵守用户的协作节奏**：**当用户在提问、探讨或描述现象而没有明确下达执行指令时，不要直接改代码或执行写操作，先完整回答问题并列出接下来的具体计划，等用户确认后再动手。**

---

## 1. 仓库、分支与硬件现状
- **工作区路径**：`G:\Code\CPP\MyStereoTest`（解决方案 `MyStereoTest.slnx`，含 `StereoCore`、`MyStereoGui`、`MyStereoTest`）
- **GitHub 仓库**：`https://github.com/Q1C666/MyStereoTest.git`
- **分支结构**：
  - `main`：停在 `2b770c1`（**未经用户明确同意，不要主动合并回 `main`**）；
  - `feat/calib-workflow`：已完成全部标定、交互、激光 ROI 与 SGBM 调优的稳定存档基线；
  - `feat/patchmatch-stereo`：基于最新稳定存档切出的新开发分支，用于下一阶段实现 **PatchMatch Stereo（倾斜平面匹配）**。
- **开发主机硬件**：笔记本配备 **RTX 3060（6 GB 显存）**。
- **实机双目硬件**：两台海康机器人 **MV-CS200-10GC**（`5472×3648` 2000 万像素 GigE 彩色相机，左 `DA4278831`、右 `DA4278938`）
  - **当前物理姿态**：固定约 **`60.4°`** 内八字会聚支架、物理基线 **`14.92 cm`**；目标测量近距离小物件（20~30 cm，当前实拍多在 ~17 cm）；未来计划调小支架夹角至 `28°~35°`。
  - **新增主动光硬件**：已加装绿色 **规则网格激光模块**（DOE 衍射交叉网，中心带零级过曝亮斑）。
  - **数据与缓存（均被 `.gitignore` 忽略，不入库）**：
    - `demo_data/{calib,test}/{left,right}/`：平行双目示例集（命令行回归默认基准）。
    - `data/{calib,test}/{left,right}/`：实拍目录，当前包含 5 对关键测试图：
      - `pair 0`（`cap_20261221_165415_633.png`）：无激光银行卡；
      - `pair 1`（`obj_20261223_130428_313.png`）：绿激光 + A4 纸底 + OPPO 耳机盒；
      - `pair 2/3`（`obj_20261223_130653_851.png` / `130719_034.png`）：绿激光 + 平铺 A4 纸；
      - `pair 4`（`obj_20261223_131036_622.png`）：绿激光 + 揉皱的 A4 纸（最佳“斜坡变形”对照测试样本）。
    - `out/calib_demo.yml` 与 `out/calib_data.yml`：按数据源隔离的默认标定档案。

---

## 2. 本轮已完成并存档的内容（`Release | x64` 0 错误 0 警告，6 项自检全部 PASS）

### A. 自动绿色激光区检测与深度图裁切（`StereoCore` + `MyStereoGui`）
1. **`StereoMatcher::detectGreenLaserRoi()`**：
   - 基于绿通道超额 `G - max(R, B)` + Otsu 自适应阈值（夹紧 `[22, 75]`）+ 闭运算 + 主连通块凸包外扩，自动贴合斜四边形激光区；画面无明显绿激光（如 `demo_data`）时安全回退全图。
   - 命中时仅按极线行带 `[y0, y1]` 送入粗搜/SGBM/WLS 提速、粗搜只采样激光区、区外背景置零、有效像素占比以激光区为分母；`StereoPipeline` 直接将 `depthColorBgr` 裁切放大到 `roiRect`，`MainWindow` 悬停读 3D 与两点测距自动加 `roiRect.tl()` 偏移保持零错位。
2. **主界面一键勾选与删除图对（`MainWindow`）**：
   - 左侧栏新增「**仅激光区**」一键勾选（持久化至 `config.yml` 的 `autoLaserRoi`）；
   - 「测试图对」数字框右侧新增「**删除**」按钮：弹窗列出左右文件名、默认选「否」，确认后用 `QFile::moveToTrash()` 成对移入 Windows 回收站并同步刷新序号、缩略图与状态。

### B. 传统 SGBM 匹配质量深度调优（[StereoMatcher.cpp](StereoCore/StereoMatcher.cpp)）
1. **局部零均值方差归一化（`normalizeLocalContrast`）**：匹配前对行带灰度做 `(I - localMean) / (localStd + 12)`，显著削弱 60° 左右反光差异与明暗不均，消除 `pair 1` 耳机盒满屏错格碎点；会聚黑边掩码仍保留在未归一化原始灰度上判断。
2. **SGBM 升级为 `P2 = 48 * bs²` + 8 方向 `MODE_HH`**（粗搜仍保留 `MODE_SGBM_3WAY`）：更稳地锁住周期网格并改善斜向折痕连续性。
3. **WLS 激光引导图平滑**：命中「仅激光区」且开启 WLS 时，对送入 WLS 的彩色引导图先做 `GaussianBlur(sigma=3.0)` 抹掉高频绿网格线、保留物体大轮廓，避免 WLS 把激光线误判成几何边界。
4. **保边小针孔修补（`StereoMatcher::fillSmallPinholes`）**：仅对缝宽 `<= 5 px` 且两侧有效视差差 `<= 2.5 px` 的连续表面微小针孔做单遍读写分离线性插值，不跨深度断层、不扩散大洞。

### 最新回归基准（`Release | x64` 0 错误 0 警告）
- **`demo_data` pair 0**：SGBM **`76.6%`** (`3.01 m`, `1.46 s`) | WLS **`68.8%`** (`3.03 m`, `2.35 s`)，6 项自检 `PASS`（含激光 ROI 与针孔修补单测）。
- **`data` pair 1（耳机盒，激光区）**：SGBM **`50.0%`**（最初基线 `34.4%`，`0.15 m`）| WLS **`33.1%`**（原 `27.1%`）。
- **`data` pair 3（平纸，激光区）**：SGBM **`99.9%`**（最初基线 `89.9%`，`0.17 m`）。
- **`data` pair 4（揉皱纸，激光区）**：SGBM **`76.5%`**（最初基线 `54.3%`，`0.17 m`）| WLS **`62.9%`**（原 `52.0%`，中心 3D 恢复有效）。

---

## 3. 核心诊断结论与当前瓶颈（下一阶段为什么做 PatchMatch Stereo）
- 通过对揉皱纸（`pair 4`）孔洞逐项关闭 SGBM 过滤条件的对照排查，证实：
  - **超过一半的残留大孔洞（`17.3%`）来自 60° 大夹角 + 17 cm 近距下的“斜坡透视压缩撞车”（Foreshortening）**：左图 10 px 宽的斜面在右图压缩成 6 px，OpenCV `StereoSGBM` 的前端平行平块假设 + 底层一对一唯一映射检测会强制判无效（即便关闭 `disp12`/`uniqueness`/`speckle` 仍为无效）。
  - OpenCV 原生 `StereoSGBM` 在当前硬件下已接近上限；而 **PatchMatch Stereo（倾斜平面匹配）** 是纯传统通用几何算法，为每个像素估计连续倾斜平面 $d(u, v) = a u + b v + c$，让匹配窗口随真实表面坡度自动变形，从根上突破大夹角斜面/曲面瓶颈。

---

## 4. 踩过的坑与关键经验（下轮避坑必看）
1. **调参已验证的坑（勿重复踩）**：粗搜定窗改 `2%~98%` 会拉偏 `pair 1` 视差窗导致崩盘（保持 `10%~90%`）；降低 `P2`（`32→16`）或降低 `procWidth`（`1400→1000`）在规则网格下全面倒退。
2. **局部归一化后切忌拿归一化灰度判会聚黑边**：黑边 `0` 归一化后会变成 `128`，必须保留 `rawGrayL` 来构造会聚 `insideLeft` 与粗搜黑边掩码。
3. **`MODE_HH` 内存边界**：`1400×933×384` 全图代价体约占 `~1 GB` 临时内存，不要同时把 `procWidth` 拉得过高。
4. **旧坑备忘**：
   - `StereoSGBM` 必须满足 `numDisparities < image.cols`；
   - `MyStereoGui` 带 `Q_OBJECT` 头文件必须登记 `<QtMoc>`；
   - 链接报 `LNK1104` 是旧 `MyStereoGui.exe` 仍在运行，不要强杀正连着海康 GigE 相机的进程，先让用户正常关闭窗口再编译；
   - `StereoCore` 保持纯 C++20 + OpenCV，零 Qt / 零 `<windows.h>` / 零相机 SDK。

---

## 5. 下一步计划（在 `feat/patchmatch-stereo` 分支推进，动手前先和用户确认设计）
1. **将 PatchMatch Stereo 作为独立匹配后端接入 `StereoCore`**：
   - 在 `MatcherParams` 增加通用匹配算法枚举（如 `SGBM` / `PatchMatch`，保留 SGBM 零回归）；
   - 新建 `StereoCore/PatchMatchMatcher.{h,cpp}`（纯 C++20 + OpenCV，OpenMP 多核并行，保持精简清晰）：
     - 像素模型：连续倾斜平面 $(a, b, c)$ 对应 $d(u, v) = a u + b v + c$，支持任意负视差范围 `[minDisp, minDisp + numDisp)`（直接复用 `estimateDisparityWindow` 粗搜结果或 SGBM 初始视差做种子引导，抑制周期网格错格！）；
     - 匹配代价：局部归一化灰度 / 颜色 + 梯度（支持自适应权重窗口，且窗口内每个点按斜平面双线性采样右图）；
     - 3 轮红黑/扫描线空间传播 + 视角传播 + 逐轮衰减的平面随机微调 + 左右一致性检验 + 已有保边针孔修补；
     - 在激光 ROI 命中时同样只在 `rowBand` / `laserMask` 内计算，大幅提速。
   - 在 `MyStereoGui` 主界面提供算法下拉/切换，方便一键对比 **SGBM vs PatchMatch Stereo** 在 `pair 1`（耳机盒）、`pair 4`（揉纸）和 `demo_data` 上的点云质量与耗时；
   - 在 `MyStereoTest/main.cpp` 增加 PatchMatch 斜面合成图精度自检（验证亚像素斜平面恢复误差）与 CLI `--patchmatch` 开关。
2. **硬件侧长远改进（配合软件同步受益）**：
   - 换用非周期 **DOE 随机散斑片** + 后续将支架夹角调小至 `28°~35°`。
