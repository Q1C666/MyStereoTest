# =====================================================================
#  package_release.ps1 —— 一键生成 MyStereoGui 绿色免安装分享包
#  用法（仓库根目录）:
#    powershell -ExecutionPolicy Bypass -File .\package_release.ps1            # 打包现有 x64\Release + 数据与配置
#    powershell -ExecutionPolicy Bypass -File .\package_release.ps1 -Build     # 先全量编译 Release|x64 再打包
#    powershell -ExecutionPolicy Bypass -File .\package_release.ps1 -NoZip     # 仅生成 dist\MyStereoGui 文件夹，不压 zip
# =====================================================================

param(
    [switch]$Build,
    [switch]$NoZip
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $root

$msbuild = "G:\Program Files\Microsoft Visual Studio\18\Community\MSBuild\Current\Bin\MSBuild.exe"
$windeployqt = "G:\Qt\6.11.2\msvc2022_64\bin\windeployqt.exe"
if (-not (Test-Path $windeployqt)) {
    $cmd = Get-Command windeployqt.exe -ErrorAction SilentlyContinue
    if ($cmd) { $windeployqt = $cmd.Source }
}

if ($Build) {
    Write-Host "[1/5] 正在编译 Release | x64 ..." -ForegroundColor Cyan
    & $msbuild "MyStereoTest.slnx" /p:Configuration=Release /p:Platform=x64 /m /nologo /v:m
    if ($LASTEXITCODE -ne 0) { throw "MSBuild 编译失败 (exit=$LASTEXITCODE)" }
}

$exePath = Join-Path $root "x64\Release\MyStereoGui.exe"
if (-not (Test-Path $exePath)) {
    throw "未找到 $exePath，请先编译 Release|x64 或追加 -Build 参数。"
}
if (-not (Test-Path $windeployqt)) {
    throw "未找到 windeployqt.exe，请检查 Qt 6 安装路径。"
}

$distRoot = Join-Path $root "dist"
$stageDir = Join-Path $distRoot "MyStereoGui"
$zipPath  = Join-Path $distRoot "MyStereoGui.zip"

Write-Host "[2/5] 准备干净发布目录 $stageDir ..." -ForegroundColor Cyan
if (Test-Path $stageDir) { Remove-Item -Recurse -Force $stageDir }
if (-not $NoZip -and (Test-Path $zipPath)) { Remove-Item -Force $zipPath }
New-Item -ItemType Directory -Path $stageDir | Out-Null

# 复制主程序与 vcpkg/OpenCV DLL（不带海康 MVS DLL，依赖延迟加载）
Copy-Item $exePath $stageDir
Get-ChildItem -Path (Join-Path $root "x64\Release") -Filter "*.dll" |
    Where-Object { $_.Name -ne "MvCameraControl.dll" } |
    ForEach-Object { Copy-Item $_.FullName $stageDir }

Write-Host "[3/5] 正在调用 windeployqt 补齐 Qt 6 运行库与插件 ..." -ForegroundColor Cyan
& $windeployqt --release --no-translations --no-compiler-runtime (Join-Path $stageDir "MyStereoGui.exe")
if ($LASTEXITCODE -ne 0) { throw "windeployqt 执行失败 (exit=$LASTEXITCODE)" }

Write-Host "[4/5] 复制配置文件、实拍数据、示例数据与标定档案 ..." -ForegroundColor Cyan
if (Test-Path (Join-Path $root "config.yml")) {
    Copy-Item (Join-Path $root "config.yml") $stageDir
}
foreach ($dirName in @("demo_data", "data")) {
    $srcDir = Join-Path $root $dirName
    if (Test-Path $srcDir) {
        Copy-Item -Recurse -Path $srcDir -Destination (Join-Path $stageDir $dirName)
    }
}
$outStage = Join-Path $stageDir "out"
New-Item -ItemType Directory -Path $outStage | Out-Null
foreach ($calibFile in @("calib_data.yml", "calib_demo.yml")) {
    $srcCalib = Join-Path $root "out\$calibFile"
    if (Test-Path $srcCalib) {
        Copy-Item $srcCalib $outStage
    }
}

# 生成 UTF-8 BOM 编码的简明使用说明（Windows 记事本打开无乱码）
$readmeText = @"
MyStereoGui —— 双目立体视觉测距工作台（绿色免安装版）
========================================================

1. 快速启动
   直接双击 MyStereoGui.exe 即可运行（无需安装海康 MVS 客户端，离线模式开箱即用）。
   包内已附带：
   - data/         实拍双目图片与标定图（含默认标定档案 out/calib_data.yml）
   - demo_data/    平行双目示例数据集（含默认标定档案 out/calib_demo.yml）
   - config.yml    当前推荐配置（默认使用「混合（SGBM+斜面）」模式）

2. 常用操作
   - 左侧可切换「实拍数据 (data)」或「示例集 (demo_data)」，选择测试图对后点击「运行双目匹配」。
   - 深度图页面支持鼠标悬停读 3D 坐标、5 倍放大镜与左键两点测距；右侧可切换「3D 点云」实时旋转预览。
   - 点击「导出 out/」可将当前深度图、视差图与 cloud.ply 点云输出到 out/ 目录。

3. 常见环境提示
   - 若首次启动提示缺少 VCRUNTIME140.dll / MSVCP140.dll：
     请安装微软官方「Visual C++ 2015-2022 Redistributable (x64)」运行库。
   - 后续需要连接海康工业相机（MV-CS200-10GC）时：
     安装海康官方 MVS 客户端（含 GigE 驱动），关闭官方 MVS 客户端后再在本软件中点击「双目相机」即可直连。
"@
$utf8Bom = New-Object System.Text.UTF8Encoding($true)
[System.IO.File]::WriteAllText((Join-Path $stageDir "使用说明.txt"), $readmeText, $utf8Bom)

$stageSizeMb = [math]::Round(((Get-ChildItem -Path $stageDir -Recurse -File | Measure-Object Length -Sum).Sum / 1MB), 1)
Write-Host "    绿色目录已生成：$stageDir ($stageSizeMb MB)" -ForegroundColor Green

if (-not $NoZip) {
    Write-Host "[5/5] 正在压缩生成 $zipPath（图片已压缩，采用快速打包模式）..." -ForegroundColor Cyan
    Compress-Archive -Path $stageDir -DestinationPath $zipPath -CompressionLevel Fastest -Force
    $zipSizeMb = [math]::Round(((Get-Item $zipPath).Length / 1MB), 1)
    Write-Host "    压缩包已生成：$zipPath ($zipSizeMb MB)" -ForegroundColor Green
} else {
    Write-Host "[5/5] 已跳过 zip 压缩 (-NoZip)。" -ForegroundColor Yellow
}
