// =====================================================================
//  MainWindow.cpp —— 双目视觉极简主窗口实现
// =====================================================================

#include "MainWindow.h"
#include "CalibDialog.h"
#include "CalibInfoDialog.h"
#include "CameraPreviewDialog.h"
#include "ImagePreviewDialog.h"
#include "ImageViewWidget.h"
#include "SettingsDialog.h"

#include <opencv2/imgcodecs.hpp>

#include <QCheckBox>
#include <QComboBox>
#include <QFileDialog>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QMetaObject>
#include <QPointer>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QTabWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <filesystem>

namespace fs = std::filesystem;

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
    cfg_.loadFromFile(cfg_.configPath());
    setupUi();
    applyConfigToUi(cfg_);
    reloadDatasetState();
}

MainWindow::~MainWindow() {
    if (cameraDialog_) {
        cameraDialog_->stopPreview();
    }
    joinWorker();
}

void MainWindow::joinWorker() {
    if (workerThread_.joinable()) {
        workerThread_.join();
    }
}

void MainWindow::setupUi() {
    setWindowTitle(QStringLiteral(u"双目视觉测距工作台"));
    resize(1380, 860);

    setStyleSheet(QStringLiteral(uR"(
        QMainWindow, QWidget#rootWidget {
            background-color: #F1F5F9;
            font-family: "Microsoft YaHei UI", "Segoe UI", sans-serif;
            color: #1E293B;
        }
        QFrame#topBar, QFrame#bottomBar {
            background-color: #FFFFFF;
            border: 1px solid #E2E8F0;
            border-radius: 10px;
        }
        QFrame.sepV {
            color: #E2E8F0;
        }
        QFrame.sumTile {
            background-color: #F8FAFC;
            border: 1px solid #E2E8F0;
            border-radius: 7px;
        }
        QLabel.sumKey {
            font-size: 10.5px;
            color: #64748B;
        }
        QLabel.sumVal {
            font-size: 13px;
            font-weight: 700;
            color: #0F172A;
            font-family: "Consolas", "Microsoft YaHei UI", sans-serif;
        }
        QPushButton#runBtn {
            background-color: #2563EB;
            color: #FFFFFF;
            font-weight: 600;
            border: none;
            border-radius: 6px;
            padding: 5px 16px;
        }
        QPushButton#runBtn:hover { background-color: #1D4ED8; }
        QPushButton#runBtn:disabled { background-color: #93C5FD; }
        QPushButton.secBtn {
            background-color: #F8FAFC;
            color: #1E293B;
            border: 1px solid #CBD5E1;
            border-radius: 6px;
            padding: 5px 12px;
            font-weight: 600;
        }
        QPushButton.secBtn:hover { background-color: #EFF6FF; border-color: #93C5FD; }
        QPushButton.secBtn:disabled { color: #94A3B8; background-color: #F8FAFC; }
        QTabWidget::pane {
            border: 1px solid #E2E8F0;
            border-radius: 10px;
            background-color: #FFFFFF;
            padding: 8px;
        }
        QTabBar::tab {
            background-color: #E2E8F0;
            color: #334155;
            padding: 7px 18px;
            margin-right: 4px;
            border-top-left-radius: 8px;
            border-top-right-radius: 8px;
            font-weight: 600;
        }
        QTabBar::tab:selected {
            background-color: #FFFFFF;
            color: #2563EB;
        }
    )"));

    auto* root = new QWidget(this);
    root->setObjectName(QStringLiteral(u"rootWidget"));
    setCentralWidget(root);

    auto* mainLayout = new QVBoxLayout(root);
    mainLayout->setContentsMargins(12, 12, 12, 12);
    mainLayout->setSpacing(10);

    // -------------------- 1. 顶部工具栏（紧凑双行，适配常见分辨率无截断） --------------------
    auto* topBar = new QFrame(root);
    topBar->setObjectName(QStringLiteral(u"topBar"));
    auto* topV = new QVBoxLayout(topBar);
    topV->setContentsMargins(12, 8, 12, 8);
    topV->setSpacing(6);

    const int testCount = std::max(1, static_cast<int>(listImages(cfg_.testDirLeft()).size()));

    auto makeSpin = [&](int minVal, int maxVal, int step, int width) {
        auto* sp = new QSpinBox(topBar);
        sp->setRange(minVal, maxVal);
        sp->setSingleStep(step);
        sp->setMinimumWidth(width);
        sp->setFixedHeight(27);
        return sp;
    };

    auto makeSecBtn = [&](const QString& text) {
        auto* btn = new QPushButton(text, topBar);
        btn->setProperty("class", "secBtn");
        btn->setFixedHeight(28);
        return btn;
    };

    // 第一行：数据源 + 输入源 + 标定/匹配动作 + 按需弹窗
    auto* row1 = new QHBoxLayout();
    row1->setSpacing(7);

    datasetCombo_ = new QComboBox(topBar);
    datasetCombo_->setFixedHeight(28);
    datasetCombo_->addItem(QStringLiteral(u"实拍数据 (data)"), QStringLiteral(u"data"));
    datasetCombo_->addItem(QStringLiteral(u"示例集 (demo_data)"), QStringLiteral(u"demo_data"));

    pairSpin_    = makeSpin(1, testCount, 1, 70);
    openPairBtn_ = makeSecBtn(QStringLiteral(u"打开左右图…"));
    sourceBadge_ = new QLabel(QStringLiteral(u"默认图集"), topBar);
    sourceBadge_->setStyleSheet(QStringLiteral(
        u"background-color: #F1F5F9; color: #475569; border-radius: 6px; padding: 3px 8px; font-size: 11.5px;"));

    calibBtn_ = makeSecBtn(QStringLiteral(u"双目标定"));
    runBtn_ = new QPushButton(QStringLiteral(u"运行双目匹配"), topBar);
    runBtn_->setObjectName(QStringLiteral(u"runBtn"));
    runBtn_->setFixedHeight(28);

    exportBtn_   = makeSecBtn(QStringLiteral(u"导出到 out/"));
    exportBtn_->setEnabled(false);
    saveCfgBtn_  = makeSecBtn(QStringLiteral(u"保存配置"));
    settingsBtn_ = makeSecBtn(QStringLiteral(u"参数设置"));
    calibDlgBtn_  = makeSecBtn(QStringLiteral(u"标定详情"));
    rectDlgBtn_   = makeSecBtn(QStringLiteral(u"绿线校验"));
    cameraDlgBtn_ = makeSecBtn(QStringLiteral(u"双目相机"));

    row1->addWidget(datasetCombo_);
    row1->addWidget(new QLabel(QStringLiteral(u"测试对："), topBar));
    row1->addWidget(pairSpin_);
    row1->addWidget(openPairBtn_);
    row1->addWidget(sourceBadge_);
    row1->addStretch();
    row1->addWidget(calibBtn_);
    row1->addWidget(runBtn_);
    row1->addWidget(exportBtn_);
    row1->addWidget(saveCfgBtn_);
    row1->addWidget(settingsBtn_);
    row1->addWidget(calibDlgBtn_);
    row1->addWidget(rectDlgBtn_);
    row1->addWidget(cameraDlgBtn_);

    // 第二行：匹配参数 + 标定状态 + 运行提示
    auto* row2 = new QHBoxLayout();
    row2->setSpacing(10);

    widthSpin_      = makeSpin(320, 3200, 100, 102);
    dispSpin_       = makeSpin(16, 1024, 16, 98);
    blockSpin_      = makeSpin(3, 21, 2, 74);
    wlsCheck_       = new QCheckBox(QStringLiteral(u"WLS 去噪滤波"), topBar);
    autoDepthCheck_ = new QCheckBox(QStringLiteral(u"自动色标"), topBar);

    calibStatusBadge_ = new QLabel(QStringLiteral(u"未标定"), topBar);
    statusLabel_ = new QLabel(QStringLiteral(u"准备就绪"), topBar);
    statusLabel_->setStyleSheet(QStringLiteral(u"color: #475569; font-size: 12px;"));

    row2->addWidget(new QLabel(QStringLiteral(u"处理宽度："), topBar));
    row2->addWidget(widthSpin_);
    row2->addWidget(new QLabel(QStringLiteral(u"视差范围："), topBar));
    row2->addWidget(dispSpin_);
    row2->addWidget(new QLabel(QStringLiteral(u"匹配块："), topBar));
    row2->addWidget(blockSpin_);
    row2->addWidget(wlsCheck_);
    row2->addWidget(autoDepthCheck_);
    row2->addWidget(calibStatusBadge_);
    row2->addStretch();
    row2->addWidget(statusLabel_);

    topV->addLayout(row1);
    topV->addLayout(row2);
    mainLayout->addWidget(topBar);

    // 信号连接
    connect(datasetCombo_, qOverload<int>(&QComboBox::currentIndexChanged),
            this, &MainWindow::onDatasetChanged);
    connect(calibBtn_, &QPushButton::clicked, this, &MainWindow::onCalibrateClicked);
    connect(runBtn_, &QPushButton::clicked, this, &MainWindow::onRunClicked);
    connect(openPairBtn_, &QPushButton::clicked, this, &MainWindow::onOpenPairClicked);
    connect(exportBtn_, &QPushButton::clicked, this, &MainWindow::onExportClicked);
    connect(saveCfgBtn_, &QPushButton::clicked, this, &MainWindow::onSaveConfigClicked);
    connect(settingsBtn_, &QPushButton::clicked, this, &MainWindow::onOpenSettingsClicked);
    connect(calibDlgBtn_, &QPushButton::clicked, this, &MainWindow::onShowCalibDialogClicked);
    connect(rectDlgBtn_, &QPushButton::clicked, this, &MainWindow::onShowRectDialogClicked);
    connect(cameraDlgBtn_, &QPushButton::clicked, this, &MainWindow::onShowCameraDialogClicked);
    connect(pairSpin_, qOverload<int>(&QSpinBox::valueChanged), this, [this](int) {
        if (useCustomPair_) {
            useCustomPair_ = false;
            sourceBadge_->setText(cfg_.datasetDir == "demo_data"
                ? QStringLiteral(u"示例测试集")
                : QStringLiteral(u"实拍图集"));
        }
    });

    // 错误横幅（仅出错时显示）
    errorBanner_ = new QLabel(root);
    errorBanner_->setWordWrap(true);
    errorBanner_->setStyleSheet(QStringLiteral(
        u"background-color: #FEF2F2; color: #B91C1C; border: 1px solid #FECACA;"
        u"border-radius: 8px; padding: 7px 12px; font-size: 12px;"));
    errorBanner_->hide();
    mainLayout->addWidget(errorBanner_);

    // -------------------- 2. 中间超大主视图（只保留深度图与视差图） --------------------
    imageTabs_ = new QTabWidget(root);
    depthView_ = new ImageViewWidget(imageTabs_, QStringLiteral(u"点击“运行双目匹配”计算深度图"));
    dispView_  = new ImageViewWidget(imageTabs_, QStringLiteral(u"点击“运行双目匹配”计算视差图"));

    imageTabs_->addTab(depthView_, QStringLiteral(u"深度图（0.5~10 m）"));
    imageTabs_->addTab(dispView_,  QStringLiteral(u"视差图（SGBM）"));
    mainLayout->addWidget(imageTabs_, 1);

    // -------------------- 3. 底部一行紧凑核心摘要（零滚动条） --------------------
    auto* bottomBar = new QFrame(root);
    bottomBar->setObjectName(QStringLiteral(u"bottomBar"));
    auto* botLayout = new QHBoxLayout(bottomBar);
    botLayout->setContentsMargins(10, 8, 10, 8);
    botLayout->setSpacing(8);

    auto makeSumTile = [&](const QString& title, const QString& color, QLabel*& valOut) {
        auto* tile = new QFrame(bottomBar);
        tile->setProperty("class", "sumTile");
        auto* v = new QVBoxLayout(tile);
        v->setContentsMargins(10, 5, 10, 5);
        v->setSpacing(1);
        auto* k = new QLabel(title, tile);
        k->setProperty("class", "sumKey");
        valOut = new QLabel(QStringLiteral(u"--"), tile);
        valOut->setProperty("class", "sumVal");
        valOut->setStyleSheet(QStringLiteral(u"color: %1;").arg(color));
        v->addWidget(k);
        v->addWidget(valOut);
        return tile;
    };

    botLayout->addWidget(makeSumTile(QStringLiteral(u"基线长度 B"), QStringLiteral(u"#2563EB"), sumBaseline_), 1);
    botLayout->addWidget(makeSumTile(QStringLiteral(u"有效像素"), QStringLiteral(u"#059669"), sumValidRatio_), 1);
    botLayout->addWidget(makeSumTile(QStringLiteral(u"深度中位数"), QStringLiteral(u"#0F172A"), sumMedianDepth_), 1);
    botLayout->addWidget(makeSumTile(QStringLiteral(u"双目 RMS"), QStringLiteral(u"#7C3AED"), sumStereoRms_), 1);
    botLayout->addWidget(makeSumTile(QStringLiteral(u"分辨率"), QStringLiteral(u"#334155"), sumResolution_), 2);
    botLayout->addWidget(makeSumTile(QStringLiteral(u"等效焦距 f"), QStringLiteral(u"#334155"), sumFocal_), 1);
    botLayout->addWidget(makeSumTile(QStringLiteral(u"中心像素 3D"), QStringLiteral(u"#0F172A"), sumCenter3D_), 2);
    botLayout->addWidget(makeSumTile(QStringLiteral(u"耗时"), QStringLiteral(u"#334155"), sumElapsed_), 1);

    mainLayout->addWidget(bottomBar);
}

void MainWindow::applyConfigToUi(const AppConfig& cfg) {
    {
        const QSignalBlocker blockDs(datasetCombo_);
        const int dsIdx = datasetCombo_->findData(QString::fromStdString(cfg.datasetDir));
        datasetCombo_->setCurrentIndex(dsIdx >= 0 ? dsIdx : 0);
    }
    pairSpin_->setValue(std::clamp(cfg.testPairIndex + 1, pairSpin_->minimum(), pairSpin_->maximum()));
    widthSpin_->setValue(std::clamp(cfg.procWidth, widthSpin_->minimum(), widthSpin_->maximum()));
    dispSpin_->setValue(std::clamp(cfg.matcher.numDisp, dispSpin_->minimum(), dispSpin_->maximum()));
    blockSpin_->setValue(std::clamp(cfg.matcher.blockSize, blockSpin_->minimum(), blockSpin_->maximum()));
    wlsCheck_->setChecked(cfg.matcher.useWlsFilter);
    autoDepthCheck_->setChecked(cfg.autoDepthRange);

    imageTabs_->setTabText(
        0, cfg.autoDepthRange
            ? QStringLiteral(u"深度图（自动色标）")
            : QStringLiteral(u"深度图（%1~%2 m）").arg(cfg.depthNearM, 0, 'f', 2).arg(cfg.depthFarM, 0, 'f', 2));
}

AppConfig MainWindow::buildConfigFromUi() const {
    AppConfig cfg = cfg_;
    cfg.datasetDir             = datasetCombo_->currentData().toString().toStdString();
    cfg.testPairIndex          = pairSpin_->value() - 1;
    cfg.procWidth              = widthSpin_->value();
    cfg.matcher.numDisp        = dispSpin_->value();
    cfg.matcher.blockSize      = blockSpin_->value();
    cfg.matcher.useWlsFilter   = wlsCheck_->isChecked();
    cfg.autoDepthRange         = autoDepthCheck_->isChecked();
    cfg.forceRecalibrate       = false;
    cfg.matcher.sanitize();
    return cfg;
}

void MainWindow::refreshTestPairRange() {
    const int countL = static_cast<int>(listImages(cfg_.testDirLeft()).size());
    const int countR = static_cast<int>(listImages(cfg_.testDirRight()).size());
    const int pairCount = std::max(1, std::min(countL, countR));
    const QSignalBlocker blockSpin(pairSpin_);
    pairSpin_->setRange(1, pairCount);
    pairSpin_->setValue(std::clamp(pairSpin_->value(), 1, pairCount));
}

void MainWindow::updateCalibStatusUi() {
    if (pipeline_.hasCalibration()) {
        const StereoCalibData& c = pipeline_.currentCalibration();
        QString badge = QStringLiteral(u"已标定 | B=%1 cm | RMS %2")
            .arg(c.baselineM * 100.0, 0, 'f', 2)
            .arg(c.stereoRms, 0, 'f', 3);
        if (c.isConvergent) {
            badge += QStringLiteral(u" | 会聚 %1°").arg(c.convergenceAngleDeg, 0, 'f', 1);
        }
        if (c.swapLeftRight) {
            badge += QStringLiteral(u" | 已自动对调左右");
        }
        calibStatusBadge_->setText(badge);
        calibStatusBadge_->setStyleSheet(QStringLiteral(
            u"background-color: #ECFDF5; color: #047857; border: 1px solid #A7F3D0;"
            u"border-radius: 6px; padding: 2px 8px; font-size: 11.5px; font-weight: 600;"));
        if (calibDialog_ && calibDialog_->isVisible()) {
            calibDialog_->updateCalibData(c);
        }
    } else {
        calibStatusBadge_->setText(QStringLiteral(u"未标定（请先点击“双目标定”）"));
        calibStatusBadge_->setStyleSheet(QStringLiteral(
            u"background-color: #FFFBEB; color: #B45309; border: 1px solid #FDE68A;"
            u"border-radius: 6px; padding: 2px 8px; font-size: 11.5px; font-weight: 600;"));
        if (calibDialog_ && calibDialog_->isVisible()) {
            calibDialog_->updateCalibData(StereoCalibData{});
        }
    }
}

void MainWindow::reloadDatasetState() {
    refreshTestPairRange();
    if (!useCustomPair_) {
        sourceBadge_->setText(cfg_.datasetDir == "demo_data"
            ? QStringLiteral(u"示例测试集")
            : QStringLiteral(u"实拍图集"));
    }

    StereoCalibData loaded;
    std::string err;
    if (!pipeline_.loadCalibration(cfg_.calibCachePath(), loaded, err)) {
        pipeline_.clearCalibration();
        statusLabel_->setText(QStringLiteral(u"当前数据源尚未标定，请先点击“双目标定”"));
    } else {
        statusLabel_->setText(QStringLiteral(u"已加载默认标定，点击“运行双目匹配”开始计算"));
    }
    errorBanner_->hide();
    updateCalibStatusUi();
}

void MainWindow::onDatasetChanged(int) {
    if (isRunning_) {
        return;
    }
    cfg_.datasetDir = datasetCombo_->currentData().toString().toStdString();
    useCustomPair_ = false;
    cfg_.saveToFile(cfg_.configPath());
    reloadDatasetState();
}

void MainWindow::onCalibrateClicked() {
    if (isRunning_) {
        return;
    }

    cfg_ = buildConfigFromUi();
    const StereoCalibData* existing = pipeline_.hasCalibration() ? &pipeline_.currentCalibration() : nullptr;
    CalibDialog dlg(cfg_, existing, this);
    connect(&dlg, &CalibDialog::calibrationCompleted,
            this, [this](const StereoCalibData& calib, cv::Size boardSize, float squareSizeM) {
                pipeline_.setCalibration(calib, cfg_.calibCachePath());
                cfg_.boardSize = boardSize;
                cfg_.squareSizeM = squareSizeM;
                cfg_.saveToFile(cfg_.configPath());
                errorBanner_->hide();
                updateCalibStatusUi();
                statusLabel_->setText(QStringLiteral(u"标定完成并设为默认（B=%1 cm，RMS=%2 px）")
                    .arg(calib.baselineM * 100.0, 0, 'f', 2)
                    .arg(calib.stereoRms, 0, 'f', 3));
            });
    dlg.exec();
}

void MainWindow::onRunClicked() {
    if (isRunning_) {
        return;
    }

    // 规范化并回写界面参数
    const AppConfig runCfg = buildConfigFromUi();
    dispSpin_->setValue(runCfg.matcher.numDisp);
    blockSpin_->setValue(runCfg.matcher.blockSize);
    cfg_ = runCfg;

    // 标定与匹配彻底分离：若当前数据源尚未标定，直接提示并引导打开标定弹窗
    if (!pipeline_.hasCalibration()) {
        StereoCalibData loaded;
        std::string loadErr;
        if (!pipeline_.loadCalibration(cfg_.calibCachePath(), loaded, loadErr)) {
            updateCalibStatusUi();
            errorBanner_->setText(QStringLiteral(u"当前数据源尚未完成双目标定，无法执行立体匹配。"));
            errorBanner_->show();
            statusLabel_->setText(QStringLiteral(u"请先完成双目标定"));
            const auto reply = QMessageBox::question(
                this,
                QStringLiteral(u"尚未完成双目标定"),
                QStringLiteral(u"当前数据源尚无默认标定结果。\n是否立即打开「双目标定」弹窗？"),
                QMessageBox::Yes | QMessageBox::No,
                QMessageBox::Yes);
            if (reply == QMessageBox::Yes) {
                onCalibrateClicked();
            }
            return;
        }
        updateCalibStatusUi();
    }

    joinWorker();

    isRunning_ = true;
    datasetCombo_->setEnabled(false);
    calibBtn_->setEnabled(false);
    runBtn_->setEnabled(false);
    errorBanner_->hide();
    statusLabel_->setText(QStringLiteral(u"正在计算中，请稍候..."));

    const bool customMode = useCustomPair_;
    const std::string pathL = customLeftPath_;
    const std::string pathR = customRightPath_;

    QPointer<MainWindow> self(this);
    workerThread_ = std::thread([this, self, runCfg, customMode, pathL, pathR]() {
        RunResult res;
        std::string errorMsg;

        if (customMode) {
            const cv::Mat rawL = cv::imread(pathL);
            const cv::Mat rawR = cv::imread(pathR);
            if (rawL.empty() || rawR.empty()) {
                errorMsg = "自定义左右图读取失败，请重新选择图片";
            } else {
                const std::string pairName =
                    fs::path(pathL).filename().string() + " <-> " +
                    fs::path(pathR).filename().string();
                res.ok = pipeline_.processPair(rawL, rawR, runCfg, pairName, res.frame, errorMsg, false);
            }
        } else {
            res.ok = pipeline_.processTestPair(runCfg, res.frame, errorMsg, false);
        }

        if (!res.ok) {
            res.errorMsg = QString::fromLocal8Bit(errorMsg.c_str());
        }

        QMetaObject::invokeMethod(this, [self, res = std::move(res)]() {
            if (self) {
                self->applyResult(res);
            }
        }, Qt::QueuedConnection);
    });
}

void MainWindow::applyResult(const RunResult& res) {
    isRunning_ = false;
    datasetCombo_->setEnabled(true);
    calibBtn_->setEnabled(true);
    runBtn_->setEnabled(true);

    if (!res.ok) {
        statusLabel_->setText(QStringLiteral(u"运行失败"));
        errorBanner_->setText(res.errorMsg);
        errorBanner_->show();
        return;
    }

    lastFrame_ = res.frame;
    hasValidFrame_ = true;
    exportBtn_->setEnabled(true);

    depthView_->setMatBgr(lastFrame_.depthColorBgr);
    dispView_->setMatBgr(lastFrame_.dispColorBgr);
    const int depthPrec = (lastFrame_.usedDepthFarM < 2.0f) ? 2 : 1;
    imageTabs_->setTabText(
        0, lastFrame_.usedAutoDepthRange
            ? QStringLiteral(u"深度图（自动 %1~%2 m）")
                  .arg(lastFrame_.usedDepthNearM, 0, 'f', depthPrec)
                  .arg(lastFrame_.usedDepthFarM, 0, 'f', depthPrec)
            : QStringLiteral(u"深度图（%1~%2 m）")
                  .arg(lastFrame_.usedDepthNearM, 0, 'f', depthPrec)
                  .arg(lastFrame_.usedDepthFarM, 0, 'f', depthPrec));

    QString dispTab = lastFrame_.stereo.usedWls
        ? QStringLiteral(u"视差图（SGBM + WLS")
        : QStringLiteral(u"视差图（SGBM");
    if (lastFrame_.calib.isConvergent) {
        dispTab += QStringLiteral(u" | 视差 [%1, %2]")
            .arg(lastFrame_.stereo.usedMinDisp)
            .arg(lastFrame_.stereo.usedMinDisp + lastFrame_.stereo.usedNumDisp);
    }
    dispTab += QStringLiteral(u"）");
    imageTabs_->setTabText(1, dispTab);

    sumBaseline_->setText(QStringLiteral(u"%1 cm").arg(lastFrame_.calib.baselineM * 100.0, 0, 'f', 2));
    sumValidRatio_->setText(QStringLiteral(u"%1 %").arg(lastFrame_.stereo.validRatioPct, 0, 'f', 1));
    sumMedianDepth_->setText(QStringLiteral(u"%1 m").arg(lastFrame_.stereo.medianDepthM, 0, 'f', 2));
    sumStereoRms_->setText(QStringLiteral(u"%1 px").arg(lastFrame_.calib.stereoRms, 0, 'f', 3));
    sumResolution_->setText(QStringLiteral(u"%1×%2 → %3×%4")
        .arg(lastFrame_.rawSize.width).arg(lastFrame_.rawSize.height)
        .arg(lastFrame_.procSize.width).arg(lastFrame_.procSize.height));
    sumFocal_->setText(QStringLiteral(u"%1 px").arg(lastFrame_.stereo.focalPx, 0, 'f', 1));
    sumElapsed_->setText(QStringLiteral(u"%1 秒").arg(lastFrame_.elapsedSec, 0, 'f', 2));

    const int cr = lastFrame_.stereo.points3D.rows / 2;
    const int cc = lastFrame_.stereo.points3D.cols / 2;
    const cv::Vec3f cpt = lastFrame_.stereo.points3D.at<cv::Vec3f>(cr, cc);
    sumCenter3D_->setText(
        (cpt[2] > 0.0f)
            ? QStringLiteral(u"(%1, %2, %3) m")
                  .arg(cpt[0], 0, 'f', 2).arg(cpt[1], 0, 'f', 2).arg(cpt[2], 0, 'f', 2)
            : QStringLiteral(u"无效像素"));

    statusLabel_->setText(QStringLiteral(u"完成：%1（%2 秒）")
        .arg(QString::fromLocal8Bit(lastFrame_.pairName.c_str()))
        .arg(lastFrame_.elapsedSec, 0, 'f', 2));

    updateCalibStatusUi();
    if (rectDialog_ && rectDialog_->isVisible()) {
        refreshRectDialog();
    }
}

void MainWindow::onOpenPairClicked() {
    if (isRunning_) {
        return;
    }

    const QString initDir = lastBrowseDir_.isEmpty()
        ? QString::fromLocal8Bit(cfg_.testDirLeft().c_str())
        : lastBrowseDir_;
    const QString filter = QStringLiteral(u"图像文件 (*.jpg *.jpeg *.png *.bmp)");

    const QString leftFile = QFileDialog::getOpenFileName(
        this, QStringLiteral(u"选择左相机图片"), initDir, filter);
    if (leftFile.isEmpty()) {
        return;
    }

    const QString rightInitDir = lastBrowseDir_.isEmpty()
        ? QString::fromLocal8Bit(cfg_.testDirRight().c_str())
        : QFileInfo(leftFile).absolutePath();
    const QString rightFile = QFileDialog::getOpenFileName(
        this, QStringLiteral(u"选择右相机图片"), rightInitDir, filter);
    if (rightFile.isEmpty()) {
        return;
    }

    lastBrowseDir_ = QFileInfo(leftFile).absolutePath();
    customLeftPath_  = QString(leftFile).toLocal8Bit().toStdString();
    customRightPath_ = QString(rightFile).toLocal8Bit().toStdString();
    useCustomPair_   = true;
    sourceBadge_->setText(QStringLiteral(u"自选：%1").arg(QFileInfo(leftFile).fileName()));

    onRunClicked();
}

void MainWindow::onExportClicked() {
    if (!hasValidFrame_ || isRunning_) {
        return;
    }

    size_t cloudCount = 0;
    std::string errorMsg;
    if (!pipeline_.exportOutputs(cfg_.outDir(), cfg_, lastFrame_, cloudCount, errorMsg)) {
        errorBanner_->setText(QString::fromLocal8Bit(errorMsg.c_str()));
        errorBanner_->show();
        statusLabel_->setText(QStringLiteral(u"导出失败"));
        return;
    }

    errorBanner_->hide();
    statusLabel_->setText(QStringLiteral(u"已导出图片与点云（%1 点）到 out/")
        .arg(static_cast<qulonglong>(cloudCount)));
}

void MainWindow::onSaveConfigClicked() {
    cfg_ = buildConfigFromUi();
    if (!cfg_.saveToFile(cfg_.configPath())) {
        errorBanner_->setText(QStringLiteral(u"保存 config.yml 失败"));
        errorBanner_->show();
        return;
    }
    errorBanner_->hide();
    statusLabel_->setText(QStringLiteral(u"已保存默认参数到 config.yml"));
}

void MainWindow::onOpenSettingsClicked() {
    if (isRunning_) {
        return;
    }

    const AppConfig current = buildConfigFromUi();
    SettingsDialog dlg(current, this);
    if (dlg.exec() != QDialog::Accepted) {
        return;
    }

    cfg_ = dlg.config();
    applyConfigToUi(cfg_);
    if (!cfg_.saveToFile(cfg_.configPath())) {
        errorBanner_->setText(QStringLiteral(u"保存 config.yml 失败"));
        errorBanner_->show();
        return;
    }

    errorBanner_->hide();
    statusLabel_->setText(QStringLiteral(u"已更新并保存参数到 config.yml"));
    if (hasValidFrame_ && pipeline_.hasCalibration()) {
        onRunClicked();
    }
}

void MainWindow::onShowCalibDialogClicked() {
    if (!calibDialog_) {
        calibDialog_ = new CalibInfoDialog(this);
    }
    calibDialog_->updateCalibData(
        pipeline_.hasCalibration() ? pipeline_.currentCalibration() : StereoCalibData{});
    calibDialog_->show();
    calibDialog_->raise();
    calibDialog_->activateWindow();
}

void MainWindow::refreshRectDialog() {
    if (!rectDialog_ || !hasValidFrame_) {
        return;
    }
    const cv::Mat rectPair = pipeline_.visualizer().makeRectifiedPair(
        lastFrame_.rectSmallL, lastFrame_.rectSmallR);
    rectDialog_->setImageBgr(
        rectPair,
        QStringLiteral(u"当前图对：%1  |  每隔 40 像素绘制水平绿线，左右同一物体应位于同一条绿线上")
            .arg(QString::fromLocal8Bit(lastFrame_.pairName.c_str())));
}

void MainWindow::onShowRectDialogClicked() {
    if (!rectDialog_) {
        rectDialog_ = new ImagePreviewDialog(QStringLiteral(u"立体校正极线校验（绿线对齐检查）"), this);
    }
    refreshRectDialog();
    rectDialog_->show();
    rectDialog_->raise();
    rectDialog_->activateWindow();
}

void MainWindow::onShowCameraDialogClicked() {
    if (!cameraDialog_) {
        cameraDialog_ = new CameraPreviewDialog(cfg_, this);
        connect(cameraDialog_, &CameraPreviewDialog::cameraConfigChanged,
                this, [this](const QString& leftSerial, const QString& rightSerial, double previewFps) {
                    cfg_.leftCameraSerial = leftSerial.toLocal8Bit().toStdString();
                    cfg_.rightCameraSerial = rightSerial.toLocal8Bit().toStdString();
                    cfg_.cameraPreviewFps = previewFps;
                    cfg_.saveToFile(cfg_.configPath());
                });
        connect(cameraDialog_, &CameraPreviewDialog::captureSaved,
                this, [this](bool isCalibration) {
                    if (!isCalibration && cfg_.datasetDir == "data") {
                        refreshTestPairRange();
                    }
                });
    }
    cameraDialog_->show();
    cameraDialog_->raise();
    cameraDialog_->activateWindow();
}
