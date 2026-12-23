// =====================================================================
//  MainWindow.cpp —— 双目视觉极简主窗口实现
// =====================================================================

#include "MainWindow.h"
#include "CalibDialog.h"
#include "CalibInfoDialog.h"
#include "CameraPreviewDialog.h"
#include "ImagePreviewDialog.h"
#include "ImageViewWidget.h"
#include "MvCameraManager.h"
#include "PointCloudWidget.h"
#include "SettingsDialog.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <QCheckBox>
#include <QComboBox>
#include <QDesktopServices>
#include <QFile>
#include <QFileDialog>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QImageReader>
#include <QLabel>
#include <QMessageBox>
#include <QMetaObject>
#include <QPointer>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QTabWidget>
#include <QUrl>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <exception>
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
    resize(1380, 840);

    auto* root = new QWidget(this);
    root->setObjectName(QStringLiteral(u"rootWidget"));
    setCentralWidget(root);

    auto* shell = new QHBoxLayout(root);
    shell->setContentsMargins(12, 12, 12, 12);
    shell->setSpacing(12);

    const int testCount = std::max(1, static_cast<int>(listImages(cfg_.testDirLeft()).size()));

    // -------------------- 1. 左侧控制栏（数据源与缩略图 → 匹配与重建 → 运行结果） --------------------
    auto* sidePanel = new QFrame(root);
    sidePanel->setObjectName(QStringLiteral(u"sidePanel"));
    sidePanel->setFixedWidth(282);
    auto* sideV = new QVBoxLayout(sidePanel);
    sideV->setContentsMargins(14, 12, 14, 10);
    sideV->setSpacing(6);

    auto makeSpin = [&](int minVal, int maxVal, int step, QWidget* parent) {
        auto* sp = new QSpinBox(parent);
        sp->setRange(minVal, maxVal);
        sp->setSingleStep(step);
        sp->setFixedHeight(28);
        return sp;
    };

    auto makeBtn = [&](const QString& text, const char* cssClass, QWidget* parent, int height = 30) {
        auto* btn = new QPushButton(text, parent);
        if (cssClass && cssClass[0] != '\0') {
            btn->setProperty("class", cssClass);
        }
        btn->setFixedHeight(height);
        btn->setCursor(Qt::PointingHandCursor);
        return btn;
    };

    auto addDividerH = [&]() {
        auto* line = new QFrame(sidePanel);
        line->setProperty("class", "dividerH");
        sideV->addWidget(line);
    };

    auto addSectionTitle = [&](const QString& text) {
        auto* lbl = new QLabel(text, sidePanel);
        lbl->setProperty("class", "sectionTitle");
        sideV->addWidget(lbl);
    };

    // 标题 + 标定状态
    {
        auto* title = new QLabel(QStringLiteral(u"双目视觉工作台"), sidePanel);
        title->setProperty("class", "appTitle");

        calibStatusBadge_ = new QLabel(QStringLiteral(u"未标定"), sidePanel);
        calibStatusBadge_->setWordWrap(true);

        sideV->addWidget(title);
        sideV->addWidget(calibStatusBadge_);
    }

    addDividerH();

    // 分组 1：数据源与采集
    {
        addSectionTitle(QStringLiteral(u"数据源与输入"));

        datasetCombo_ = new QComboBox(sidePanel);
        datasetCombo_->setFixedHeight(30);
        datasetCombo_->addItem(QStringLiteral(u"实拍数据 (data)"), QStringLiteral(u"data"));
        datasetCombo_->addItem(QStringLiteral(u"示例集 (demo_data)"), QStringLiteral(u"demo_data"));
        sideV->addWidget(datasetCombo_);

        auto* pairRow = new QHBoxLayout();
        pairRow->setSpacing(6);
        pairSpin_ = makeSpin(1, testCount, 1, sidePanel);
        pairSpin_->setFixedWidth(74);
        deletePairBtn_ = makeBtn(QStringLiteral(u"删除"), "secBtn", sidePanel, 28);
        deletePairBtn_->setFixedWidth(48);
        deletePairBtn_->setToolTip(QStringLiteral(u"将当前选中的左右测试图对移入回收站"));
        pairRow->addWidget(new QLabel(QStringLiteral(u"测试图对"), sidePanel));
        pairRow->addStretch();
        pairRow->addWidget(pairSpin_);
        pairRow->addWidget(deletePairBtn_);
        sideV->addLayout(pairRow);

        sourceBadge_ = new QLabel(sidePanel);
        sourceBadge_->setStyleSheet(QStringLiteral(
            u"background-color: #EFF6FF; color: #1D4ED8; border: 1px solid #BFDBFE;"
            u"border-radius: 5px; padding: 3px 7px; font-size: 11px;"));
        sourceBadge_->hide();
        sideV->addWidget(sourceBadge_);

        auto* ioRow = new QHBoxLayout();
        ioRow->setSpacing(6);
        openPairBtn_  = makeBtn(QStringLiteral(u"打开左右图…"), "secBtn", sidePanel);
        cameraDlgBtn_ = makeBtn(QStringLiteral(u"双目相机"), "secBtn", sidePanel);
        ioRow->addWidget(openPairBtn_, 1);
        ioRow->addWidget(cameraDlgBtn_, 1);
        sideV->addLayout(ioRow);

        pairThumbLabel_ = new QLabel(QStringLiteral(u"当前目录暂无测试图"), sidePanel);
        pairThumbLabel_->setAlignment(Qt::AlignCenter);
        pairThumbLabel_->setFixedHeight(96);
        pairThumbLabel_->setStyleSheet(QStringLiteral(
            u"background-color: #F9FAFB; color: #9CA3AF; border: 1px solid #E5E7EB;"
            u"border-radius: 6px; font-size: 11.5px;"));
        sideV->addWidget(pairThumbLabel_);
    }

    addDividerH();

    // 分组 2：匹配与重建（合并选项、主操作与配置入口）
    {
        addSectionTitle(QStringLiteral(u"匹配与重建"));

        runBtn_ = makeBtn(QStringLiteral(u"运行双目匹配"), nullptr, sidePanel, 34);
        runBtn_->setObjectName(QStringLiteral(u"runBtn"));
        sideV->addWidget(runBtn_);

        auto* algoRow = new QHBoxLayout();
        algoRow->setSpacing(6);
        algoCombo_ = new QComboBox(sidePanel);
        algoCombo_->setFixedHeight(28);
        algoCombo_->addItem(QStringLiteral(u"SGBM（标准）"), static_cast<int>(StereoAlgorithm::SGBM));
        algoCombo_->addItem(QStringLiteral(u"PatchMatch（斜面）"), static_cast<int>(StereoAlgorithm::PatchMatch));
        algoCombo_->addItem(QStringLiteral(u"混合（SGBM+斜面）"), static_cast<int>(StereoAlgorithm::Hybrid));
        algoCombo_->setToolTip(QStringLiteral(u"SGBM：速度快、弱纹理稳；PatchMatch：纯斜平面匹配；混合：SGBM 全局打底 + PatchMatch 精修斜面与补洞"));
        algoRow->addWidget(new QLabel(QStringLiteral(u"匹配算法"), sidePanel));
        algoRow->addWidget(algoCombo_, 1);
        sideV->addLayout(algoRow);

        auto* optRow = new QHBoxLayout();
        optRow->setSpacing(8);
        wlsCheck_      = new QCheckBox(QStringLiteral(u"WLS 滤波"), sidePanel);
        laserRoiCheck_ = new QCheckBox(QStringLiteral(u"仅激光区"), sidePanel);
        laserRoiCheck_->setToolTip(QStringLiteral(u"自动检测绿色激光投射范围，过滤背景并裁切放大深度图"));
        optRow->addWidget(wlsCheck_, 1);
        optRow->addWidget(laserRoiCheck_, 1);
        sideV->addLayout(optRow);

        auto* mainOps = new QHBoxLayout();
        mainOps->setSpacing(6);
        calibBtn_     = makeBtn(QStringLiteral(u"双目标定"), "secBtn", sidePanel, 30);
        openCloudBtn_ = makeBtn(QStringLiteral(u"打开点云"), "secBtn", sidePanel, 30);
        mainOps->addWidget(calibBtn_, 1);
        mainOps->addWidget(openCloudBtn_, 1);
        sideV->addLayout(mainOps);

        auto* midOps = new QHBoxLayout();
        midOps->setSpacing(6);
        exportBtn_   = makeBtn(QStringLiteral(u"导出 out/"), "secBtn", sidePanel, 29);
        exportBtn_->setEnabled(false);
        settingsBtn_ = makeBtn(QStringLiteral(u"高级设置…"), "secBtn", sidePanel, 29);
        midOps->addWidget(exportBtn_, 1);
        midOps->addWidget(settingsBtn_, 1);
        sideV->addLayout(midOps);

        auto* subOps = new QHBoxLayout();
        subOps->setSpacing(6);
        rectDlgBtn_  = makeBtn(QStringLiteral(u"绿线校验"), "secBtn", sidePanel, 29);
        calibDlgBtn_ = makeBtn(QStringLiteral(u"标定详情"), "secBtn", sidePanel, 29);
        subOps->addWidget(rectDlgBtn_, 1);
        subOps->addWidget(calibDlgBtn_, 1);
        sideV->addLayout(subOps);
    }

    addDividerH();

    // 分组 3：当前结果指标（从底部横条迁入，左栏饱满、右侧画布满高）
    {
        addSectionTitle(QStringLiteral(u"运行结果"));

        auto* metricGrid = new QGridLayout();
        metricGrid->setHorizontalSpacing(6);
        metricGrid->setVerticalSpacing(6);

        auto makeMetricTile = [&](const QString& title, const QString& color, QLabel*& valOut) {
            auto* tile = new QFrame(sidePanel);
            tile->setStyleSheet(QStringLiteral(
                u".QFrame { background-color: #F9FAFB; border: 1px solid #ECEEF2; border-radius: 6px; }"));
            auto* v = new QVBoxLayout(tile);
            v->setContentsMargins(8, 5, 8, 5);
            v->setSpacing(1);
            auto* k = new QLabel(title, tile);
            k->setProperty("class", "sumKey");
            valOut = new QLabel(QStringLiteral(u"--"), tile);
            valOut->setProperty("class", "sumVal");
            valOut->setStyleSheet(QStringLiteral(u"font-size: 12.5px; color: %1;").arg(color));
            v->addWidget(k);
            v->addWidget(valOut);
            return tile;
        };

        metricGrid->addWidget(makeMetricTile(QStringLiteral(u"有效像素"),   QStringLiteral(u"#1677FF"), sumValidRatio_), 0, 0);
        metricGrid->addWidget(makeMetricTile(QStringLiteral(u"深度中位数"), QStringLiteral(u"#111827"), sumMedianDepth_), 0, 1);
        metricGrid->addWidget(makeMetricTile(QStringLiteral(u"耗时"),       QStringLiteral(u"#4B5563"), sumElapsed_), 0, 2);
        metricGrid->addWidget(makeMetricTile(QStringLiteral(u"分辨率"),     QStringLiteral(u"#111827"), sumResolution_), 1, 0, 1, 3);
        sideV->addLayout(metricGrid);
    }

    sideV->addStretch();

    // 侧边栏底部操作反馈（仅在执行操作后显示，空闲时隐藏避免与顶部标定状态重复）
    statusLabel_ = new QLabel(sidePanel);
    statusLabel_->setWordWrap(true);
    statusLabel_->setStyleSheet(QStringLiteral(
        u"background-color: #F9FAFB; color: #4B5563; border: 1px solid #E5E7EB;"
        u"border-radius: 6px; padding: 6px 8px; font-size: 11.5px;"));
    statusLabel_->hide();
    sideV->addWidget(statusLabel_);

    shell->addWidget(sidePanel);

    // -------------------- 2. 右侧主工作区（视图画布 + 底部清爽指标条） --------------------
    auto* rightCol = new QVBoxLayout();
    rightCol->setSpacing(10);

    // 错误横幅（仅出错时显示）
    errorBanner_ = new QLabel(root);
    errorBanner_->setWordWrap(true);
    errorBanner_->setProperty("class", "errorBanner");
    errorBanner_->hide();
    rightCol->addWidget(errorBanner_);

    // 中央主视图（深度图自带竖向 Turbo 色标图例）
    imageTabs_ = new QTabWidget(root);

    auto* depthPage = new QWidget(imageTabs_);
    auto* depthPageV = new QVBoxLayout(depthPage);
    depthPageV->setContentsMargins(0, 0, 0, 0);
    depthPageV->setSpacing(6);

    auto* depthPageLayout = new QHBoxLayout();
    depthPageLayout->setContentsMargins(0, 0, 0, 0);
    depthPageLayout->setSpacing(8);

    depthView_ = new ImageViewWidget(depthPage, QStringLiteral(u"点击左侧“运行双目匹配”生成深度图"));
    depthView_->setPixelInteractionEnabled(true);
    depthPageLayout->addWidget(depthView_, 1);

    // 竖向 Turbo 深度色标图例（上暖近、下冷远）
    auto* legendCard = new QFrame(depthPage);
    legendCard->setObjectName(QStringLiteral(u"depthLegendCard"));
    legendCard->setFixedWidth(62);
    auto* legV = new QVBoxLayout(legendCard);
    legV->setContentsMargins(5, 10, 5, 10);
    legV->setSpacing(4);

    auto makeLegendTick = [&](const QString& text, const char* colorHex) {
        auto* lbl = new QLabel(text, legendCard);
        lbl->setAlignment(Qt::AlignCenter);
        lbl->setStyleSheet(QStringLiteral(
            u"color: %1; font-family: \"Consolas\", \"Microsoft YaHei UI\", sans-serif;"
            u"font-size: 11px; font-weight: 600;").arg(QString::fromLatin1(colorHex)));
        return lbl;
    };

    auto* nearTag = makeLegendTick(QStringLiteral(u"近"), "#6B7280");
    depthLegendNear_ = makeLegendTick(QStringLiteral(u"--"), "#111827");
    depthLegendFar_  = makeLegendTick(QStringLiteral(u"--"), "#111827");
    auto* farTag = makeLegendTick(QStringLiteral(u"远"), "#6B7280");

    cv::Mat ramp(256, 1, CV_8UC1);
    for (int r = 0; r < 256; ++r) {
        ramp.at<uchar>(r, 0) = static_cast<uchar>(255 - r);
    }
    cv::Mat rampBgr;
    cv::applyColorMap(ramp, rampBgr, cv::COLORMAP_TURBO);

    auto* barWrap = new QHBoxLayout();
    barWrap->setContentsMargins(0, 4, 0, 4);
    auto* colorBar = new QLabel(legendCard);
    colorBar->setFixedWidth(12);
    colorBar->setMinimumHeight(140);
    colorBar->setScaledContents(true);
    colorBar->setPixmap(ImageViewWidget::matBgrToPixmap(rampBgr));
    colorBar->setStyleSheet(QStringLiteral(u"border: 1px solid #D1D5DB; border-radius: 2px;"));
    barWrap->addStretch();
    barWrap->addWidget(colorBar);
    barWrap->addStretch();

    legV->addWidget(nearTag);
    legV->addWidget(depthLegendNear_);
    legV->addLayout(barWrap, 1);
    legV->addWidget(depthLegendFar_);
    legV->addWidget(farTag);
    depthPageLayout->addWidget(legendCard);
    depthPageV->addLayout(depthPageLayout, 1);

    measureBar_ = new QLabel(QStringLiteral(u"鼠标悬停深度图查看 3D 坐标 | 左键点两点测距 | 右键清除"), depthPage);
    measureBar_->setStyleSheet(QStringLiteral(
        u"background-color: #F9FAFB; color: #374151; border: 1px solid #E5E7EB;"
        u"border-radius: 6px; padding: 4px 10px; font-family: \"Consolas\", \"Microsoft YaHei UI\", sans-serif;"
        u"font-size: 11.5px;"));
    depthPageV->addWidget(measureBar_);

    auto* cloudPage = new QWidget(imageTabs_);
    auto* cloudPageV = new QVBoxLayout(cloudPage);
    cloudPageV->setContentsMargins(0, 0, 0, 0);
    cloudPageV->setSpacing(6);

    cloudView_ = new PointCloudWidget(cloudPage);
    cloudPageV->addWidget(cloudView_, 1);

    auto* cloudCtrlRow = new QHBoxLayout();
    cloudCtrlRow->setContentsMargins(0, 0, 0, 0);
    cloudCtrlRow->setSpacing(8);
    cloudBar_ = new QLabel(QStringLiteral(u"左键旋转 | 右键/中键平移 | 滚轮缩放 | 双击复位"), cloudPage);
    cloudBar_->setStyleSheet(QStringLiteral(
        u"background-color: #F9FAFB; color: #374151; border: 1px solid #E5E7EB;"
        u"border-radius: 6px; padding: 4px 10px; font-family: \"Consolas\", \"Microsoft YaHei UI\", sans-serif;"
        u"font-size: 11.5px;"));
    auto* ptSizeLbl = new QLabel(QStringLiteral(u"点大小"), cloudPage);
    auto* ptSizeSpin = new QSpinBox(cloudPage);
    ptSizeSpin->setRange(1, 8);
    ptSizeSpin->setValue(2);
    ptSizeSpin->setFixedHeight(26);
    ptSizeSpin->setMinimumWidth(56);
    auto* resetViewBtn = makeBtn(QStringLiteral(u"复位视角"), "secBtn", cloudPage, 26);

    cloudCtrlRow->addWidget(cloudBar_, 1);
    cloudCtrlRow->addWidget(ptSizeLbl);
    cloudCtrlRow->addWidget(ptSizeSpin);
    cloudCtrlRow->addWidget(resetViewBtn);
    cloudPageV->addLayout(cloudCtrlRow);

    connect(ptSizeSpin, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int val) { cloudView_->setPointSize(static_cast<float>(val)); });
    connect(resetViewBtn, &QPushButton::clicked, cloudView_, &PointCloudWidget::resetView);

    imageTabs_->addTab(depthPage, QStringLiteral(u"深度图（自动色标）"));
    imageTabs_->addTab(cloudPage, QStringLiteral(u"3D 点云"));
    rightCol->addWidget(imageTabs_, 1);

    shell->addLayout(rightCol, 1);

    // 信号连接
    connect(datasetCombo_, qOverload<int>(&QComboBox::currentIndexChanged),
            this, &MainWindow::onDatasetChanged);
    connect(calibBtn_, &QPushButton::clicked, this, &MainWindow::onCalibrateClicked);
    connect(runBtn_, &QPushButton::clicked, this, &MainWindow::onRunClicked);
    connect(openPairBtn_, &QPushButton::clicked, this, &MainWindow::onOpenPairClicked);
    connect(deletePairBtn_, &QPushButton::clicked, this, &MainWindow::onDeletePairClicked);
    connect(exportBtn_, &QPushButton::clicked, this, &MainWindow::onExportClicked);
    connect(openCloudBtn_, &QPushButton::clicked, this, &MainWindow::onOpenCloudClicked);
    connect(settingsBtn_, &QPushButton::clicked, this, &MainWindow::onOpenSettingsClicked);
    connect(calibDlgBtn_, &QPushButton::clicked, this, &MainWindow::onShowCalibDialogClicked);
    connect(rectDlgBtn_, &QPushButton::clicked, this, &MainWindow::onShowRectDialogClicked);
    connect(cameraDlgBtn_, &QPushButton::clicked, this, &MainWindow::onShowCameraDialogClicked);
    connect(depthView_, &ImageViewWidget::pixelHovered, this, &MainWindow::onDepthPixelHovered);
    connect(depthView_, &ImageViewWidget::pixelLeft,    this, &MainWindow::onDepthPixelLeft);
    connect(depthView_, &ImageViewWidget::pixelClicked, this, &MainWindow::onDepthPixelClicked);
    connect(algoCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
        const bool isSgbm = (algoCombo_->currentData().toInt() == static_cast<int>(StereoAlgorithm::SGBM));
        wlsCheck_->setEnabled(isSgbm);
        cfg_ = buildConfigFromUi();
        cfg_.saveToFile(cfg_.configPath());
    });
    connect(wlsCheck_, &QCheckBox::clicked, this, [this](bool) {
        cfg_ = buildConfigFromUi();
        cfg_.saveToFile(cfg_.configPath());
    });
    connect(laserRoiCheck_, &QCheckBox::clicked, this, [this](bool) {
        cfg_ = buildConfigFromUi();
        cfg_.saveToFile(cfg_.configPath());
    });
    connect(pairSpin_, qOverload<int>(&QSpinBox::valueChanged), this, [this](int) {
        if (useCustomPair_) {
            useCustomPair_ = false;
            sourceBadge_->hide();
        }
        updatePairPreview();
    });
}

void MainWindow::applyConfigToUi(const AppConfig& cfg) {
    {
        const QSignalBlocker blockDs(datasetCombo_);
        const int dsIdx = datasetCombo_->findData(QString::fromStdString(cfg.datasetDir));
        datasetCombo_->setCurrentIndex(dsIdx >= 0 ? dsIdx : 0);
    }
    pairSpin_->setValue(std::clamp(cfg.testPairIndex + 1, pairSpin_->minimum(), pairSpin_->maximum()));
    {
        const QSignalBlocker blockAlgo(algoCombo_);
        const int algoIdx = algoCombo_->findData(static_cast<int>(cfg.matcher.algorithm));
        algoCombo_->setCurrentIndex(algoIdx >= 0 ? algoIdx : 0);
    }
    wlsCheck_->setChecked(cfg.matcher.useWlsFilter);
    wlsCheck_->setEnabled(cfg.matcher.algorithm == StereoAlgorithm::SGBM);
    laserRoiCheck_->setChecked(cfg.matcher.autoLaserRoi);

    imageTabs_->setTabText(
        0, cfg.autoDepthRange
            ? QStringLiteral(u"深度图（自动色标）")
            : QStringLiteral(u"深度图（%1~%2 m）").arg(cfg.depthNearM, 0, 'f', 2).arg(cfg.depthFarM, 0, 'f', 2));
}

AppConfig MainWindow::buildConfigFromUi() const {
    AppConfig cfg = cfg_;
    cfg.datasetDir             = datasetCombo_->currentData().toString().toStdString();
    cfg.testPairIndex          = pairSpin_->value() - 1;
    const int algoInt = algoCombo_->currentData().toInt();
    if (algoInt == static_cast<int>(StereoAlgorithm::PatchMatch)) {
        cfg.matcher.algorithm = StereoAlgorithm::PatchMatch;
    } else if (algoInt == static_cast<int>(StereoAlgorithm::Hybrid)) {
        cfg.matcher.algorithm = StereoAlgorithm::Hybrid;
    } else {
        cfg.matcher.algorithm = StereoAlgorithm::SGBM;
    }
    cfg.matcher.useWlsFilter   = wlsCheck_->isChecked();
    cfg.matcher.autoLaserRoi   = laserRoiCheck_->isChecked();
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

void MainWindow::updatePairPreview() {
    if (!pairThumbLabel_) {
        return;
    }

    std::string imgPath;
    bool canDelete = false;
    if (useCustomPair_) {
        imgPath = customLeftPath_;
    } else {
        const std::vector<std::string> lefts = listImages(cfg_.testDirLeft());
        const std::vector<std::string> rights = listImages(cfg_.testDirRight());
        const int pairCount = static_cast<int>(std::min(lefts.size(), rights.size()));
        if (!lefts.empty()) {
            const int idx = std::clamp(pairSpin_->value() - 1, 0, static_cast<int>(lefts.size()) - 1);
            imgPath = lefts[idx];
        }
        canDelete = !isRunning_ && pairCount > 0;
    }
    if (deletePairBtn_) {
        deletePairBtn_->setEnabled(canDelete);
    }

    if (imgPath.empty()) {
        pairThumbLabel_->setPixmap(QPixmap());
        pairThumbLabel_->setText(QStringLiteral(u"当前目录暂无测试图"));
        pairThumbLabel_->setToolTip(QString());
        return;
    }

    const QString qPath = QString::fromLocal8Bit(imgPath.c_str());
    QImageReader reader(qPath);
    reader.setAutoTransform(true);
    const QSize origSize = reader.size();
    const qreal dpr = std::max<qreal>(1.0, devicePixelRatioF());
    const QSize boxPx(
        static_cast<int>(std::lround(248 * dpr)),
        static_cast<int>(std::lround(std::max(60, pairThumbLabel_->height() - 6) * dpr)));
    if (origSize.isValid()) {
        reader.setScaledSize(origSize.scaled(boxPx, Qt::KeepAspectRatio));
    }

    const QImage img = reader.read();
    if (img.isNull()) {
        pairThumbLabel_->setPixmap(QPixmap());
        pairThumbLabel_->setText(QStringLiteral(u"预览图加载失败"));
        return;
    }

    QPixmap pm = QPixmap::fromImage(img);
    if (pm.width() > boxPx.width() || pm.height() > boxPx.height()) {
        pm = pm.scaled(boxPx, Qt::KeepAspectRatio, Qt::SmoothTransformation);
    }
    pm.setDevicePixelRatio(dpr);
    pairThumbLabel_->setText(QString());
    pairThumbLabel_->setPixmap(pm);
    pairThumbLabel_->setToolTip(QFileInfo(qPath).fileName());
}

void MainWindow::updateDepthLegend(float nearM, float farM, bool valid) {
    if (!depthLegendNear_ || !depthLegendFar_) {
        return;
    }
    if (!valid || farM <= nearM) {
        depthLegendNear_->setText(QStringLiteral(u"--"));
        depthLegendFar_->setText(QStringLiteral(u"--"));
        return;
    }
    auto fmt = [&](float meters) {
        return (farM < 1.0f)
            ? QStringLiteral(u"%1cm").arg(meters * 100.0f, 0, 'f', 1)
            : QStringLiteral(u"%1m").arg(meters, 0, 'f', 2);
    };
    depthLegendNear_->setText(fmt(nearM));
    depthLegendFar_->setText(fmt(farM));
}

void MainWindow::updateCalibStatusUi() {
    if (pipeline_.hasCalibration()) {
        const StereoCalibData& c = pipeline_.currentCalibration();
        QString badge = QStringLiteral(u"已标定 · RMS %1 px").arg(c.stereoRms, 0, 'f', 2);
        if (c.isConvergent) {
            badge += QStringLiteral(u" · %1°").arg(c.convergenceAngleDeg, 0, 'f', 1);
        }
        calibStatusBadge_->setText(badge);
        calibStatusBadge_->setStyleSheet(QStringLiteral(
            u"background-color: #ECFDF5; color: #047857; border: 1px solid #A7F3D0;"
            u"border-radius: 6px; padding: 5px 8px; font-size: 11px; font-weight: 600;"));
        if (calibDialog_ && calibDialog_->isVisible()) {
            calibDialog_->updateCalibData(c);
        }
    } else {
        calibStatusBadge_->setText(QStringLiteral(u"未标定，请先点击“双目标定”"));
        calibStatusBadge_->setStyleSheet(QStringLiteral(
            u"background-color: #FFFBEB; color: #B45309; border: 1px solid #FDE68A;"
            u"border-radius: 6px; padding: 5px 8px; font-size: 11px; font-weight: 600;"));
        if (calibDialog_ && calibDialog_->isVisible()) {
            calibDialog_->updateCalibData(StereoCalibData{});
        }
    }
}

void MainWindow::setBusy(bool busy) {
    isRunning_ = busy;
    datasetCombo_->setEnabled(!busy);
    pairSpin_->setEnabled(!busy);
    openPairBtn_->setEnabled(!busy);
    algoCombo_->setEnabled(!busy);
    wlsCheck_->setEnabled(!busy && algoCombo_->currentData().toInt() == static_cast<int>(StereoAlgorithm::SGBM));
    laserRoiCheck_->setEnabled(!busy);
    calibBtn_->setEnabled(!busy);
    calibDlgBtn_->setEnabled(!busy);
    settingsBtn_->setEnabled(!busy);
    runBtn_->setEnabled(!busy);
    exportBtn_->setEnabled(!busy && hasValidFrame_);
    openCloudBtn_->setEnabled(!busy);
    if (deletePairBtn_) {
        const int pairCount = static_cast<int>(std::min(
            listImages(cfg_.testDirLeft()).size(),
            listImages(cfg_.testDirRight()).size()));
        deletePairBtn_->setEnabled(!busy && !useCustomPair_ && pairCount > 0);
    }
}

void MainWindow::showStatus(const QString& text) {
    if (text.isEmpty()) {
        statusLabel_->hide();
    } else {
        statusLabel_->setText(text);
        statusLabel_->show();
    }
}

void MainWindow::reloadDatasetState() {
    refreshTestPairRange();
    if (!useCustomPair_) {
        sourceBadge_->hide();
    }

    StereoCalibData loaded;
    std::string err;
    if (!pipeline_.loadCalibration(cfg_.calibCachePath(), loaded, err)) {
        pipeline_.clearCalibration();
    }
    statusLabel_->hide();
    errorBanner_->hide();
    updateCalibStatusUi();
    updatePairPreview();
}

void MainWindow::resetFrameState() {
    hasValidFrame_ = false;
    cloudExportedForFrame_ = false;
    lastFrame_ = StereoFrameOutput{};
    exportBtn_->setEnabled(false);
    clearMeasurement();
    depthView_->clearImage(QStringLiteral(u"点击左侧“运行双目匹配”生成深度图"));
    cloudView_->clearCloud();
    updateDepthLegend(0.0f, 0.0f, false);

    sumValidRatio_->setText(QStringLiteral(u"--"));
    sumMedianDepth_->setText(QStringLiteral(u"--"));
    sumResolution_->setText(QStringLiteral(u"--"));
    sumElapsed_->setText(QStringLiteral(u"--"));

    imageTabs_->setTabText(
        0, cfg_.autoDepthRange
            ? QStringLiteral(u"深度图（自动色标）")
            : QStringLiteral(u"深度图（%1~%2 m）").arg(cfg_.depthNearM, 0, 'f', 2).arg(cfg_.depthFarM, 0, 'f', 2));
    imageTabs_->setTabText(1, QStringLiteral(u"3D 点云"));
    cloudBar_->setText(QStringLiteral(u"左键旋转 | 右键/中键平移 | 滚轮缩放 | 双击复位"));
    if (rectDialog_) {
        rectDialog_->setImageBgr(cv::Mat(), QString());
    }
}

void MainWindow::onDatasetChanged(int) {
    if (isRunning_) {
        return;
    }
    cfg_.datasetDir = datasetCombo_->currentData().toString().toStdString();
    useCustomPair_ = false;
    cfg_.saveToFile(cfg_.configPath());
    resetFrameState();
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
                showStatus(QStringLiteral(u"标定完成并设为默认（B=%1 cm，RMS=%2 px）")
                    .arg(calib.baselineM * 100.0, 0, 'f', 2)
                    .arg(calib.stereoRms, 0, 'f', 3));
            });
    dlg.exec();
}

void MainWindow::onRunClicked() {
    if (isRunning_) {
        return;
    }

    // 规范化界面参数并自动持久化到 config.yml
    const AppConfig runCfg = buildConfigFromUi();
    cfg_ = runCfg;
    cfg_.saveToFile(cfg_.configPath());

    // 标定与匹配彻底分离：若当前数据源尚未标定，直接提示并引导打开标定弹窗
    if (!pipeline_.hasCalibration()) {
        StereoCalibData loaded;
        std::string loadErr;
        if (!pipeline_.loadCalibration(cfg_.calibCachePath(), loaded, loadErr)) {
            updateCalibStatusUi();
            errorBanner_->setText(QStringLiteral(u"当前数据源尚未完成双目标定，无法执行立体匹配。"));
            errorBanner_->show();
            showStatus(QStringLiteral(u"请先完成双目标定"));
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

    setBusy(true);
    errorBanner_->hide();
    showStatus(QStringLiteral(u"正在计算中，请稍候..."));

    const bool customMode = useCustomPair_;
    const std::string pathL = customLeftPath_;
    const std::string pathR = customRightPath_;

    QPointer<MainWindow> self(this);
    workerThread_ = std::thread([this, self, runCfg, customMode, pathL, pathR]() {
        RunResult res;
        res.usedAutoLaserRoi = runCfg.matcher.autoLaserRoi;
        std::string errorMsg;

        try {
            if (customMode) {
                const cv::Mat rawL = cv::imread(pathL);
                const cv::Mat rawR = cv::imread(pathR);
                if (rawL.empty() || rawR.empty()) {
                    res.errorMsg = QStringLiteral(u"自定义左右图读取失败，请重新选择图片");
                } else {
                    const std::string pairName =
                        fs::path(pathL).filename().string() + " <-> " +
                        fs::path(pathR).filename().string();
                    res.ok = pipeline_.processPair(rawL, rawR, runCfg, pairName, res.frame, errorMsg, false);
                }
            } else {
                res.ok = pipeline_.processTestPair(runCfg, res.frame, errorMsg, false);
            }
        } catch (const std::exception& e) {
            res.ok = false;
            res.errorMsg = QString::fromLocal8Bit(e.what());
        } catch (...) {
            res.ok = false;
            res.errorMsg = QStringLiteral(u"立体匹配过程发生未知异常");
        }

        if (!res.ok && res.errorMsg.isEmpty()) {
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
    if (!res.ok) {
        setBusy(false);
        showStatus(QStringLiteral(u"运行失败"));
        errorBanner_->setText(res.errorMsg);
        errorBanner_->show();
        return;
    }

    lastFrame_ = res.frame;
    hasValidFrame_ = true;
    cloudExportedForFrame_ = false;
    setBusy(false);
    clearMeasurement();

    depthView_->setMatBgr(lastFrame_.depthColorBgr);
    updateDepthLegend(lastFrame_.usedDepthNearM, lastFrame_.usedDepthFarM, true);
    const int depthPrec = (lastFrame_.usedDepthFarM < 2.0f) ? 2 : 1;
    imageTabs_->setTabText(
        0, lastFrame_.usedAutoDepthRange
            ? QStringLiteral(u"深度图（自动 %1~%2 m）")
                  .arg(lastFrame_.usedDepthNearM, 0, 'f', depthPrec)
                  .arg(lastFrame_.usedDepthFarM, 0, 'f', depthPrec)
            : QStringLiteral(u"深度图（%1~%2 m）")
                  .arg(lastFrame_.usedDepthNearM, 0, 'f', depthPrec)
                  .arg(lastFrame_.usedDepthFarM, 0, 'f', depthPrec));

    const float maxCloudM = (cfg_.autoMaxCloudDepth && lastFrame_.autoMaxCloudDepthM > 0.0f)
        ? lastFrame_.autoMaxCloudDepthM
        : cfg_.maxCloudDepthM;
    const size_t cloudPts = cloudView_->setPointCloud(
        lastFrame_.stereo.points3D,
        lastFrame_.rectSmallL,
        maxCloudM,
        cfg_.plyStride,
        cfg_.plyEdgeJumpPct);
    imageTabs_->setTabText(1, QStringLiteral(u"3D 点云（%1 点）").arg(static_cast<qulonglong>(cloudPts)));
    cloudBar_->setText(QStringLiteral(u"共 %1 点 | 最大深度 %2 m | 左键旋转 · 右键/中键平移 · 滚轮缩放 · 双击复位")
        .arg(static_cast<qulonglong>(cloudPts))
        .arg(maxCloudM, 0, 'f', 2));

    sumValidRatio_->setText(QStringLiteral(u"%1 %").arg(lastFrame_.stereo.validRatioPct, 0, 'f', 1));
    sumMedianDepth_->setText(QStringLiteral(u"%1 m").arg(lastFrame_.stereo.medianDepthM, 0, 'f', 2));
    sumResolution_->setText(QStringLiteral(u"%1×%2 → %3×%4")
        .arg(lastFrame_.rawSize.width).arg(lastFrame_.rawSize.height)
        .arg(lastFrame_.procSize.width).arg(lastFrame_.procSize.height));
    sumElapsed_->setText(QStringLiteral(u"%1 秒").arg(lastFrame_.elapsedSec, 0, 'f', 2));

    const QString algoTag = (lastFrame_.stereo.usedAlgorithm == StereoAlgorithm::Hybrid)
        ? QStringLiteral(u"混合")
        : (lastFrame_.stereo.usedAlgorithm == StereoAlgorithm::PatchMatch
               ? QStringLiteral(u"PatchMatch")
               : (lastFrame_.stereo.usedWls ? QStringLiteral(u"SGBM+WLS") : QStringLiteral(u"SGBM")));
    const QString roiSuffix = !lastFrame_.stereo.roiRect.empty()
        ? QStringLiteral(u" | 激光区 %1×%2")
              .arg(lastFrame_.stereo.roiRect.width)
              .arg(lastFrame_.stereo.roiRect.height)
        : (res.usedAutoLaserRoi ? QStringLiteral(u" | 未检出绿激光") : QString());
    showStatus(QStringLiteral(u"完成：%1（%2 | %3 秒 | 视差 [%4, %5)%6）")
        .arg(QString::fromLocal8Bit(lastFrame_.pairName.c_str()))
        .arg(algoTag)
        .arg(lastFrame_.elapsedSec, 0, 'f', 2)
        .arg(lastFrame_.stereo.usedMinDisp)
        .arg(lastFrame_.stereo.usedMinDisp + lastFrame_.stereo.usedNumDisp)
        .arg(roiSuffix));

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
    sourceBadge_->show();
    updatePairPreview();

    onRunClicked();
}

void MainWindow::onDeletePairClicked() {
    if (isRunning_ || useCustomPair_) {
        return;
    }

    const std::vector<std::string> lefts = listImages(cfg_.testDirLeft());
    const std::vector<std::string> rights = listImages(cfg_.testDirRight());
    if (lefts.size() != rights.size()) {
        errorBanner_->setText(QStringLiteral(u"左右测试图数量不一致（左 %1 张，右 %2 张），为防止错删已暂停删除，请先核对目录配对")
            .arg(static_cast<qulonglong>(lefts.size()))
            .arg(static_cast<qulonglong>(rights.size())));
        errorBanner_->show();
        return;
    }
    const int pairCount = static_cast<int>(lefts.size());
    if (pairCount <= 0) {
        return;
    }

    const int idx = std::clamp(pairSpin_->value() - 1, 0, pairCount - 1);
    const QString pathL = QString::fromLocal8Bit(lefts[idx].c_str());
    const QString pathR = QString::fromLocal8Bit(rights[idx].c_str());
    const QString nameL = QFileInfo(pathL).fileName();
    const QString nameR = QFileInfo(pathR).fileName();

    const auto reply = QMessageBox::question(
        this,
        QStringLiteral(u"删除测试图对"),
        QStringLiteral(u"确认将第 %1 对图片移入回收站？\n\n左图：%2\n右图：%3")
            .arg(idx + 1).arg(nameL).arg(nameR),
        QMessageBox::Yes | QMessageBox::No,
        QMessageBox::No);
    if (reply != QMessageBox::Yes) {
        return;
    }

    QString trashPathL;
    const bool okL = QFile::moveToTrash(pathL, &trashPathL);
    bool okR = false;
    bool restoredL = false;
    if (okL) {
        okR = QFile::moveToTrash(pathR);
        if (!okR && !trashPathL.isEmpty()) {
            // 若右图移入回收站失败，尽量把左图还原，避免打乱后续图对的左右下标配对
            restoredL = QFile::rename(trashPathL, pathL);
        }
    }

    resetFrameState();
    refreshTestPairRange();
    cfg_.testPairIndex = pairSpin_->value() - 1;
    cfg_.saveToFile(cfg_.configPath());
    updatePairPreview();

    if (okL && okR) {
        errorBanner_->hide();
        showStatus(QStringLiteral(u"已移入回收站：%1").arg(nameL));
    } else if (!okL) {
        errorBanner_->setText(QStringLiteral(u"左图 %1 移入回收站失败（可能被其他程序占用），未删除右图").arg(nameL));
        errorBanner_->show();
    } else if (restoredL) {
        errorBanner_->setText(QStringLiteral(u"右图 %1 移入回收站失败（可能被其他程序占用），已自动还原左图以保持配对一致").arg(nameR));
        errorBanner_->show();
    } else {
        errorBanner_->setText(QStringLiteral(u"左图 %1 已移入回收站但右图 %2 删除失败，左右目录配对已错位！请立即从回收站还原左图或手动删除对应右图")
            .arg(nameL).arg(nameR));
        errorBanner_->show();
    }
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
        showStatus(QStringLiteral(u"导出失败"));
        return;
    }

    cloudExportedForFrame_ = true;
    errorBanner_->hide();
    showStatus(QStringLiteral(u"已导出图片与点云（%1 点）到 out/")
        .arg(static_cast<qulonglong>(cloudCount)));
}

void MainWindow::onOpenCloudClicked() {
    if (isRunning_) {
        return;
    }

    const fs::path outDir(cfg_.outDir());
    const fs::path plyPath = outDir / "cloud.ply";

    // 若刚跑完新的一帧尚未导出，先直接写出最新点云再打开，免去重复点击
    if (hasValidFrame_ && !cloudExportedForFrame_) {
        std::error_code ec;
        fs::create_directories(outDir, ec);
        const float maxCloudM = (cfg_.autoMaxCloudDepth && lastFrame_.autoMaxCloudDepthM > 0.0f)
            ? lastFrame_.autoMaxCloudDepthM
            : cfg_.maxCloudDepthM;
        const size_t cloudCount = pipeline_.visualizer().savePly(
            plyPath.string(),
            lastFrame_.stereo.points3D,
            lastFrame_.rectSmallL,
            maxCloudM,
            cfg_.plyStride,
            cfg_.plyEdgeJumpPct);
        if (cloudCount == 0) {
            errorBanner_->setText(QStringLiteral(u"当前结果未生成有效点云，无法打开"));
            errorBanner_->show();
            return;
        }
        cloudExportedForFrame_ = true;
    }

    if (!fs::exists(plyPath)) {
        errorBanner_->setText(QStringLiteral(u"尚未生成点云文件（out/cloud.ply），请先运行双目匹配"));
        errorBanner_->show();
        return;
    }

    const QString plyQPath = QString::fromLocal8Bit(plyPath.string().c_str());
    if (!QDesktopServices::openUrl(QUrl::fromLocalFile(plyQPath))) {
        errorBanner_->setText(QStringLiteral(u"无法调用系统默认程序打开点云，请确认已为 .ply 关联查看器：%1").arg(plyQPath));
        errorBanner_->show();
        return;
    }

    errorBanner_->hide();
    showStatus(QStringLiteral(u"已调用系统默认程序打开 out/cloud.ply"));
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
    showStatus(QStringLiteral(u"已更新并保存参数到 config.yml"));
    if (hasValidFrame_ && pipeline_.hasCalibration()) {
        onRunClicked();
    }
}

void MainWindow::onShowCalibDialogClicked() {
    if (isRunning_) {
        return;
    }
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
    if (!isMvCameraRuntimeAvailable()) {
        QMessageBox::information(
            this,
            QStringLiteral(u"未检测到海康 MVS 运行库"),
            QStringLiteral(u"当前电脑未安装海康 MVS 运行库（MvCameraControl.dll），暂无法连接实体相机。\n\n"
                           u"离线双目标定、立体匹配、测距与 3D 点云预览均可正常使用；\n"
                           u"后续需要连接海康双目工业相机时，安装海康官方 MVS 客户端并重启软件即可。"));
        return;
    }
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
                        updatePairPreview();
                    }
                });
    }
    cameraDialog_->show();
    cameraDialog_->raise();
    cameraDialog_->activateWindow();
}

namespace {

QString formatDistance3D(double distM) {
    if (distM < 1.0) {
        return QStringLiteral(u"%1 mm").arg(distM * 1000.0, 0, 'f', 1);
    }
    return QStringLiteral(u"%1 m").arg(distM, 0, 'f', 3);
}

QString formatPoint3D(const cv::Vec3f& pt) {
    if (std::abs(pt[2]) < 1.0f) {
        return QStringLiteral(u"X=%1, Y=%2, Z=%3 mm")
            .arg(pt[0] * 1000.0f, 0, 'f', 1)
            .arg(pt[1] * 1000.0f, 0, 'f', 1)
            .arg(pt[2] * 1000.0f, 0, 'f', 1);
    }
    return QStringLiteral(u"X=%1, Y=%2, Z=%3 m")
        .arg(pt[0], 0, 'f', 3)
        .arg(pt[1], 0, 'f', 3)
        .arg(pt[2], 0, 'f', 3);
}

}  // namespace

void MainWindow::clearMeasurement() {
    measureImgPts_.clear();
    measure3DPts_.clear();
    if (depthView_) {
        depthView_->clearMeasureOverlay();
    }
    updateMeasureBar();
}

void MainWindow::updateMeasureBar(const QString& hoverSuffix) {
    if (!measureBar_) {
        return;
    }
    QString prefix;
    if (measure3DPts_.size() == 1) {
        prefix = QStringLiteral(u"[测距] 已选起点 A (%1)，左键选终点 B / 右键清除")
            .arg(formatPoint3D(measure3DPts_[0]));
    } else if (measure3DPts_.size() >= 2) {
        const cv::Vec3f d = measure3DPts_[1] - measure3DPts_[0];
        const double dist = cv::norm(d);
        prefix = QStringLiteral(u"[测距] 空间距离 %1（ΔX=%2, ΔY=%3, ΔZ=%4）| 右键清除")
            .arg(formatDistance3D(dist))
            .arg(formatDistance3D(std::abs(d[0])))
            .arg(formatDistance3D(std::abs(d[1])))
            .arg(formatDistance3D(std::abs(d[2])));
    }

    if (prefix.isEmpty() && hoverSuffix.isEmpty()) {
        measureBar_->setText(QStringLiteral(u"鼠标悬停深度图查看 3D 坐标 | 左键点两点测距 | 右键清除"));
    } else if (prefix.isEmpty()) {
        measureBar_->setText(hoverSuffix);
    } else if (hoverSuffix.isEmpty()) {
        measureBar_->setText(prefix);
    } else {
        measureBar_->setText(prefix + QStringLiteral(u"   |   ") + hoverSuffix);
    }
}

void MainWindow::onDepthPixelHovered(int x, int y) {
    if (!hasValidFrame_ || lastFrame_.stereo.points3D.empty()) {
        return;
    }
    const cv::Point off = lastFrame_.stereo.roiRect.empty()
        ? cv::Point(0, 0) : lastFrame_.stereo.roiRect.tl();
    const int sx = x + off.x;
    const int sy = y + off.y;
    if (sy < 0 || sy >= lastFrame_.stereo.points3D.rows ||
        sx < 0 || sx >= lastFrame_.stereo.points3D.cols) {
        return;
    }
    const cv::Vec3f pt = lastFrame_.stereo.points3D.at<cv::Vec3f>(sy, sx);
    if (pt[2] > 0.0f && std::isfinite(pt[2])) {
        QString hoverText = QStringLiteral(u"像素 (%1, %2)  %3")
            .arg(sx).arg(sy).arg(formatPoint3D(pt));
        if (measure3DPts_.size() == 1) {
            const double dist = cv::norm(pt - measure3DPts_[0]);
            hoverText = QStringLiteral(u"实时距离 %1  |  ").arg(formatDistance3D(dist)) + hoverText;
        }
        updateMeasureBar(hoverText);
    } else {
        updateMeasureBar(QStringLiteral(u"像素 (%1, %2)  无有效深度").arg(sx).arg(sy));
    }
}

void MainWindow::onDepthPixelLeft() {
    updateMeasureBar();
}

void MainWindow::onDepthPixelClicked(int x, int y, Qt::MouseButton button) {
    if (button == Qt::RightButton) {
        clearMeasurement();
        return;
    }
    if (button != Qt::LeftButton || !hasValidFrame_ || lastFrame_.stereo.points3D.empty()) {
        return;
    }
    const cv::Point off = lastFrame_.stereo.roiRect.empty()
        ? cv::Point(0, 0) : lastFrame_.stereo.roiRect.tl();
    const int sx = x + off.x;
    const int sy = y + off.y;
    if (sy < 0 || sy >= lastFrame_.stereo.points3D.rows ||
        sx < 0 || sx >= lastFrame_.stereo.points3D.cols) {
        return;
    }

    const cv::Vec3f pt = lastFrame_.stereo.points3D.at<cv::Vec3f>(sy, sx);
    if (!(pt[2] > 0.0f && std::isfinite(pt[2]))) {
        updateMeasureBar(QStringLiteral(u"该像素无有效深度，请点击有颜色的区域"));
        return;
    }

    if (measureImgPts_.size() >= 2) {
        measureImgPts_.clear();
        measure3DPts_.clear();
    }
    measureImgPts_.push_back(QPoint(x, y));
    measure3DPts_.push_back(pt);

    QString overlayLabel;
    if (measure3DPts_.size() == 2) {
        overlayLabel = formatDistance3D(cv::norm(measure3DPts_[1] - measure3DPts_[0]));
    }
    depthView_->setMeasureOverlay(measureImgPts_, overlayLabel);
    updateMeasureBar();
}
