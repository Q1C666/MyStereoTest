// =====================================================================
//  CameraPreviewDialog.cpp —— 海康 MVS 双目相机实时预览非模态弹窗实现
// =====================================================================

#include "CameraPreviewDialog.h"
#include "ImageViewWidget.h"

#include <opencv2/imgcodecs.hpp>

#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QMetaObject>
#include <QPixmap>
#include <QPointer>
#include <QPushButton>
#include <QSignalBlocker>
#include <QStyle>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <filesystem>

namespace fs = std::filesystem;

namespace {

QString formatChannelStatus(const MvChannelStats& st) {
    if (!st.lastError.empty()) {
        return QString::fromLocal8Bit(st.lastError.c_str());
    }
    if (st.width <= 0 || st.height <= 0) {
        return QStringLiteral(u"等待首帧图像...");
    }
    QString text = QStringLiteral(u"%1×%2  |  %3 fps  |  帧数: %4  |  丢包: %5")
                       .arg(st.width)
                       .arg(st.height)
                       .arg(st.measuredFps, 0, 'f', 1)
                       .arg(static_cast<qulonglong>(st.frameCount))
                       .arg(static_cast<qulonglong>(st.lostPackets));
    if (st.throwFrames > 0) {
        text += QStringLiteral(u"  |  丢帧: %1").arg(st.throwFrames);
    }
    return text;
}

QPixmap rgbMatToPixmap(const cv::Mat& rgb) {
    if (rgb.empty() || rgb.type() != CV_8UC3) {
        return {};
    }
    const QImage img(rgb.data, rgb.cols, rgb.rows, static_cast<int>(rgb.step), QImage::Format_RGB888);
    return QPixmap::fromImage(img);
}

}  // namespace

CameraPreviewDialog::CameraPreviewDialog(const AppConfig& cfg, QWidget* parent)
    : QDialog(parent), cfg_(cfg) {
    setWindowTitle(QStringLiteral(u"海康 MVS 双目相机实时预览"));
    resize(1340, 800);

    setupUi();

    refreshTimer_ = new QTimer(this);
    refreshTimer_->setInterval(50);
    connect(refreshTimer_, &QTimer::timeout, this, &CameraPreviewDialog::onRefreshTick);

    onRefreshDevicesClicked();
    updateCaptureModeUi();
    updateActionButtonStates();
    updateParamControlsState();
}

CameraPreviewDialog::~CameraPreviewDialog() {
    stopPreview();
    joinSaveThread();
}

void CameraPreviewDialog::joinSaveThread() {
    if (saveThread_.joinable()) {
        saveThread_.join();
    }
}

void CameraPreviewDialog::closeEvent(QCloseEvent* event) {
    stopPreview();
    QDialog::closeEvent(event);
}

void CameraPreviewDialog::setupUi() {
    setStyleSheet(QStringLiteral(uR"(
        QDialog {
            background-color: #F1F5F9;
            font-family: "Microsoft YaHei UI", "Segoe UI", sans-serif;
            color: #1E293B;
        }
        QFrame#camCtrlBar, QFrame.camCard {
            background-color: #FFFFFF;
            border: 1px solid #E2E8F0;
            border-radius: 10px;
        }
        QLabel.camHeader {
            font-size: 13px;
            font-weight: 700;
            color: #0F172A;
        }
        QLabel.camStats {
            font-size: 12px;
            color: #475569;
            font-family: "Consolas", "Microsoft YaHei UI", sans-serif;
        }
        QPushButton#primaryCamBtn {
            background-color: #2563EB;
            color: #FFFFFF;
            font-weight: 600;
            border: none;
            border-radius: 6px;
            padding: 5px 16px;
        }
        QPushButton#primaryCamBtn:hover { background-color: #1D4ED8; }
        QPushButton#primaryCamBtn:disabled { background-color: #93C5FD; }
        QPushButton#primaryCamBtn[streaming="true"] {
            background-color: #DC2626;
        }
        QPushButton#primaryCamBtn[streaming="true"]:hover {
            background-color: #B91C1C;
        }
        QPushButton.secCamBtn {
            background-color: #F8FAFC;
            color: #1E293B;
            border: 1px solid #CBD5E1;
            border-radius: 6px;
            padding: 5px 12px;
            font-weight: 600;
        }
        QPushButton.secCamBtn:hover { background-color: #EFF6FF; border-color: #93C5FD; }
        QPushButton.secCamBtn:disabled { color: #94A3B8; background-color: #F8FAFC; }
    )"));

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(12, 12, 12, 12);
    root->setSpacing(10);

    // -------------------- 顶部双行控制栏 --------------------
    auto* ctrlBar = new QFrame(this);
    ctrlBar->setObjectName(QStringLiteral(u"camCtrlBar"));
    auto* ctrlV = new QVBoxLayout(ctrlBar);
    ctrlV->setContentsMargins(12, 8, 12, 8);
    ctrlV->setSpacing(8);

    auto makeSecBtn = [&](const QString& text) {
        auto* btn = new QPushButton(text, ctrlBar);
        btn->setProperty("class", "secCamBtn");
        btn->setFixedHeight(28);
        return btn;
    };

    // Row 1: 设备选择与启停/抓拍
    auto* row1 = new QHBoxLayout();
    row1->setSpacing(8);

    refreshBtn_ = makeSecBtn(QStringLiteral(u"刷新设备"));

    leftCombo_ = new QComboBox(ctrlBar);
    leftCombo_->setMinimumWidth(200);
    leftCombo_->setFixedHeight(28);

    rightCombo_ = new QComboBox(ctrlBar);
    rightCombo_->setMinimumWidth(200);
    rightCombo_->setFixedHeight(28);

    toggleBtn_ = new QPushButton(QStringLiteral(u"开始预览"), ctrlBar);
    toggleBtn_->setObjectName(QStringLiteral(u"primaryCamBtn"));
    toggleBtn_->setProperty("streaming", false);
    toggleBtn_->setFixedHeight(28);

    captureModeCombo_ = new QComboBox(ctrlBar);
    captureModeCombo_->setFixedHeight(28);
    captureModeCombo_->addItem(QStringLiteral(u"拍摄标定图"), static_cast<int>(CaptureMode::Calibration));
    captureModeCombo_->addItem(QStringLiteral(u"拍摄实物图"), static_cast<int>(CaptureMode::Object));

    saveCaptureBtn_ = makeSecBtn(QStringLiteral(u"保存标定图"));
    saveCaptureBtn_->setEnabled(false);

    captureCountLabel_ = new QLabel(QStringLiteral(u"0 对"), ctrlBar);
    captureCountLabel_->setStyleSheet(QStringLiteral(
        u"background-color: #F1F5F9; color: #334155; border-radius: 6px; padding: 3px 8px; font-size: 11.5px;"));

    row1->addWidget(refreshBtn_);
    row1->addWidget(new QLabel(QStringLiteral(u"左："), ctrlBar));
    row1->addWidget(leftCombo_, 1);
    row1->addWidget(new QLabel(QStringLiteral(u"右："), ctrlBar));
    row1->addWidget(rightCombo_, 1);
    row1->addWidget(toggleBtn_);
    row1->addWidget(captureModeCombo_);
    row1->addWidget(saveCaptureBtn_);
    row1->addWidget(captureCountLabel_);

    // Row 2: 相机参数调节
    auto* row2 = new QHBoxLayout();
    row2->setSpacing(10);

    targetCombo_ = new QComboBox(ctrlBar);
    targetCombo_->setFixedHeight(27);
    targetCombo_->addItem(QStringLiteral(u"同步左右"), static_cast<int>(ParamTarget::Both));
    targetCombo_->addItem(QStringLiteral(u"仅左相机"), static_cast<int>(ParamTarget::LeftOnly));
    targetCombo_->addItem(QStringLiteral(u"仅右相机"), static_cast<int>(ParamTarget::RightOnly));

    fpsSpin_ = new QDoubleSpinBox(ctrlBar);
    fpsSpin_->setRange(0.5, 30.0);
    fpsSpin_->setSingleStep(0.5);
    fpsSpin_->setDecimals(1);
    fpsSpin_->setSuffix(QStringLiteral(u" fps"));
    fpsSpin_->setKeyboardTracking(false);
    fpsSpin_->setFixedHeight(27);
    fpsSpin_->setMinimumWidth(92);
    fpsSpin_->setValue(std::clamp(cfg_.cameraPreviewFps, 0.5, 30.0));

    expAutoCheck_ = new QCheckBox(QStringLiteral(u"自动曝光"), ctrlBar);
    expSpin_ = new QDoubleSpinBox(ctrlBar);
    expSpin_->setRange(10.0, 2000000.0);
    expSpin_->setSingleStep(500.0);
    expSpin_->setDecimals(0);
    expSpin_->setSuffix(QStringLiteral(u" μs"));
    expSpin_->setKeyboardTracking(false);
    expSpin_->setFixedHeight(27);
    expSpin_->setMinimumWidth(116);
    expSpin_->setValue(10000.0);

    gainAutoCheck_ = new QCheckBox(QStringLiteral(u"自动增益"), ctrlBar);
    gainSpin_ = new QDoubleSpinBox(ctrlBar);
    gainSpin_->setRange(0.0, 48.0);
    gainSpin_->setSingleStep(0.5);
    gainSpin_->setDecimals(1);
    gainSpin_->setSuffix(QStringLiteral(u" dB"));
    gainSpin_->setKeyboardTracking(false);
    gainSpin_->setFixedHeight(27);
    gainSpin_->setMinimumWidth(92);
    gainSpin_->setValue(0.0);

    wbBtn_ = makeSecBtn(QStringLiteral(u"一键白平衡"));

    infoLabel_ = new QLabel(QStringLiteral(u"未连接相机"), ctrlBar);
    infoLabel_->setStyleSheet(QStringLiteral(u"color: #475569; font-size: 12px;"));

    row2->addWidget(new QLabel(QStringLiteral(u"调参目标："), ctrlBar));
    row2->addWidget(targetCombo_);
    row2->addWidget(new QLabel(QStringLiteral(u"帧率上限："), ctrlBar));
    row2->addWidget(fpsSpin_);
    row2->addWidget(expAutoCheck_);
    row2->addWidget(new QLabel(QStringLiteral(u"曝光："), ctrlBar));
    row2->addWidget(expSpin_);
    row2->addWidget(gainAutoCheck_);
    row2->addWidget(new QLabel(QStringLiteral(u"增益："), ctrlBar));
    row2->addWidget(gainSpin_);
    row2->addWidget(wbBtn_);
    row2->addStretch();
    row2->addWidget(infoLabel_);

    ctrlV->addLayout(row1);
    ctrlV->addLayout(row2);
    root->addWidget(ctrlBar);

    // -------------------- 错误横幅 --------------------
    errorBanner_ = new QLabel(this);
    errorBanner_->setWordWrap(true);
    errorBanner_->setStyleSheet(QStringLiteral(
        u"background-color: #FEF2F2; color: #B91C1C; border: 1px solid #FECACA;"
        u"border-radius: 8px; padding: 7px 12px; font-size: 12px;"));
    errorBanner_->hide();
    root->addWidget(errorBanner_);

    // -------------------- 中央左右双路预览区 --------------------
    auto* previewRow = new QHBoxLayout();
    previewRow->setSpacing(10);

    auto makeCamCard = [&](const QString& title, ImageViewWidget*& viewOut, QLabel*& statusOut) {
        auto* card = new QFrame(this);
        card->setProperty("class", "camCard");
        auto* cardLayout = new QVBoxLayout(card);
        cardLayout->setContentsMargins(10, 8, 10, 8);
        cardLayout->setSpacing(6);

        auto* header = new QLabel(title, card);
        header->setProperty("class", "camHeader");

        viewOut = new ImageViewWidget(card, QStringLiteral(u"点击“开始预览”查看实时画面"));
        viewOut->setMinimumSize(460, 340);

        statusOut = new QLabel(QStringLiteral(u"未连接"), card);
        statusOut->setProperty("class", "camStats");

        cardLayout->addWidget(header);
        cardLayout->addWidget(viewOut, 1);
        cardLayout->addWidget(statusOut);
        return card;
    };

    previewRow->addWidget(makeCamCard(QStringLiteral(u"左相机"), leftView_, leftStatusLabel_), 1);
    previewRow->addWidget(makeCamCard(QStringLiteral(u"右相机"), rightView_, rightStatusLabel_), 1);
    root->addLayout(previewRow, 1);

    // -------------------- 信号连接 --------------------
    connect(refreshBtn_, &QPushButton::clicked, this, &CameraPreviewDialog::onRefreshDevicesClicked);
    connect(toggleBtn_, &QPushButton::clicked, this, &CameraPreviewDialog::onTogglePreviewClicked);
    connect(captureModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged),
            this, &CameraPreviewDialog::onCaptureModeChanged);
    connect(saveCaptureBtn_, &QPushButton::clicked, this, &CameraPreviewDialog::onSaveCaptureClicked);

    connect(targetCombo_, qOverload<int>(&QComboBox::currentIndexChanged),
            this, &CameraPreviewDialog::onParamTargetChanged);
    connect(fpsSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, &CameraPreviewDialog::onFpsChanged);
    connect(expAutoCheck_, &QCheckBox::toggled,
            this, &CameraPreviewDialog::onExposureAutoChanged);
    connect(expSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, &CameraPreviewDialog::onExposureValueChanged);
    connect(gainAutoCheck_, &QCheckBox::toggled,
            this, &CameraPreviewDialog::onGainAutoChanged);
    connect(gainSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, &CameraPreviewDialog::onGainValueChanged);
    connect(wbBtn_, &QPushButton::clicked, this, &CameraPreviewDialog::onWhiteBalanceClicked);
}

void CameraPreviewDialog::populateDeviceCombos(const QString& preferredLeft,
                                               const QString& preferredRight) {
    const QSignalBlocker blockL(leftCombo_);
    const QSignalBlocker blockR(rightCombo_);

    leftCombo_->clear();
    rightCombo_->clear();

    leftCombo_->addItem(QStringLiteral(u"不使用"), QString());
    rightCombo_->addItem(QStringLiteral(u"不使用"), QString());

    for (const auto& dev : devices_) {
        const QString label = QString::fromLocal8Bit(dev.displayLabel().c_str());
        const QString serial = QString::fromLocal8Bit(dev.serialNumber.c_str());
        leftCombo_->addItem(label, serial);
        rightCombo_->addItem(label, serial);
    }

    auto findBySerial = [](QComboBox* combo, const QString& serial) -> int {
        if (serial.isEmpty()) {
            return -1;
        }
        for (int i = 1; i < combo->count(); ++i) {
            if (combo->itemData(i).toString() == serial) {
                return i;
            }
        }
        return -1;
    };

    int idxL = findBySerial(leftCombo_, preferredLeft);
    int idxR = findBySerial(rightCombo_, preferredRight);

    if (idxL < 0 && idxR < 0 && preferredLeft.isEmpty() && preferredRight.isEmpty()) {
        if (devices_.size() >= 2) {
            idxL = 1;
            idxR = 2;
        } else if (devices_.size() == 1) {
            idxL = 1;
            idxR = 0;
        }
    }

    leftCombo_->setCurrentIndex(idxL >= 0 ? idxL : 0);
    rightCombo_->setCurrentIndex(idxR >= 0 ? idxR : 0);
}

void CameraPreviewDialog::onRefreshDevicesClicked() {
    if (isPreviewing_) {
        return;
    }

    const QString prevLeft = leftCombo_->count() > 1
                                 ? leftCombo_->currentData().toString()
                                 : QString::fromLocal8Bit(cfg_.leftCameraSerial.c_str());
    const QString prevRight = rightCombo_->count() > 1
                                  ? rightCombo_->currentData().toString()
                                  : QString::fromLocal8Bit(cfg_.rightCameraSerial.c_str());

    std::string errMsg;
    if (!enumerateMvDevices(devices_, errMsg)) {
        showError(QString::fromLocal8Bit(errMsg.c_str()));
        devices_.clear();
    } else {
        clearError();
    }

    populateDeviceCombos(prevLeft, prevRight);
    infoLabel_->setText(QStringLiteral(u"已检测到 %1 台 MVS 相机").arg(devices_.size()));
    updateActionButtonStates();
}

void CameraPreviewDialog::onTogglePreviewClicked() {
    if (isPreviewing_) {
        stopPreview();
    } else {
        startPreview();
    }
}

void CameraPreviewDialog::startPreview() {
    if (isPreviewing_) {
        return;
    }

    const QString serialL = leftCombo_->currentData().toString();
    const QString serialR = rightCombo_->currentData().toString();
    if (serialL.isEmpty() && serialR.isEmpty()) {
        showError(QStringLiteral(u"请至少为左相机或右相机选择一台设备。"));
        return;
    }
    if (!serialL.isEmpty() && serialL == serialR) {
        showError(QStringLiteral(u"左相机与右相机不能选择同一台设备（序列号相同）。"));
        return;
    }

    auto findDev = [&](const QString& serial) -> const MvDeviceInfo* {
        if (serial.isEmpty()) {
            return nullptr;
        }
        const std::string target = serial.toLocal8Bit().toStdString();
        for (const auto& d : devices_) {
            if (d.serialNumber == target) {
                return &d;
            }
        }
        return nullptr;
    };

    const MvDeviceInfo* devL = findDev(serialL);
    const MvDeviceInfo* devR = findDev(serialR);
    if ((!serialL.isEmpty() && !devL) || (!serialR.isEmpty() && !devR)) {
        showError(QStringLiteral(u"所选相机已离线，请先点击“刷新设备”。"));
        return;
    }

    clearError();
    const double fpsCap = fpsSpin_->value();

    std::string errMsg;
    if (devL) {
        if (!leftChannel_.openAndStart(*devL, fpsCap, errMsg)) {
            showError(QStringLiteral(u"左相机连接失败：%1").arg(QString::fromLocal8Bit(errMsg.c_str())));
            return;
        }
        leftActive_ = true;
        leftSeq_ = 0;
        leftStatusLabel_->setText(QStringLiteral(u"已连接，等待出图..."));
    } else {
        leftActive_ = false;
        leftView_->clearImage(QStringLiteral(u"未启用左相机"));
        leftStatusLabel_->setText(QStringLiteral(u"未使用"));
    }

    if (devR) {
        if (!rightChannel_.openAndStart(*devR, fpsCap, errMsg)) {
            stopPreview();
            showError(QStringLiteral(u"右相机连接失败：%1").arg(QString::fromLocal8Bit(errMsg.c_str())));
            return;
        }
        rightActive_ = true;
        rightSeq_ = 0;
        rightStatusLabel_->setText(QStringLiteral(u"已连接，等待出图..."));
    } else {
        rightActive_ = false;
        rightView_->clearImage(QStringLiteral(u"未启用右相机"));
        rightStatusLabel_->setText(QStringLiteral(u"未使用"));
    }

    isPreviewing_ = true;
    cfg_.leftCameraSerial = serialL.toLocal8Bit().toStdString();
    cfg_.rightCameraSerial = serialR.toLocal8Bit().toStdString();
    cfg_.cameraPreviewFps = fpsCap;
    emit cameraConfigChanged(serialL, serialR, fpsCap);

    // 根据已连接相机自动调整调参目标选项
    {
        const QSignalBlocker blockTarget(targetCombo_);
        if (leftActive_ && !rightActive_) {
            targetCombo_->setCurrentIndex(1);
        } else if (!leftActive_ && rightActive_) {
            targetCombo_->setCurrentIndex(2);
        } else {
            targetCombo_->setCurrentIndex(0);
        }
    }

    syncUiFromCameraParams();
    updateActionButtonStates();
    updateParamControlsState();

    refreshTimer_->start();
    infoLabel_->setText(QStringLiteral(u"预览运行中（帧率上限 %1 fps）").arg(fpsCap, 0, 'f', 1));
}

void CameraPreviewDialog::stopPreview() {
    if (refreshTimer_) {
        refreshTimer_->stop();
    }
    leftChannel_.close();
    rightChannel_.close();
    leftActive_ = false;
    rightActive_ = false;
    isPreviewing_ = false;
    hasBalanceWhite_ = false;

    if (leftStatusLabel_) {
        leftStatusLabel_->setText(QStringLiteral(u"已断开"));
    }
    if (rightStatusLabel_) {
        rightStatusLabel_->setText(QStringLiteral(u"已断开"));
    }
    if (infoLabel_) {
        infoLabel_->setText(QStringLiteral(u"预览已停止"));
    }

    updateActionButtonStates();
    updateParamControlsState();
}

void CameraPreviewDialog::updateActionButtonStates() {
    if (!toggleBtn_) {
        return;
    }

    toggleBtn_->setText(isPreviewing_ ? QStringLiteral(u"停止预览") : QStringLiteral(u"开始预览"));
    toggleBtn_->setProperty("streaming", isPreviewing_);
    toggleBtn_->style()->unpolish(toggleBtn_);
    toggleBtn_->style()->polish(toggleBtn_);

    refreshBtn_->setEnabled(!isPreviewing_);
    leftCombo_->setEnabled(!isPreviewing_);
    rightCombo_->setEnabled(!isPreviewing_);
    captureModeCombo_->setEnabled(!isSaving_);
    saveCaptureBtn_->setEnabled(isPreviewing_ && !isSaving_);
}

void CameraPreviewDialog::onCaptureModeChanged(int) {
    updateCaptureModeUi();
}

void CameraPreviewDialog::updateCaptureModeUi() {
    if (!captureModeCombo_ || !saveCaptureBtn_ || !captureCountLabel_) {
        return;
    }

    const bool isCalib =
        (static_cast<CaptureMode>(captureModeCombo_->currentData().toInt()) == CaptureMode::Calibration);
    saveCaptureBtn_->setText(isCalib ? QStringLiteral(u"保存标定图") : QStringLiteral(u"保存实物图"));

    const std::string dirL = isCalib ? cfg_.dataCalibDirLeft() : cfg_.dataTestDirLeft();
    const std::string dirR = isCalib ? cfg_.dataCalibDirRight() : cfg_.dataTestDirRight();
    const size_t countL = listImages(dirL).size();
    const size_t countR = listImages(dirR).size();

    if (countL == countR) {
        captureCountLabel_->setText(QStringLiteral(u"已有 %1 对").arg(static_cast<qulonglong>(countL)));
        captureCountLabel_->setStyleSheet(QStringLiteral(
            u"background-color: #F1F5F9; color: #334155; border-radius: 6px; padding: 3px 8px; font-size: 11.5px;"));
    } else {
        captureCountLabel_->setText(QStringLiteral(u"左 %1 / 右 %2")
            .arg(static_cast<qulonglong>(countL))
            .arg(static_cast<qulonglong>(countR)));
        captureCountLabel_->setStyleSheet(QStringLiteral(
            u"background-color: #FEF3C7; color: #92400E; border-radius: 6px; padding: 3px 8px; font-size: 11.5px;"));
    }
}

void CameraPreviewDialog::updateParamControlsState() {
    const bool active = isPreviewing_;
    targetCombo_->setEnabled(active && leftActive_ && rightActive_);
    expAutoCheck_->setEnabled(active);
    expSpin_->setEnabled(active && !expAutoCheck_->isChecked());
    gainAutoCheck_->setEnabled(active);
    gainSpin_->setEnabled(active && !gainAutoCheck_->isChecked());
    wbBtn_->setEnabled(active && hasBalanceWhite_);
}

std::vector<MvCameraChannel*> CameraPreviewDialog::targetChannels() {
    std::vector<MvCameraChannel*> out;
    if (!isPreviewing_) {
        return out;
    }
    const auto target = static_cast<ParamTarget>(targetCombo_->currentData().toInt());
    if (target == ParamTarget::LeftOnly) {
        if (leftActive_) {
            out.push_back(&leftChannel_);
        }
    } else if (target == ParamTarget::RightOnly) {
        if (rightActive_) {
            out.push_back(&rightChannel_);
        }
    } else {
        if (leftActive_) {
            out.push_back(&leftChannel_);
        }
        if (rightActive_) {
            out.push_back(&rightChannel_);
        }
    }
    return out;
}

void CameraPreviewDialog::syncUiFromCameraParams() {
    const auto channels = targetChannels();
    if (channels.empty()) {
        return;
    }

    MvCameraParams params;
    if (!channels.front()->readParams(params)) {
        return;
    }

    const QSignalBlocker bExpAuto(expAutoCheck_);
    const QSignalBlocker bExp(expSpin_);
    const QSignalBlocker bGainAuto(gainAutoCheck_);
    const QSignalBlocker bGain(gainSpin_);
    const QSignalBlocker bFps(fpsSpin_);

    if (params.hasExposure) {
        expSpin_->setRange(params.exposureMinUs, params.exposureMaxUs);
        expSpin_->setValue(params.exposureUs);
    }
    expAutoCheck_->setChecked(params.exposureAuto);

    if (params.hasGain) {
        gainSpin_->setRange(params.gainMinDb, params.gainMaxDb);
        gainSpin_->setValue(params.gainDb);
    }
    gainAutoCheck_->setChecked(params.gainAuto);

    if (params.hasFps) {
        fpsSpin_->setRange(std::max(0.5, params.fpsMin), std::min(60.0, params.fpsMax));
        fpsSpin_->setValue(std::clamp(params.fps, fpsSpin_->minimum(), fpsSpin_->maximum()));
    }

    hasBalanceWhite_ = params.hasBalanceWhite;
    updateParamControlsState();
}

void CameraPreviewDialog::onRefreshTick() {
    if (!isPreviewing_) {
        return;
    }

    if (leftActive_) {
        cv::Mat rgb;
        MvChannelStats st;
        if (leftChannel_.takePreviewIfNewer(leftSeq_, rgb, st)) {
            leftView_->setSourcePixmap(rgbMatToPixmap(rgb));
        }
        leftStatusLabel_->setText(formatChannelStatus(st));
    }

    if (rightActive_) {
        cv::Mat rgb;
        MvChannelStats st;
        if (rightChannel_.takePreviewIfNewer(rightSeq_, rgb, st)) {
            rightView_->setSourcePixmap(rgbMatToPixmap(rgb));
        }
        rightStatusLabel_->setText(formatChannelStatus(st));
    }
}

void CameraPreviewDialog::onParamTargetChanged(int) {
    if (isPreviewing_) {
        syncUiFromCameraParams();
    }
}

void CameraPreviewDialog::onFpsChanged(double value) {
    cfg_.cameraPreviewFps = value;
    emit cameraConfigChanged(
        QString::fromLocal8Bit(cfg_.leftCameraSerial.c_str()),
        QString::fromLocal8Bit(cfg_.rightCameraSerial.c_str()),
        value);

    if (!isPreviewing_) {
        return;
    }

    std::string errMsg;
    for (MvCameraChannel* ch : targetChannels()) {
        if (!ch->setFrameRateLimit(value, errMsg)) {
            showError(QString::fromLocal8Bit(errMsg.c_str()));
            return;
        }
    }
    clearError();
    infoLabel_->setText(QStringLiteral(u"帧率上限已设为 %1 fps").arg(value, 0, 'f', 1));
}

void CameraPreviewDialog::onExposureAutoChanged(bool checked) {
    if (!isPreviewing_) {
        return;
    }

    std::string errMsg;
    for (MvCameraChannel* ch : targetChannels()) {
        if (!ch->setExposureAuto(checked, errMsg)) {
            showError(QString::fromLocal8Bit(errMsg.c_str()));
            syncUiFromCameraParams();
            return;
        }
    }
    clearError();
    syncUiFromCameraParams();
}

void CameraPreviewDialog::onExposureValueChanged(double value) {
    if (!isPreviewing_) {
        return;
    }

    std::string errMsg;
    for (MvCameraChannel* ch : targetChannels()) {
        if (!ch->setExposureTimeUs(value, errMsg)) {
            showError(QString::fromLocal8Bit(errMsg.c_str()));
            return;
        }
    }
    clearError();
}

void CameraPreviewDialog::onGainAutoChanged(bool checked) {
    if (!isPreviewing_) {
        return;
    }

    std::string errMsg;
    for (MvCameraChannel* ch : targetChannels()) {
        if (!ch->setGainAuto(checked, errMsg)) {
            showError(QString::fromLocal8Bit(errMsg.c_str()));
            syncUiFromCameraParams();
            return;
        }
    }
    clearError();
    syncUiFromCameraParams();
}

void CameraPreviewDialog::onGainValueChanged(double value) {
    if (!isPreviewing_) {
        return;
    }

    std::string errMsg;
    for (MvCameraChannel* ch : targetChannels()) {
        if (!ch->setGainDb(value, errMsg)) {
            showError(QString::fromLocal8Bit(errMsg.c_str()));
            return;
        }
    }
    clearError();
}

void CameraPreviewDialog::onWhiteBalanceClicked() {
    if (!isPreviewing_) {
        return;
    }

    std::string errMsg;
    for (MvCameraChannel* ch : targetChannels()) {
        if (!ch->triggerWhiteBalanceOnce(errMsg)) {
            showError(QString::fromLocal8Bit(errMsg.c_str()));
            return;
        }
    }
    clearError();
    infoLabel_->setText(QStringLiteral(u"已触发一键白平衡"));
}

void CameraPreviewDialog::onSaveCaptureClicked() {
    if (!isPreviewing_ || isSaving_) {
        return;
    }

    cv::Mat frameL;
    cv::Mat frameR;
    const bool hasL = leftActive_ && leftChannel_.copyLatestRawBgr(frameL);
    const bool hasR = rightActive_ && rightChannel_.copyLatestRawBgr(frameR);
    if (!hasL && !hasR) {
        showError(QStringLiteral(u"当前尚未收到相机图像，请等待出图后再保存。"));
        return;
    }

    joinSaveThread();
    isSaving_ = true;
    updateActionButtonStates();
    clearError();

    const bool isCalib =
        (static_cast<CaptureMode>(captureModeCombo_->currentData().toInt()) == CaptureMode::Calibration);
    infoLabel_->setText(isCalib ? QStringLiteral(u"正在保存无损标定原图...")
                                : QStringLiteral(u"正在保存无损实物原图..."));

    const std::string stamp =
        QDateTime::currentDateTime().toString(QStringLiteral(u"yyyyMMdd_HHmmss_zzz")).toStdString();
    const std::string dirL = isCalib ? cfg_.dataCalibDirLeft() : cfg_.dataTestDirLeft();
    const std::string dirR = isCalib ? cfg_.dataCalibDirRight() : cfg_.dataTestDirRight();
    const std::string prefix = isCalib ? "calib_" : "obj_";
    const QString relFolder = isCalib ? QStringLiteral(u"data/calib") : QStringLiteral(u"data/test");

    QPointer<CameraPreviewDialog> self(this);
    saveThread_ = std::thread([this, self, hasL, hasR, frameL, frameR, stamp, dirL, dirR, prefix, relFolder, isCalib]() {
        bool ok = true;
        QString errMsg;
        int savedCount = 0;

        std::error_code ec;
        if (hasL) {
            fs::create_directories(dirL, ec);
            const fs::path pathL = fs::path(dirL) / (prefix + stamp + ".png");
            if (!cv::imwrite(pathL.string(), frameL)) {
                ok = false;
                errMsg = QStringLiteral(u"保存左图失败：%1").arg(QString::fromLocal8Bit(pathL.string().c_str()));
            } else {
                ++savedCount;
            }
        }
        if (ok && hasR) {
            fs::create_directories(dirR, ec);
            const fs::path pathR = fs::path(dirR) / (prefix + stamp + ".png");
            if (!cv::imwrite(pathR.string(), frameR)) {
                ok = false;
                errMsg = QStringLiteral(u"保存右图失败：%1").arg(QString::fromLocal8Bit(pathR.string().c_str()));
            } else {
                ++savedCount;
            }
        }

        const QString fileNameQt = QString::fromStdString(prefix + stamp + ".png");
        QMetaObject::invokeMethod(this, [self, ok, errMsg, savedCount, relFolder, fileNameQt, isCalib]() {
            if (!self) {
                return;
            }
            self->isSaving_ = false;
            self->updateActionButtonStates();
            self->updateCaptureModeUi();
            if (!ok) {
                self->showError(errMsg);
                self->infoLabel_->setText(QStringLiteral(u"抓拍保存失败"));
            } else {
                self->clearError();
                self->infoLabel_->setText(
                    QStringLiteral(u"已保存 %1 张原图：%2/*/%3")
                        .arg(savedCount)
                        .arg(relFolder)
                        .arg(fileNameQt));
                emit self->captureSaved(isCalib);
            }
        }, Qt::QueuedConnection);
    });
}

void CameraPreviewDialog::showError(const QString& message) {
    errorBanner_->setText(message);
    errorBanner_->show();
}

void CameraPreviewDialog::clearError() {
    errorBanner_->clear();
    errorBanner_->hide();
}
