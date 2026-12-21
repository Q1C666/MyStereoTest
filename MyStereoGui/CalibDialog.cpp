// =====================================================================
//  CalibDialog.cpp —— 独立双目标定弹窗实现
// =====================================================================

#include "CalibDialog.h"
#include "ImagePreviewDialog.h"
#include "ImageViewWidget.h"

#include <QCloseEvent>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMetaObject>
#include <QPointer>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>

#include <algorithm>

CalibDialog::CalibDialog(const AppConfig& cfg,
                         const StereoCalibData* existingCalib,
                         QWidget* parent)
    : QDialog(parent), cfg_(cfg) {
    setWindowTitle(QStringLiteral(u"双目标定"));
    resize(740, 680);

    setStyleSheet(QStringLiteral(uR"(
        QDialog {
            background-color: #F1F5F9;
            font-family: "Microsoft YaHei UI", "Segoe UI", sans-serif;
            color: #1E293B;
        }
        QFrame.card {
            background-color: #FFFFFF;
            border: 1px solid #E2E8F0;
            border-radius: 10px;
        }
        QLabel.cardTitle {
            font-size: 13px;
            font-weight: 700;
            color: #0F172A;
        }
        QLabel.hint {
            font-size: 11px;
            color: #64748B;
        }
        QPushButton#runCalibBtn {
            background-color: #2563EB;
            color: #FFFFFF;
            font-weight: 600;
            border: none;
            border-radius: 6px;
            padding: 6px 18px;
        }
        QPushButton#runCalibBtn:hover { background-color: #1D4ED8; }
        QPushButton#runCalibBtn:disabled { background-color: #93C5FD; }
        QPushButton.secBtn {
            background-color: #FFFFFF;
            color: #1E293B;
            border: 1px solid #CBD5E1;
            border-radius: 6px;
            padding: 5px 12px;
            font-weight: 600;
        }
        QPushButton.secBtn:hover { background-color: #EFF6FF; border-color: #93C5FD; }
        QPushButton.secBtn:disabled { color: #94A3B8; background-color: #F8FAFC; }
    )"));

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(14, 14, 14, 14);
    root->setSpacing(10);

    const bool isDemo = (cfg_.datasetDir == "demo_data");
    const QString datasetTitle = isDemo
        ? QStringLiteral(u"示例集 (demo_data)")
        : QStringLiteral(u"实拍数据 (data)");
    const QString cacheName = isDemo
        ? QStringLiteral(u"out/calib_demo.yml")
        : QStringLiteral(u"out/calib_data.yml");

    auto* metaLabel = new QLabel(
        QStringLiteral(u"目标数据源：%1  |  标定结果将保存为默认档案：%2")
            .arg(datasetTitle, cacheName),
        this);
    metaLabel->setStyleSheet(QStringLiteral(u"color: #334155; font-size: 12px; font-weight: 600;"));
    root->addWidget(metaLabel);

    auto makeCard = [&](const QString& titleText, const QString& hintText, QVBoxLayout*& bodyOut) {
        auto* card = new QFrame(this);
        card->setProperty("class", "card");
        auto* v = new QVBoxLayout(card);
        v->setContentsMargins(14, 10, 14, 12);
        v->setSpacing(8);

        auto* header = new QHBoxLayout();
        auto* title = new QLabel(titleText, card);
        title->setProperty("class", "cardTitle");
        header->addWidget(title);
        if (!hintText.isEmpty()) {
            auto* hint = new QLabel(hintText, card);
            hint->setProperty("class", "hint");
            header->addSpacing(8);
            header->addWidget(hint);
        }
        header->addStretch();
        v->addLayout(header);

        bodyOut = v;
        root->addWidget(card);
        return card;
    };

    // 1. 标定图目录
    {
        QVBoxLayout* body = nullptr;
        QFrame* c = makeCard(
            QStringLiteral(u"1. 标定图目录"),
            QStringLiteral(u"左右目录图片需一一对应且至少 6 对"),
            body);

        auto* grid = new QGridLayout();
        grid->setHorizontalSpacing(8);
        grid->setVerticalSpacing(7);

        leftDirEdit_ = new QLineEdit(QString::fromLocal8Bit(cfg_.calibDirLeft().c_str()), c);
        leftDirEdit_->setFixedHeight(28);
        browseLeftBtn_ = new QPushButton(QStringLiteral(u"浏览…"), c);
        browseLeftBtn_->setProperty("class", "secBtn");
        browseLeftBtn_->setFixedHeight(28);

        rightDirEdit_ = new QLineEdit(QString::fromLocal8Bit(cfg_.calibDirRight().c_str()), c);
        rightDirEdit_->setFixedHeight(28);
        browseRightBtn_ = new QPushButton(QStringLiteral(u"浏览…"), c);
        browseRightBtn_->setProperty("class", "secBtn");
        browseRightBtn_->setFixedHeight(28);

        grid->addWidget(new QLabel(QStringLiteral(u"左图目录："), c), 0, 0);
        grid->addWidget(leftDirEdit_, 0, 1);
        grid->addWidget(browseLeftBtn_, 0, 2);
        grid->addWidget(new QLabel(QStringLiteral(u"右图目录："), c), 1, 0);
        grid->addWidget(rightDirEdit_, 1, 1);
        grid->addWidget(browseRightBtn_, 1, 2);
        body->addLayout(grid);

        auto* countRow = new QHBoxLayout();
        imageCountLabel_ = new QLabel(c);
        refreshCountBtn_ = new QPushButton(QStringLiteral(u"刷新计数"), c);
        refreshCountBtn_->setProperty("class", "secBtn");
        refreshCountBtn_->setFixedHeight(26);
        countRow->addWidget(imageCountLabel_);
        countRow->addStretch();
        countRow->addWidget(refreshCountBtn_);
        body->addLayout(countRow);
    }

    // 2. 标定板物理尺寸
    {
        QVBoxLayout* body = nullptr;
        QFrame* c = makeCard(
            QStringLiteral(u"2. 棋盘格标定板参数"),
            QStringLiteral(u"内角点数 = 棋盘格方格数 - 1"),
            body);

        auto* grid = new QGridLayout();
        grid->setHorizontalSpacing(14);
        grid->setVerticalSpacing(7);
        grid->setColumnStretch(0, 1);

        boardColsSpin_ = new QSpinBox(c);
        boardColsSpin_->setRange(2, 30);
        boardColsSpin_->setMinimumWidth(130);
        boardColsSpin_->setFixedHeight(28);

        boardRowsSpin_ = new QSpinBox(c);
        boardRowsSpin_->setRange(2, 30);
        boardRowsSpin_->setMinimumWidth(130);
        boardRowsSpin_->setFixedHeight(28);

        squareSizeSpin_ = new QDoubleSpinBox(c);
        squareSizeSpin_->setRange(1.0, 500.0);
        squareSizeSpin_->setSingleStep(1.0);
        squareSizeSpin_->setDecimals(2);
        squareSizeSpin_->setSuffix(QStringLiteral(u" mm"));
        squareSizeSpin_->setMinimumWidth(130);
        squareSizeSpin_->setFixedHeight(28);

        // 优先回显当前数据源上次标定记录的板子尺寸，避免不同数据源互相覆盖
        const cv::Size initBoard = (existingCalib && existingCalib->boardSize.width >= 2 && existingCalib->boardSize.height >= 2)
            ? existingCalib->boardSize
            : cfg_.boardSize;
        const float initSquareM = (existingCalib && existingCalib->squareSizeM > 0.0f)
            ? existingCalib->squareSizeM
            : cfg_.squareSizeM;

        boardColsSpin_->setValue(std::clamp(initBoard.width, 2, 30));
        boardRowsSpin_->setValue(std::clamp(initBoard.height, 2, 30));
        squareSizeSpin_->setValue(std::clamp(static_cast<double>(initSquareM) * 1000.0, 1.0, 500.0));

        grid->addWidget(new QLabel(QStringLiteral(u"内角点列数（横向）："), c), 0, 0);
        grid->addWidget(boardColsSpin_, 0, 1, Qt::AlignRight);
        grid->addWidget(new QLabel(QStringLiteral(u"内角点行数（纵向）："), c), 1, 0);
        grid->addWidget(boardRowsSpin_, 1, 1, Qt::AlignRight);
        grid->addWidget(new QLabel(QStringLiteral(u"单格物理边长（毫米）："), c), 2, 0);
        grid->addWidget(squareSizeSpin_, 2, 1, Qt::AlignRight);
        body->addLayout(grid);
    }

    // 3. 错误提示与结果摘要
    errorBanner_ = new QLabel(this);
    errorBanner_->setWordWrap(true);
    errorBanner_->setStyleSheet(QStringLiteral(
        u"background-color: #FEF2F2; color: #B91C1C; border: 1px solid #FECACA;"
        u"border-radius: 8px; padding: 7px 12px; font-size: 12px;"));
    errorBanner_->hide();
    root->addWidget(errorBanner_);

    {
        auto* card = new QFrame(this);
        card->setProperty("class", "card");
        auto* body = new QVBoxLayout(card);
        body->setContentsMargins(14, 10, 14, 12);
        body->setSpacing(8);

        auto* header = new QHBoxLayout();
        auto* title = new QLabel(QStringLiteral(u"3. 当前标定结果与角点检测示例"), card);
        title->setProperty("class", "cardTitle");
        zoomPreviewBtn_ = new QPushButton(QStringLiteral(u"放大查看"), card);
        zoomPreviewBtn_->setProperty("class", "secBtn");
        zoomPreviewBtn_->setFixedHeight(26);
        zoomPreviewBtn_->setEnabled(false);
        header->addWidget(title);
        header->addStretch();
        header->addWidget(zoomPreviewBtn_);
        body->addLayout(header);

        resultLabel_ = new QLabel(QStringLiteral(u"尚未执行标定"), card);
        resultLabel_->setWordWrap(true);
        resultLabel_->setStyleSheet(QStringLiteral(
            u"font-family: \"Consolas\", \"Microsoft YaHei UI\", sans-serif; font-size: 12px; color: #334155;"));
        body->addWidget(resultLabel_);

        previewView_ = new ImageViewWidget(card, QStringLiteral(u"执行双目标定后，在此展示首对有效标定图的左右角点检测结果"));
        previewView_->setMinimumHeight(210);
        body->addWidget(previewView_, 1);

        root->addWidget(card, 1);

        if (existingCalib && !existingCalib->K1.empty()) {
            showResultSummary(*existingCalib);
        }
    }

    // 底部按钮行
    auto* btnRow = new QHBoxLayout();
    btnRow->setSpacing(8);
    closeBtn_ = new QPushButton(QStringLiteral(u"关闭"), this);
    closeBtn_->setProperty("class", "secBtn");
    runBtn_ = new QPushButton(QStringLiteral(u"开始标定并设为默认"), this);
    runBtn_->setObjectName(QStringLiteral(u"runCalibBtn"));
    runBtn_->setDefault(true);

    btnRow->addStretch();
    btnRow->addWidget(closeBtn_);
    btnRow->addWidget(runBtn_);
    root->addLayout(btnRow);

    connect(browseLeftBtn_, &QPushButton::clicked, this, &CalibDialog::onBrowseLeftDir);
    connect(browseRightBtn_, &QPushButton::clicked, this, &CalibDialog::onBrowseRightDir);
    connect(refreshCountBtn_, &QPushButton::clicked, this, &CalibDialog::onRefreshImageCounts);
    connect(leftDirEdit_, &QLineEdit::editingFinished, this, &CalibDialog::onRefreshImageCounts);
    connect(rightDirEdit_, &QLineEdit::editingFinished, this, &CalibDialog::onRefreshImageCounts);
    connect(runBtn_, &QPushButton::clicked, this, &CalibDialog::onRunCalibrationClicked);
    connect(zoomPreviewBtn_, &QPushButton::clicked, this, &CalibDialog::onZoomPreviewClicked);
    connect(closeBtn_, &QPushButton::clicked, this, &QDialog::accept);

    onRefreshImageCounts();
}

CalibDialog::~CalibDialog() {
    joinWorker();
}

void CalibDialog::joinWorker() {
    if (workerThread_.joinable()) {
        workerThread_.join();
    }
}

void CalibDialog::closeEvent(QCloseEvent* event) {
    if (isCalibrating_) {
        event->ignore();
        return;
    }
    QDialog::closeEvent(event);
}

void CalibDialog::onBrowseLeftDir() {
    const QString dir = QFileDialog::getExistingDirectory(
        this, QStringLiteral(u"选择左相机标定图目录"), leftDirEdit_->text());
    if (!dir.isEmpty()) {
        leftDirEdit_->setText(dir);
        onRefreshImageCounts();
    }
}

void CalibDialog::onBrowseRightDir() {
    const QString dir = QFileDialog::getExistingDirectory(
        this, QStringLiteral(u"选择右相机标定图目录"), rightDirEdit_->text());
    if (!dir.isEmpty()) {
        rightDirEdit_->setText(dir);
        onRefreshImageCounts();
    }
}

void CalibDialog::onRefreshImageCounts() {
    const std::string dirL = leftDirEdit_->text().trimmed().toLocal8Bit().toStdString();
    const std::string dirR = rightDirEdit_->text().trimmed().toLocal8Bit().toStdString();
    const size_t cntL = listImages(dirL).size();
    const size_t cntR = listImages(dirR).size();

    if (cntL == 0 && cntR == 0) {
        imageCountLabel_->setText(QStringLiteral(u"当前目录暂无图片，请先通过「双目相机」拍摄标定图或选择其他目录"));
        imageCountLabel_->setStyleSheet(QStringLiteral(u"color: #B45309; font-size: 12px;"));
    } else if (cntL != cntR) {
        imageCountLabel_->setText(QStringLiteral(u"检测到左 %1 张 / 右 %2 张（左右数量不一致，请先核对配对）")
            .arg(static_cast<qulonglong>(cntL))
            .arg(static_cast<qulonglong>(cntR)));
        imageCountLabel_->setStyleSheet(QStringLiteral(u"color: #B45309; font-size: 12px; font-weight: 600;"));
    } else if (cntL < 6) {
        imageCountLabel_->setText(QStringLiteral(u"检测到 %1 对图片（至少需要 6 对标定图）")
            .arg(static_cast<qulonglong>(cntL)));
        imageCountLabel_->setStyleSheet(QStringLiteral(u"color: #B45309; font-size: 12px;"));
    } else {
        imageCountLabel_->setText(QStringLiteral(u"已检测到 %1 对标定图，可以开始标定")
            .arg(static_cast<qulonglong>(cntL)));
        imageCountLabel_->setStyleSheet(QStringLiteral(u"color: #059669; font-size: 12px; font-weight: 600;"));
    }
}

void CalibDialog::setBusy(bool busy) {
    isCalibrating_ = busy;
    leftDirEdit_->setEnabled(!busy);
    rightDirEdit_->setEnabled(!busy);
    browseLeftBtn_->setEnabled(!busy);
    browseRightBtn_->setEnabled(!busy);
    refreshCountBtn_->setEnabled(!busy);
    boardColsSpin_->setEnabled(!busy);
    boardRowsSpin_->setEnabled(!busy);
    squareSizeSpin_->setEnabled(!busy);
    runBtn_->setEnabled(!busy);
    closeBtn_->setEnabled(!busy);
    runBtn_->setText(busy ? QStringLiteral(u"正在标定中，请稍候…")
                          : QStringLiteral(u"开始标定并设为默认"));
}

void CalibDialog::showResultSummary(const StereoCalibData& calib) {
    const double rectFx = calib.P1.empty() ? 0.0 : calib.P1.at<double>(0, 0);
    QString text = QStringLiteral(
        u"分辨率：%1×%2  |  物理基线 B：%3 cm  |  校正焦距：%4 px\n"
        u"左单目 RMS：%5 px  |  右单目 RMS：%6 px  |  双目 RMS：%7 px")
        .arg(calib.imgSize.width)
        .arg(calib.imgSize.height)
        .arg(calib.baselineM * 100.0, 0, 'f', 2)
        .arg(rectFx, 0, 'f', 1)
        .arg(calib.rmsL, 0, 'f', 3)
        .arg(calib.rmsR, 0, 'f', 3)
        .arg(calib.stereoRms, 0, 'f', 3);

    if (calib.validPairCount > 0) {
        text += QStringLiteral(u"  |  有效图对：%1 对").arg(calib.validPairCount);
    }
    if (calib.isConvergent) {
        text += QStringLiteral(u"\n两相机夹角：%1°（已自动启用会聚式自适应立体校正）")
            .arg(calib.convergenceAngleDeg, 0, 'f', 1);
    }
    if (calib.swapLeftRight) {
        text += QStringLiteral(u"\n检测到左右相机物理顺序颠倒，已自动修正左右通道映射（无需手动改名）");
    }
    resultLabel_->setText(text);
    resultLabel_->setStyleSheet(QStringLiteral(
        u"font-family: \"Consolas\", \"Microsoft YaHei UI\", sans-serif; font-size: 12px; color: #0F172A;"));

    if (!calib.cornerPreviewBgr.empty()) {
        previewBgr_ = calib.cornerPreviewBgr;
        previewName_ = QString::fromLocal8Bit(calib.cornerPreviewName.c_str());
        previewView_->setMatBgr(previewBgr_);
        zoomPreviewBtn_->setEnabled(true);
        if (zoomDialog_ && zoomDialog_->isVisible()) {
            zoomDialog_->setImageBgr(
                previewBgr_,
                QStringLiteral(u"角点检测示例：%1  |  黄圈“0”表示首角点，用于核对左右顺序一致").arg(previewName_));
        }
    }
}

void CalibDialog::onZoomPreviewClicked() {
    if (previewBgr_.empty()) {
        return;
    }
    if (!zoomDialog_) {
        zoomDialog_ = new ImagePreviewDialog(QStringLiteral(u"棋盘格角点检测示例"), this);
    }
    zoomDialog_->setImageBgr(
        previewBgr_,
        QStringLiteral(u"角点检测示例：%1  |  黄圈“0”表示首角点，用于核对左右顺序一致").arg(previewName_));
    zoomDialog_->show();
    zoomDialog_->raise();
    zoomDialog_->activateWindow();
}

void CalibDialog::onRunCalibrationClicked() {
    if (isCalibrating_) {
        return;
    }

    onRefreshImageCounts();
    joinWorker();

    const std::string dirL = leftDirEdit_->text().trimmed().toLocal8Bit().toStdString();
    const std::string dirR = rightDirEdit_->text().trimmed().toLocal8Bit().toStdString();
    const cv::Size boardSize(boardColsSpin_->value(), boardRowsSpin_->value());
    const float squareSizeM = static_cast<float>(squareSizeSpin_->value() / 1000.0);
    const std::string cachePath = cfg_.calibCachePath();

    errorBanner_->hide();
    setBusy(true);
    resultLabel_->setText(QStringLiteral(u"正在检测棋盘格角点并求解双目内外参，高分辨率图片可能需要数秒至数十秒…"));

    QPointer<CalibDialog> self(this);
    workerThread_ = std::thread([this, self, dirL, dirR, boardSize, squareSizeM, cachePath]() {
        StereoCalibData outCalib;
        std::string errMsg;
        StereoCalibrator calibrator(boardSize, squareSizeM);
        const bool ok = calibrator.calibrateAndSave(dirL, dirR, cachePath, outCalib, errMsg);
        const QString errQt = QString::fromLocal8Bit(errMsg.c_str());

        QMetaObject::invokeMethod(this, [self, ok, outCalib, boardSize, squareSizeM, errQt]() {
            if (!self) {
                return;
            }
            self->setBusy(false);
            if (!ok) {
                self->errorBanner_->setText(errQt);
                self->errorBanner_->show();
                self->resultLabel_->setText(QStringLiteral(u"标定失败，请检查标定图和棋盘格内角点参数后重试。"));
                return;
            }

            self->errorBanner_->hide();
            self->showResultSummary(outCalib);
            emit self->calibrationCompleted(outCalib, boardSize, squareSizeM);
        }, Qt::QueuedConnection);
    });
}
