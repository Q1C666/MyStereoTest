// =====================================================================
//  CalibInfoDialog.cpp —— 按需打开的标定参数详情弹窗实现
// =====================================================================

#include "CalibInfoDialog.h"

#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QStringList>
#include <QVBoxLayout>

#include <algorithm>

CalibInfoDialog::CalibInfoDialog(QWidget* parent) : QDialog(parent) {
    setWindowTitle(QStringLiteral(u"相机标定参数详情"));
    resize(1060, 360);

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
        QLabel.subHeading {
            font-size: 11.5px;
            font-weight: 600;
            color: #64748B;
        }
        QLabel.badge {
            background-color: #EFF6FF;
            color: #1D4ED8;
            border: 1px solid #BFDBFE;
            border-radius: 10px;
            padding: 2px 9px;
            font-size: 11px;
            font-weight: 600;
        }
        QLabel.matCell {
            background-color: #F8FAFC;
            border: 1px solid #E2E8F0;
            border-radius: 5px;
            padding: 5px 6px;
            font-family: "Consolas", "Cascadia Mono", monospace;
            font-size: 12px;
            color: #0F172A;
        }
        QFrame.paramChip {
            background-color: #F8FAFC;
            border: 1px solid #E2E8F0;
            border-radius: 6px;
        }
        QLabel.chipKey {
            font-size: 10.5px;
            font-weight: 600;
            color: #64748B;
        }
        QLabel.chipVal {
            font-size: 11.5px;
            font-weight: 600;
            color: #0F172A;
            font-family: "Consolas", "Cascadia Mono", monospace;
        }
    )"));

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(14, 12, 14, 14);
    root->setSpacing(10);

    metaLabel_ = new QLabel(QStringLiteral(u"尚无标定数据"), this);
    metaLabel_->setStyleSheet(QStringLiteral(u"color: #475569; font-size: 12px; font-weight: 600;"));
    root->addWidget(metaLabel_);

    auto* row = new QHBoxLayout();
    row->setSpacing(10);
    row->addWidget(buildMatrixCard(
        QStringLiteral(u"左相机内参"),
        QStringLiteral(u"内参矩阵 K1（像素）"),
        QStringLiteral(u"畸变系数 D1（k3 固定为 0）"),
        {QStringLiteral(u"k1"), QStringLiteral(u"k2"), QStringLiteral(u"p1"), QStringLiteral(u"p2")},
        leftCamRefs_), 1);

    row->addWidget(buildMatrixCard(
        QStringLiteral(u"右相机内参"),
        QStringLiteral(u"内参矩阵 K2（像素）"),
        QStringLiteral(u"畸变系数 D2（k3 固定为 0）"),
        {QStringLiteral(u"k1"), QStringLiteral(u"k2"), QStringLiteral(u"p1"), QStringLiteral(u"p2")},
        rightCamRefs_), 1);

    row->addWidget(buildMatrixCard(
        QStringLiteral(u"双目外参（左 → 右）"),
        QStringLiteral(u"相对旋转矩阵 R"),
        QStringLiteral(u"相对平移向量 T（米）"),
        {QStringLiteral(u"Tx (m)"), QStringLiteral(u"Ty (m)"), QStringLiteral(u"Tz (m)")},
        extrinsicRefs_), 1);

    root->addLayout(row, 1);
}

QWidget* CalibInfoDialog::buildMatrixCard(const QString& cardTitle,
                                          const QString& matSubtitle,
                                          const QString& extraSubtitle,
                                          const QStringList& extraLabels,
                                          MatrixCardRefs& refs) {
    auto* card = new QFrame(this);
    card->setProperty("class", "card");
    auto* v = new QVBoxLayout(card);
    v->setContentsMargins(14, 12, 14, 12);
    v->setSpacing(8);

    auto* header = new QHBoxLayout();
    auto* titleLbl = new QLabel(cardTitle, card);
    titleLbl->setProperty("class", "cardTitle");
    refs.badge = new QLabel(QStringLiteral(u"RMS --"), card);
    refs.badge->setProperty("class", "badge");
    header->addWidget(titleLbl);
    header->addStretch();
    header->addWidget(refs.badge);
    v->addLayout(header);

    auto* matSub = new QLabel(matSubtitle, card);
    matSub->setProperty("class", "subHeading");
    v->addWidget(matSub);

    auto* matGrid = new QGridLayout();
    matGrid->setSpacing(5);
    for (int i = 0; i < 9; ++i) {
        auto* cell = new QLabel(QStringLiteral(u"--"), card);
        cell->setProperty("class", "matCell");
        cell->setAlignment(Qt::AlignCenter);
        refs.cells[i] = cell;
        matGrid->addWidget(cell, i / 3, i % 3);
    }
    v->addLayout(matGrid);

    auto* extSub = new QLabel(extraSubtitle, card);
    extSub->setProperty("class", "subHeading");
    v->addWidget(extSub);

    auto* extRow = new QHBoxLayout();
    extRow->setSpacing(6);
    for (int i = 0; i < extraLabels.size() && i < 4; ++i) {
        auto* chip = new QFrame(card);
        chip->setProperty("class", "paramChip");
        auto* cv = new QVBoxLayout(chip);
        cv->setContentsMargins(6, 5, 6, 5);
        cv->setSpacing(2);
        auto* ck = new QLabel(extraLabels[i], chip);
        ck->setProperty("class", "chipKey");
        ck->setAlignment(Qt::AlignCenter);
        auto* cval = new QLabel(QStringLiteral(u"--"), chip);
        cval->setProperty("class", "chipVal");
        cval->setAlignment(Qt::AlignCenter);
        cv->addWidget(ck);
        cv->addWidget(cval);
        refs.extraValues[i] = cval;
        extRow->addWidget(chip, 1);
    }
    v->addLayout(extRow);
    v->addStretch();

    return card;
}

void CalibInfoDialog::fillMatrix3x3(const std::array<QLabel*, 9>& cells, const cv::Mat& m, int prec) {
    if (m.rows < 3 || m.cols < 3) return;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            cells[r * 3 + c]->setText(QString::number(m.at<double>(r, c), 'f', prec));
        }
    }
}

void CalibInfoDialog::updateCalibData(const StereoCalibData& calib) {
    if (calib.K1.empty() || calib.K2.empty()) {
        metaLabel_->setText(QStringLiteral(u"当前数据源尚无标定数据，请先点击主窗口「双目标定」"));
        auto clearCard = [](MatrixCardRefs& refs) {
            refs.badge->setText(QStringLiteral(u"RMS --"));
            for (QLabel* cell : refs.cells) {
                if (cell) cell->setText(QStringLiteral(u"--"));
            }
            for (QLabel* val : refs.extraValues) {
                if (val) val->setText(QStringLiteral(u"--"));
            }
        };
        clearCard(leftCamRefs_);
        clearCard(rightCamRefs_);
        clearCard(extrinsicRefs_);
        return;
    }

    const double rectFx = calib.P1.empty() ? 0.0 : calib.P1.at<double>(0, 0);
    metaLabel_->setText(QStringLiteral(u"标定原图分辨率：%1×%2  |  校正后基线 B：%3 cm  |  校正焦距：%4 px")
        .arg(calib.imgSize.width)
        .arg(calib.imgSize.height)
        .arg(calib.baselineM * 100.0, 0, 'f', 2)
        .arg(rectFx, 0, 'f', 2));

    leftCamRefs_.badge->setText(QStringLiteral(u"RMS %1 px").arg(calib.rmsL, 0, 'f', 3));
    fillMatrix3x3(leftCamRefs_.cells, calib.K1, 2);
    for (int i = 0; i < 4 && i < static_cast<int>(calib.D1.total()); ++i) {
        leftCamRefs_.extraValues[i]->setText(QString::number(calib.D1.at<double>(i), 'f', 4));
    }

    rightCamRefs_.badge->setText(QStringLiteral(u"RMS %1 px").arg(calib.rmsR, 0, 'f', 3));
    fillMatrix3x3(rightCamRefs_.cells, calib.K2, 2);
    for (int i = 0; i < 4 && i < static_cast<int>(calib.D2.total()); ++i) {
        rightCamRefs_.extraValues[i]->setText(QString::number(calib.D2.at<double>(i), 'f', 4));
    }

    extrinsicRefs_.badge->setText(QStringLiteral(u"RMS %1 px").arg(calib.stereoRms, 0, 'f', 3));
    fillMatrix3x3(extrinsicRefs_.cells, calib.R, 5);
    for (int i = 0; i < 3 && i < static_cast<int>(calib.T.total()); ++i) {
        extrinsicRefs_.extraValues[i]->setText(QString::number(calib.T.at<double>(i), 'f', 4));
    }
}
