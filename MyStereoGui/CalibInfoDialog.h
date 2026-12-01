#pragma once
// =====================================================================
//  CalibInfoDialog.h —— 按需打开的标定参数详情弹窗（三列全览无滚轮）
// =====================================================================

#include <QDialog>

#include <array>

#include "StereoCalibrator.h"

class QLabel;
class QWidget;

class CalibInfoDialog : public QDialog {
    Q_OBJECT
public:
    explicit CalibInfoDialog(QWidget* parent = nullptr);

    void updateCalibData(const StereoCalibData& calib);

private:
    struct MatrixCardRefs {
        QLabel* badge = nullptr;
        std::array<QLabel*, 9> cells{};
        std::array<QLabel*, 4> extraValues{};
    };

    QWidget* buildMatrixCard(const QString& cardTitle,
                             const QString& matSubtitle,
                             const QString& extraSubtitle,
                             const QStringList& extraLabels,
                             MatrixCardRefs& refs);

    static void fillMatrix3x3(const std::array<QLabel*, 9>& cells, const cv::Mat& m, int prec);

    QLabel* metaLabel_ = nullptr;
    MatrixCardRefs leftCamRefs_;
    MatrixCardRefs rightCamRefs_;
    MatrixCardRefs extrinsicRefs_;
};
