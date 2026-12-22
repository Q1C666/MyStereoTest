#pragma once
// =====================================================================
//  CalibDialog.h —— 独立双目标定弹窗（填写标定参数并生成默认标定结果）
// =====================================================================

#include <QDialog>

#include <thread>

#include "AppConfig.h"
#include "StereoCalibrator.h"

class ImagePreviewDialog;
class ImageViewWidget;
class QCloseEvent;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;

class CalibDialog : public QDialog {
    Q_OBJECT
public:
    CalibDialog(const AppConfig& cfg,
                const StereoCalibData* existingCalib,
                QWidget* parent = nullptr);
    ~CalibDialog() override;

public slots:
    void reject() override;

signals:
    void calibrationCompleted(const StereoCalibData& calib,
                              cv::Size boardSize,
                              float squareSizeM);

protected:
    void closeEvent(QCloseEvent* event) override;

private slots:
    void onBrowseLeftDir();
    void onBrowseRightDir();
    void onRefreshImageCounts();
    void onRunCalibrationClicked();
    void onZoomPreviewClicked();

private:
    void joinWorker();
    void setBusy(bool busy);
    void showResultSummary(const StereoCalibData& calib);

    AppConfig cfg_;
    bool isCalibrating_ = false;
    std::thread workerThread_;

    QLineEdit* leftDirEdit_         = nullptr;
    QLineEdit* rightDirEdit_        = nullptr;
    QPushButton* browseLeftBtn_     = nullptr;
    QPushButton* browseRightBtn_    = nullptr;
    QPushButton* refreshCountBtn_   = nullptr;
    QLabel* imageCountLabel_        = nullptr;

    QSpinBox* boardColsSpin_        = nullptr;
    QSpinBox* boardRowsSpin_        = nullptr;
    QDoubleSpinBox* squareSizeSpin_ = nullptr;

    QLabel* errorBanner_            = nullptr;
    QLabel* resultLabel_            = nullptr;
    ImageViewWidget* previewView_   = nullptr;
    QPushButton* zoomPreviewBtn_    = nullptr;
    QPushButton* runBtn_            = nullptr;
    QPushButton* closeBtn_          = nullptr;

    cv::Mat previewBgr_;
    QString previewName_;
    ImagePreviewDialog* zoomDialog_ = nullptr;
};
