#pragma once
// =====================================================================
//  MainWindow.h —— 双目视觉极简主窗口（零滚动条 + 按需弹窗）
// =====================================================================

#include <QMainWindow>
#include <QPoint>
#include <QString>
#include <QVector>

#include <string>
#include <thread>

#include "AppConfig.h"
#include "StereoPipeline.h"

class CalibInfoDialog;
class CameraPreviewDialog;
class ImagePreviewDialog;
class ImageViewWidget;
class PointCloudWidget;
class QCheckBox;
class QComboBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QTabWidget;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

private slots:
    void onDatasetChanged(int index);
    void onCalibrateClicked();
    void onRunClicked();
    void onOpenPairClicked();
    void onDeletePairClicked();
    void onExportClicked();
    void onOpenCloudClicked();
    void onOpenSettingsClicked();
    void onShowCalibDialogClicked();
    void onShowRectDialogClicked();
    void onShowCameraDialogClicked();
    void onDepthPixelHovered(int x, int y);
    void onDepthPixelLeft();
    void onDepthPixelClicked(int x, int y, Qt::MouseButton button);

private:
    struct RunResult {
        bool ok = false;
        bool usedAutoLaserRoi = false;
        QString errorMsg;
        StereoFrameOutput frame;
    };

    void setupUi();
    void applyConfigToUi(const AppConfig& cfg);
    AppConfig buildConfigFromUi() const;
    void reloadDatasetState();
    void resetFrameState();
    void refreshTestPairRange();
    void updatePairPreview();
    void updateCalibStatusUi();
    void updateDepthLegend(float nearM, float farM, bool valid);
    void clearMeasurement();
    void updateMeasureBar(const QString& hoverSuffix = QString());
    void setBusy(bool busy);
    void showStatus(const QString& text);
    void applyResult(const RunResult& res);
    void refreshRectDialog();
    void joinWorker();

    // 左侧控制栏
    QComboBox* datasetCombo_  = nullptr;
    QSpinBox* pairSpin_       = nullptr;
    QPushButton* deletePairBtn_ = nullptr;
    QPushButton* openPairBtn_ = nullptr;
    QLabel* sourceBadge_      = nullptr;
    QLabel* pairThumbLabel_   = nullptr;
    QComboBox* algoCombo_     = nullptr;
    QCheckBox* wlsCheck_      = nullptr;
    QCheckBox* laserRoiCheck_ = nullptr;
    QLabel* calibStatusBadge_ = nullptr;

    QPushButton* calibBtn_    = nullptr;
    QPushButton* runBtn_      = nullptr;
    QPushButton* exportBtn_    = nullptr;
    QPushButton* openCloudBtn_ = nullptr;
    QPushButton* settingsBtn_ = nullptr;
    QPushButton* calibDlgBtn_  = nullptr;
    QPushButton* rectDlgBtn_   = nullptr;
    QPushButton* cameraDlgBtn_ = nullptr;
    QLabel* statusLabel_       = nullptr;

    // 中央主视图与深度图例
    QTabWidget* imageTabs_       = nullptr;
    ImageViewWidget* depthView_  = nullptr;
    PointCloudWidget* cloudView_ = nullptr;
    QLabel* depthLegendNear_     = nullptr;
    QLabel* depthLegendFar_      = nullptr;
    QLabel* measureBar_          = nullptr;
    QLabel* cloudBar_            = nullptr;

    // 底部极简摘要条
    QLabel* errorBanner_      = nullptr;
    QLabel* sumValidRatio_    = nullptr;
    QLabel* sumMedianDepth_   = nullptr;
    QLabel* sumResolution_    = nullptr;
    QLabel* sumElapsed_       = nullptr;

    // 按需非模态弹窗
    CalibInfoDialog* calibDialog_     = nullptr;
    ImagePreviewDialog* rectDialog_   = nullptr;
    CameraPreviewDialog* cameraDialog_ = nullptr;

    // 会话状态与共享流水线
    AppConfig cfg_;
    StereoPipeline pipeline_;
    StereoFrameOutput lastFrame_;
    bool hasValidFrame_ = false;
    bool cloudExportedForFrame_ = false;
    bool isRunning_ = false;
    QVector<QPoint> measureImgPts_;
    QVector<cv::Vec3f> measure3DPts_;

    // 自定义选图模式
    bool useCustomPair_ = false;
    std::string customLeftPath_;
    std::string customRightPath_;
    QString lastBrowseDir_;

    std::thread workerThread_;
};
