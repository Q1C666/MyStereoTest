#pragma once
// =====================================================================
//  MainWindow.h —— 双目视觉极简主窗口（零滚动条 + 按需弹窗）
// =====================================================================

#include <QMainWindow>
#include <QString>

#include <string>
#include <thread>

#include "AppConfig.h"
#include "StereoPipeline.h"

class CalibInfoDialog;
class CameraPreviewDialog;
class ImagePreviewDialog;
class ImageViewWidget;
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
    void onExportClicked();
    void onSaveConfigClicked();
    void onOpenSettingsClicked();
    void onShowCalibDialogClicked();
    void onShowRectDialogClicked();
    void onShowCameraDialogClicked();

private:
    struct RunResult {
        bool ok = false;
        QString errorMsg;
        StereoFrameOutput frame;
    };

    void setupUi();
    void applyConfigToUi(const AppConfig& cfg);
    AppConfig buildConfigFromUi() const;
    void reloadDatasetState();
    void refreshTestPairRange();
    void updateCalibStatusUi();
    void applyResult(const RunResult& res);
    void refreshRectDialog();
    void joinWorker();

    // 顶部控制栏
    QComboBox* datasetCombo_  = nullptr;
    QSpinBox* pairSpin_       = nullptr;
    QPushButton* openPairBtn_ = nullptr;
    QLabel* sourceBadge_      = nullptr;
    QSpinBox* widthSpin_      = nullptr;
    QSpinBox* dispSpin_       = nullptr;
    QSpinBox* blockSpin_      = nullptr;
    QCheckBox* wlsCheck_      = nullptr;
    QCheckBox* autoDepthCheck_ = nullptr;
    QLabel* calibStatusBadge_ = nullptr;

    QPushButton* calibBtn_    = nullptr;
    QPushButton* runBtn_      = nullptr;
    QPushButton* exportBtn_   = nullptr;
    QPushButton* saveCfgBtn_  = nullptr;
    QPushButton* settingsBtn_ = nullptr;
    QPushButton* calibDlgBtn_  = nullptr;
    QPushButton* rectDlgBtn_   = nullptr;
    QPushButton* cameraDlgBtn_ = nullptr;
    QLabel* statusLabel_       = nullptr;

    // 中央主视图
    QTabWidget* imageTabs_       = nullptr;
    ImageViewWidget* depthView_  = nullptr;
    ImageViewWidget* dispView_   = nullptr;

    // 底部极简摘要条
    QLabel* errorBanner_      = nullptr;
    QLabel* sumBaseline_      = nullptr;
    QLabel* sumValidRatio_    = nullptr;
    QLabel* sumMedianDepth_   = nullptr;
    QLabel* sumStereoRms_     = nullptr;
    QLabel* sumResolution_    = nullptr;
    QLabel* sumFocal_         = nullptr;
    QLabel* sumCenter3D_      = nullptr;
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
    bool isRunning_ = false;

    // 自定义选图模式
    bool useCustomPair_ = false;
    std::string customLeftPath_;
    std::string customRightPath_;
    QString lastBrowseDir_;

    std::thread workerThread_;
};
