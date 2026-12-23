#pragma once
// =====================================================================
//  CameraPreviewDialog.h —— 海康 MVS 双目相机实时预览非模态弹窗
// =====================================================================

#include <QDialog>
#include <QString>

#include <cstdint>
#include <thread>
#include <vector>

#include "AppConfig.h"
#include "MvCameraManager.h"

class ImageViewWidget;
class QCheckBox;
class QCloseEvent;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QShowEvent;
class QTimer;

class CameraPreviewDialog : public QDialog {
    Q_OBJECT
public:
    explicit CameraPreviewDialog(const AppConfig& cfg, QWidget* parent = nullptr);
    ~CameraPreviewDialog() override;

    // 供主窗口关闭前主动停流释放相机资源
    void stopPreview();

signals:
    void cameraConfigChanged(const QString& leftSerial,
                             const QString& rightSerial,
                             double previewFps);
    void captureSaved(bool isCalibration);

protected:
    void showEvent(QShowEvent* event) override;
    void closeEvent(QCloseEvent* event) override;

private slots:
    void onRefreshDevicesClicked();
    void onTogglePreviewClicked();
    void onCaptureModeChanged(int index);
    void onSaveCaptureClicked();
    void onRefreshTick();
    void onParamTargetChanged(int index);
    void onFpsChanged(double value);
    void onExposureAutoChanged(bool checked);
    void onExposureValueChanged(double value);
    void onGainAutoChanged(bool checked);
    void onGainValueChanged(double value);
    void onWhiteBalanceClicked();

private:
    enum class ParamTarget {
        Both = 0,
        LeftOnly = 1,
        RightOnly = 2
    };

    enum class CaptureMode {
        Calibration = 0,
        Object = 1
    };

    void setupUi();
    void populateDeviceCombos(const QString& preferredLeft, const QString& preferredRight);
    void startPreview();
    void updateActionButtonStates();
    void updateCaptureModeUi();
    void updateParamControlsState();
    void syncUiFromCameraParams();
    void showError(const QString& message);
    void clearError();
    std::vector<MvCameraChannel*> targetChannels();
    void joinSaveThread();

    AppConfig cfg_;
    std::vector<MvDeviceInfo> devices_;

    MvCameraChannel leftChannel_;
    MvCameraChannel rightChannel_;
    uint64_t leftSeq_ = 0;
    uint64_t rightSeq_ = 0;
    bool leftActive_ = false;
    bool rightActive_ = false;
    bool isPreviewing_ = false;
    bool isSaving_ = false;
    bool hasBalanceWhite_ = false;

    // 设备控制栏
    QPushButton* refreshBtn_ = nullptr;
    QComboBox* leftCombo_ = nullptr;
    QComboBox* rightCombo_ = nullptr;
    QPushButton* toggleBtn_ = nullptr;
    QComboBox* captureModeCombo_ = nullptr;
    QPushButton* saveCaptureBtn_ = nullptr;
    QLabel* captureCountLabel_ = nullptr;

    // 调参控制栏
    QComboBox* targetCombo_ = nullptr;
    QDoubleSpinBox* fpsSpin_ = nullptr;
    QCheckBox* expAutoCheck_ = nullptr;
    QDoubleSpinBox* expSpin_ = nullptr;
    QCheckBox* gainAutoCheck_ = nullptr;
    QDoubleSpinBox* gainSpin_ = nullptr;
    QPushButton* wbBtn_ = nullptr;

    // 状态与错误横幅
    QLabel* errorBanner_ = nullptr;
    QLabel* infoLabel_ = nullptr;

    // 左右预览画面与状态栏
    ImageViewWidget* leftView_ = nullptr;
    ImageViewWidget* rightView_ = nullptr;
    QLabel* leftStatusLabel_ = nullptr;
    QLabel* rightStatusLabel_ = nullptr;

    QTimer* refreshTimer_ = nullptr;
    std::thread saveThread_;
};
