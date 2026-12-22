#pragma once
// =====================================================================
//  SettingsDialog.h —— 图形化配置编辑器（直接修改并保存 config.yml 参数）
// =====================================================================

#include <QDialog>

#include "AppConfig.h"

class QDoubleSpinBox;
class QSpinBox;

class SettingsDialog : public QDialog {
    Q_OBJECT
public:
    explicit SettingsDialog(const AppConfig& initialCfg, QWidget* parent = nullptr);

    AppConfig config() const;

private slots:
    void resetDefaults();
    void onAcceptClicked();

private:
    void applyToControls(const AppConfig& cfg);

    AppConfig baseCfg_;

    // 1. 基础匹配参数
    QSpinBox* procWidthSpin_        = nullptr;
    QSpinBox* numDispSpin_          = nullptr;
    QSpinBox* blockSizeSpin_        = nullptr;

    // 2. 深度着色与点云导出
    QDoubleSpinBox* depthNearSpin_  = nullptr;
    QDoubleSpinBox* depthFarSpin_   = nullptr;
    QDoubleSpinBox* maxCloudSpin_   = nullptr;
    QSpinBox* plyStrideSpin_        = nullptr;
    QDoubleSpinBox* plyEdgeJumpSpin_= nullptr;

    // 2. WLS 滤波参数
    QDoubleSpinBox* wlsLambdaSpin_  = nullptr;
    QDoubleSpinBox* wlsSigmaSpin_   = nullptr;
    QDoubleSpinBox* wlsConfSpin_    = nullptr;
};
