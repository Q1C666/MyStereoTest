// =====================================================================
//  SettingsDialog.cpp —— 图形化配置编辑器实现
// =====================================================================

#include "SettingsDialog.h"

#include <QDoubleSpinBox>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>

#include <algorithm>

SettingsDialog::SettingsDialog(const AppConfig& initialCfg, QWidget* parent)
    : QDialog(parent), baseCfg_(initialCfg) {
    setWindowTitle(QStringLiteral(u"参数设置（config.yml）"));
    resize(560, 480);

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
        QPushButton#applyBtn {
            background-color: #2563EB;
            color: #FFFFFF;
            font-weight: 600;
            border: none;
            border-radius: 6px;
            padding: 6px 16px;
        }
        QPushButton#applyBtn:hover { background-color: #1D4ED8; }
        QPushButton.secBtn {
            background-color: #FFFFFF;
            color: #1E293B;
            border: 1px solid #CBD5E1;
            border-radius: 6px;
            padding: 6px 14px;
            font-weight: 600;
        }
        QPushButton.secBtn:hover { background-color: #EFF6FF; border-color: #93C5FD; }
    )"));

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(14, 14, 14, 14);
    root->setSpacing(10);

    auto makeSpin = [&](int minV, int maxV, int step, QWidget* p) {
        auto* sp = new QSpinBox(p);
        sp->setRange(minV, maxV);
        sp->setSingleStep(step);
        sp->setMinimumWidth(120);
        sp->setFixedHeight(28);
        return sp;
    };

    auto makeDoubleSpin = [&](double minV, double maxV, double step, int decimals, QWidget* p) {
        auto* sp = new QDoubleSpinBox(p);
        sp->setRange(minV, maxV);
        sp->setSingleStep(step);
        sp->setDecimals(decimals);
        sp->setMinimumWidth(120);
        sp->setFixedHeight(28);
        return sp;
    };

    auto makeCard = [&](const QString& titleText, const QString& hintText, QGridLayout*& gridOut) {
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

        gridOut = new QGridLayout();
        gridOut->setHorizontalSpacing(14);
        gridOut->setVerticalSpacing(7);
        gridOut->setColumnStretch(0, 1);
        v->addLayout(gridOut);

        root->addWidget(card);
        return card;
    };

    auto addRow = [](QGridLayout* grid, int row, const QString& labelText, QWidget* editor) {
        auto* lbl = new QLabel(labelText, grid->parentWidget());
        grid->addWidget(lbl, row, 0);
        grid->addWidget(editor, row, 1, Qt::AlignRight);
    };

    // 1. 深度着色与点云导出
    {
        QGridLayout* g = nullptr;
        QFrame* c = makeCard(
            QStringLiteral(u"深度着色与点云导出"),
            QStringLiteral(u"控制深度图伪彩范围及 .ply 点云过滤"),
            g);

        depthNearSpin_ = makeDoubleSpin(0.05, 50.0, 0.1, 2, c);
        depthFarSpin_  = makeDoubleSpin(0.5, 100.0, 0.5, 2, c);
        maxCloudSpin_  = makeDoubleSpin(0.5, 100.0, 0.5, 2, c);
        plyStrideSpin_ = makeSpin(1, 16, 1, c);

        addRow(g, 0, QStringLiteral(u"深度图最近色标（米）："), depthNearSpin_);
        addRow(g, 1, QStringLiteral(u"深度图最远色标（米）："), depthFarSpin_);
        addRow(g, 2, QStringLiteral(u"点云保留最大深度（米）："), maxCloudSpin_);
        addRow(g, 3, QStringLiteral(u"点云抽稀步长（1=全密度，2=隔点）："), plyStrideSpin_);
    }

    // 2. WLS 滤波参数
    {
        QGridLayout* g = nullptr;
        QFrame* c = makeCard(
            QStringLiteral(u"WLS 滤波参数"),
            QStringLiteral(u"在主界面勾选“WLS 去噪滤波”时生效"),
            g);

        wlsLambdaSpin_ = makeDoubleSpin(100.0, 50000.0, 500.0, 0, c);
        wlsSigmaSpin_  = makeDoubleSpin(0.1, 5.0, 0.1, 2, c);

        addRow(g, 0, QStringLiteral(u"平滑强度 Lambda（典型 8000）："), wlsLambdaSpin_);
        addRow(g, 1, QStringLiteral(u"边缘敏感度 Sigma（越小越贴合边界）："), wlsSigmaSpin_);
    }

    // 3. 棋盘格标定板尺寸
    {
        QGridLayout* g = nullptr;
        QFrame* c = makeCard(
            QStringLiteral(u"棋盘格标定板尺寸"),
            QStringLiteral(u"仅在勾选“强制重标定”时使用"),
            g);

        boardColsSpin_  = makeSpin(2, 30, 1, c);
        boardRowsSpin_  = makeSpin(2, 30, 1, c);
        squareSizeSpin_ = makeDoubleSpin(0.001, 1.0, 0.005, 4, c);

        addRow(g, 0, QStringLiteral(u"内角点列数（非方格数）："), boardColsSpin_);
        addRow(g, 1, QStringLiteral(u"内角点行数（非方格数）："), boardRowsSpin_);
        addRow(g, 2, QStringLiteral(u"单格物理边长（米）："), squareSizeSpin_);
    }

    root->addStretch();

    // 底部按钮行
    auto* btnRow = new QHBoxLayout();
    btnRow->setSpacing(8);

    auto* resetBtn = new QPushButton(QStringLiteral(u"恢复出厂默认"), this);
    resetBtn->setProperty("class", "secBtn");
    auto* cancelBtn = new QPushButton(QStringLiteral(u"取消"), this);
    cancelBtn->setProperty("class", "secBtn");
    auto* applyBtn = new QPushButton(QStringLiteral(u"应用并保存"), this);
    applyBtn->setObjectName(QStringLiteral(u"applyBtn"));
    applyBtn->setDefault(true);

    btnRow->addWidget(resetBtn);
    btnRow->addStretch();
    btnRow->addWidget(cancelBtn);
    btnRow->addWidget(applyBtn);
    root->addLayout(btnRow);

    connect(resetBtn, &QPushButton::clicked, this, &SettingsDialog::resetDefaults);
    connect(cancelBtn, &QPushButton::clicked, this, &QDialog::reject);
    connect(applyBtn, &QPushButton::clicked, this, &SettingsDialog::onAcceptClicked);

    applyToControls(baseCfg_);
}

void SettingsDialog::applyToControls(const AppConfig& cfg) {
    depthNearSpin_->setValue(cfg.depthNearM);
    depthFarSpin_->setValue(cfg.depthFarM);
    maxCloudSpin_->setValue(cfg.maxCloudDepthM);
    plyStrideSpin_->setValue(cfg.plyStride);

    wlsLambdaSpin_->setValue(cfg.matcher.wlsLambda);
    wlsSigmaSpin_->setValue(cfg.matcher.wlsSigma);

    boardColsSpin_->setValue(cfg.boardSize.width);
    boardRowsSpin_->setValue(cfg.boardSize.height);
    squareSizeSpin_->setValue(cfg.squareSizeM);
}

void SettingsDialog::resetDefaults() {
    applyToControls(AppConfig{});
}

void SettingsDialog::onAcceptClicked() {
    if (depthFarSpin_->value() <= depthNearSpin_->value()) {
        depthFarSpin_->setValue(depthNearSpin_->value() + 0.5);
    }
    accept();
}

AppConfig SettingsDialog::config() const {
    AppConfig cfg = baseCfg_;
    cfg.depthNearM        = static_cast<float>(depthNearSpin_->value());
    cfg.depthFarM         = std::max(cfg.depthNearM + 0.5f, static_cast<float>(depthFarSpin_->value()));
    cfg.maxCloudDepthM    = static_cast<float>(maxCloudSpin_->value());
    cfg.plyStride         = plyStrideSpin_->value();

    cfg.matcher.wlsLambda = wlsLambdaSpin_->value();
    cfg.matcher.wlsSigma  = wlsSigmaSpin_->value();
    cfg.matcher.sanitize();

    cfg.boardSize         = cv::Size(boardColsSpin_->value(), boardRowsSpin_->value());
    cfg.squareSizeM       = static_cast<float>(squareSizeSpin_->value());
    return cfg;
}
