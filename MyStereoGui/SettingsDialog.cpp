// =====================================================================
//  SettingsDialog.cpp —— 图形化配置编辑器实现
// =====================================================================

#include "SettingsDialog.h"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QEnterEvent>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QToolTip>
#include <QVBoxLayout>

#include <algorithm>

namespace {

// 轻量圆形问号提示图标：鼠标移入立即弹出说明（无需等待系统默认 tooltip 延迟）
class HelpBadge final : public QLabel {
public:
    HelpBadge(const QString& tipText, QWidget* parent) : QLabel(QStringLiteral(u"?"), parent) {
        setFixedSize(13, 13);
        setAlignment(Qt::AlignCenter);
        setCursor(Qt::WhatsThisCursor);
        setToolTip(tipText);
        setStyleSheet(QStringLiteral(
            u"QLabel { color: #9CA3AF; background-color: transparent; border: 1px solid #D1D5DB;"
            u"border-radius: 6px; font-size: 9px; font-weight: 600; padding-bottom: 1px; }"
            u"QLabel:hover { color: #2563EB; border-color: #93C5FD; background-color: #EFF6FF; }"));
    }

protected:
    void enterEvent(QEnterEvent* event) override {
        QLabel::enterEvent(event);
        QToolTip::showText(mapToGlobal(QPoint(width() + 6, height() / 2)), toolTip(), this);
    }

    void leaveEvent(QEvent* event) override {
        QLabel::leaveEvent(event);
        QToolTip::hideText();
    }
};

}  // namespace

SettingsDialog::SettingsDialog(const AppConfig& initialCfg, QWidget* parent)
    : QDialog(parent), baseCfg_(initialCfg) {
    setWindowTitle(QStringLiteral(u"参数设置（config.yml）"));
    resize(540, 650);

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

    auto addRow = [&](QGridLayout* grid, int row, const QString& labelText,
                      const QString& tipText, QWidget* editor) {
        auto* holder = new QWidget(grid->parentWidget());
        auto* h = new QHBoxLayout(holder);
        h->setContentsMargins(0, 0, 0, 0);
        h->setSpacing(5);
        auto* lbl = new QLabel(labelText, holder);
        h->addWidget(lbl);
        if (!tipText.isEmpty()) {
            h->addWidget(new HelpBadge(tipText, holder));
        }
        h->addStretch();
        grid->addWidget(holder, row, 0);
        grid->addWidget(editor, row, 1, Qt::AlignRight);
        return lbl;
    };

    auto addCheckRow = [&](QGridLayout* grid, int row, QCheckBox* cb, const QString& tipText) {
        auto* holder = new QWidget(grid->parentWidget());
        auto* h = new QHBoxLayout(holder);
        h->setContentsMargins(0, 0, 0, 0);
        h->setSpacing(5);
        h->addWidget(cb);
        if (!tipText.isEmpty()) {
            h->addWidget(new HelpBadge(tipText, holder));
        }
        h->addStretch();
        grid->addWidget(holder, row, 0, 1, 2);
    };

    // 1. 基础匹配参数
    {
        QGridLayout* g = nullptr;
        QFrame* c = makeCard(
            QStringLiteral(u"基础匹配参数"),
            QStringLiteral(u"控制缩放宽度与 SGBM 视差搜索窗口"),
            g);

        procWidthSpin_    = makeSpin(320, 3200, 100, c);
        autoNumDispCheck_ = new QCheckBox(QStringLiteral(u"自动视差范围"), c);
        numDispSpin_      = makeSpin(16, 1024, 16, c);
        blockSizeSpin_    = makeSpin(3, 21, 2, c);

        addRow(g, 0, QStringLiteral(u"处理宽度（像素）"), QString(), procWidthSpin_);
        addCheckRow(g, 1, autoNumDispCheck_,
                    QStringLiteral(u"粗搜自适应任意夹角与近/远景"));
        numDispLabel_ = addRow(g, 2, QStringLiteral(u"手动视差搜索范围"),
                               QStringLiteral(u"16 的倍数"),
                               numDispSpin_);
        addRow(g, 3, QStringLiteral(u"匹配块边长"),
               QStringLiteral(u"奇数，典型 5"),
               blockSizeSpin_);
    }

    // 2. 深度着色与点云导出
    {
        QGridLayout* g = nullptr;
        QFrame* c = makeCard(
            QStringLiteral(u"深度着色与点云导出"),
            QStringLiteral(u"控制深度图伪彩范围及 .ply 点云过滤"),
            g);

        autoDepthCheck_    = new QCheckBox(QStringLiteral(u"自动色标"), c);
        depthNearSpin_     = makeDoubleSpin(0.02, 50.0, 0.05, 2, c);
        depthFarSpin_      = makeDoubleSpin(0.05, 100.0, 0.10, 2, c);
        autoMaxCloudCheck_ = new QCheckBox(QStringLiteral(u"自动点云最大深度"), c);
        maxCloudSpin_      = makeDoubleSpin(0.10, 100.0, 0.10, 2, c);
        plyStrideSpin_     = makeSpin(1, 16, 1, c);
        plyEdgeJumpSpin_   = makeDoubleSpin(0.0, 20.0, 0.5, 1, c);

        addCheckRow(g, 0, autoDepthCheck_,
                    QStringLiteral(u"按当前帧 5%~95% 有效深度自动适配"));
        depthNearLabel_ = addRow(g, 1, QStringLiteral(u"深度图最近色标（米）"), QString(), depthNearSpin_);
        depthFarLabel_  = addRow(g, 2, QStringLiteral(u"深度图最远色标（米）"), QString(), depthFarSpin_);
        addCheckRow(g, 3, autoMaxCloudCheck_,
                    QStringLiteral(u"按当前帧 98% 深度自动截断远噪"));
        maxCloudLabel_  = addRow(g, 4, QStringLiteral(u"点云保留最大深度（米）"), QString(), maxCloudSpin_);
        addRow(g, 5, QStringLiteral(u"点云抽稀步长"),
               QStringLiteral(u"1=全密度，2=隔点"),
               plyStrideSpin_);
        addRow(g, 6, QStringLiteral(u"边缘深度跳变剔除（%）"),
               QStringLiteral(u"0=关闭；剔除前背景交界深度跳变飞点"),
               plyEdgeJumpSpin_);
    }

    // 3. WLS 滤波参数
    {
        QGridLayout* g = nullptr;
        QFrame* c = makeCard(
            QStringLiteral(u"WLS 滤波参数"),
            QStringLiteral(u"在主界面勾选“WLS 滤波”时生效"),
            g);

        wlsLambdaSpin_ = makeDoubleSpin(100.0, 50000.0, 500.0, 0, c);
        wlsSigmaSpin_  = makeDoubleSpin(0.1, 5.0, 0.1, 2, c);
        wlsConfSpin_   = makeDoubleSpin(0.0, 255.0, 8.0, 0, c);

        addRow(g, 0, QStringLiteral(u"平滑强度 Lambda"),
               QStringLiteral(u"典型 8000"),
               wlsLambdaSpin_);
        addRow(g, 1, QStringLiteral(u"边缘敏感度 Sigma"),
               QStringLiteral(u"越小越贴合边界"),
               wlsSigmaSpin_);
        addRow(g, 2, QStringLiteral(u"置信度过滤阈值"),
               QStringLiteral(u"0~255，0=关闭"),
               wlsConfSpin_);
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

    auto syncAuto = [this](bool) { updateAutoControlsEnabled(); };
    connect(autoNumDispCheck_,  &QCheckBox::toggled, this, syncAuto);
    connect(autoDepthCheck_,    &QCheckBox::toggled, this, syncAuto);
    connect(autoMaxCloudCheck_, &QCheckBox::toggled, this, syncAuto);
    connect(resetBtn, &QPushButton::clicked, this, &SettingsDialog::resetDefaults);
    connect(cancelBtn, &QPushButton::clicked, this, &QDialog::reject);
    connect(applyBtn, &QPushButton::clicked, this, &SettingsDialog::onAcceptClicked);

    applyToControls(baseCfg_);
}

void SettingsDialog::applyToControls(const AppConfig& cfg) {
    procWidthSpin_->setValue(std::clamp(cfg.procWidth, procWidthSpin_->minimum(), procWidthSpin_->maximum()));
    autoNumDispCheck_->setChecked(cfg.matcher.autoNumDisp);
    numDispSpin_->setValue(std::clamp(cfg.matcher.numDisp, numDispSpin_->minimum(), numDispSpin_->maximum()));
    blockSizeSpin_->setValue(std::clamp(cfg.matcher.blockSize, blockSizeSpin_->minimum(), blockSizeSpin_->maximum()));

    autoDepthCheck_->setChecked(cfg.autoDepthRange);
    depthNearSpin_->setValue(cfg.depthNearM);
    depthFarSpin_->setValue(cfg.depthFarM);
    autoMaxCloudCheck_->setChecked(cfg.autoMaxCloudDepth);
    maxCloudSpin_->setValue(cfg.maxCloudDepthM);
    plyStrideSpin_->setValue(cfg.plyStride);
    plyEdgeJumpSpin_->setValue(cfg.plyEdgeJumpPct);

    wlsLambdaSpin_->setValue(cfg.matcher.wlsLambda);
    wlsSigmaSpin_->setValue(cfg.matcher.wlsSigma);
    wlsConfSpin_->setValue(cfg.matcher.wlsConfidenceThresh);
    updateAutoControlsEnabled();
}

void SettingsDialog::updateAutoControlsEnabled() {
    const bool manualDisp = !autoNumDispCheck_->isChecked();
    numDispLabel_->setEnabled(manualDisp);
    numDispSpin_->setEnabled(manualDisp);

    const bool manualDepth = !autoDepthCheck_->isChecked();
    depthNearLabel_->setEnabled(manualDepth);
    depthNearSpin_->setEnabled(manualDepth);
    depthFarLabel_->setEnabled(manualDepth);
    depthFarSpin_->setEnabled(manualDepth);

    const bool manualCloud = !autoMaxCloudCheck_->isChecked();
    maxCloudLabel_->setEnabled(manualCloud);
    maxCloudSpin_->setEnabled(manualCloud);
}

void SettingsDialog::resetDefaults() {
    applyToControls(AppConfig{});
}

void SettingsDialog::onAcceptClicked() {
    if (depthFarSpin_->value() <= depthNearSpin_->value() + 0.02) {
        depthFarSpin_->setValue(depthNearSpin_->value() + 0.05);
    }
    accept();
}

AppConfig SettingsDialog::config() const {
    AppConfig cfg = baseCfg_;
    cfg.procWidth         = procWidthSpin_->value();
    cfg.matcher.autoNumDisp = autoNumDispCheck_->isChecked();
    cfg.matcher.numDisp   = numDispSpin_->value();
    cfg.matcher.blockSize = blockSizeSpin_->value();

    cfg.autoDepthRange    = autoDepthCheck_->isChecked();
    cfg.depthNearM        = static_cast<float>(depthNearSpin_->value());
    cfg.depthFarM         = std::max(cfg.depthNearM + 0.02f, static_cast<float>(depthFarSpin_->value()));
    cfg.autoMaxCloudDepth = autoMaxCloudCheck_->isChecked();
    cfg.maxCloudDepthM    = static_cast<float>(maxCloudSpin_->value());
    cfg.plyStride         = plyStrideSpin_->value();
    cfg.plyEdgeJumpPct    = static_cast<float>(plyEdgeJumpSpin_->value());

    cfg.matcher.wlsLambda = wlsLambdaSpin_->value();
    cfg.matcher.wlsSigma  = wlsSigmaSpin_->value();
    cfg.matcher.wlsConfidenceThresh = wlsConfSpin_->value();
    cfg.matcher.sanitize();
    return cfg;
}
