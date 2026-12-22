// =====================================================================
//  main.cpp —— MyStereoGui 界面程序入口
// =====================================================================

#include "MainWindow.h"

#include <QApplication>
#include <QFont>

namespace {

void applyCleanLightTheme(QApplication& app) {
    QFont uiFont(QStringLiteral(u"Microsoft YaHei UI"), 9);
    uiFont.setStyleHint(QFont::SansSerif);
    app.setFont(uiFont);

    // 保留 Qt 6 原生 Windows 11 控件样式（确保下拉框箭头、数字微调器、勾选框清晰自然），
    // 仅统一容器层级、留白、按钮与标签页的清爽浅色视觉。
    app.setStyleSheet(QStringLiteral(uR"(
        QMainWindow, QDialog, QWidget#rootWidget {
            background-color: #F3F4F6;
            color: #111827;
            font-family: "Microsoft YaHei UI", "Segoe UI", sans-serif;
            font-size: 12.5px;
        }
        QFrame#sidePanel, QFrame#bottomBar, QFrame#camCtrlBar, QFrame.card, QFrame.camCard, QFrame#depthLegendCard {
            background-color: #FFFFFF;
            border: 1px solid #E5E7EB;
            border-radius: 8px;
        }
        QFrame.dividerH {
            background-color: #ECEEF2;
            border: none;
            max-height: 1px;
            min-height: 1px;
        }
        QFrame.dividerV {
            background-color: #E5E7EB;
            border: none;
            max-width: 1px;
            min-width: 1px;
        }
        QFrame.paramChip {
            background-color: #F9FAFB;
            border: 1px solid #E5E7EB;
            border-radius: 6px;
        }
        QLabel.appTitle {
            font-size: 15px;
            font-weight: 700;
            color: #111827;
        }
        QLabel.cardTitle, QLabel.camHeader {
            font-size: 13px;
            font-weight: 700;
            color: #111827;
        }
        QLabel.sectionTitle {
            font-size: 11.5px;
            font-weight: 600;
            color: #6B7280;
        }
        QLabel.subHeading, QLabel.hint {
            font-size: 11px;
            color: #6B7280;
        }
        QLabel.sumKey, QLabel.chipKey {
            font-size: 10.5px;
            color: #6B7280;
        }
        QLabel.sumVal {
            font-size: 13px;
            font-weight: 600;
            color: #111827;
            font-family: "Consolas", "Microsoft YaHei UI", sans-serif;
        }
        QLabel.chipVal {
            font-size: 11.5px;
            font-weight: 600;
            color: #111827;
            font-family: "Consolas", "Cascadia Mono", monospace;
        }
        QLabel.matCell {
            background-color: #F9FAFB;
            border: 1px solid #E5E7EB;
            border-radius: 5px;
            padding: 5px 6px;
            font-family: "Consolas", "Cascadia Mono", monospace;
            font-size: 12px;
            color: #111827;
        }
        QLabel.camStats {
            font-size: 11.5px;
            color: #4B5563;
            font-family: "Consolas", "Microsoft YaHei UI", sans-serif;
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
        QLabel.errorBanner {
            background-color: #FEF2F2;
            color: #B91C1C;
            border: 1px solid #FECACA;
            border-radius: 7px;
            padding: 7px 12px;
            font-size: 12px;
        }
        QPushButton#runBtn, QPushButton#primaryCamBtn, QPushButton#runCalibBtn, QPushButton#applyBtn {
            background-color: #1677FF;
            color: #FFFFFF;
            font-weight: 600;
            border: none;
            border-radius: 6px;
            padding: 5px 14px;
        }
        QPushButton#runBtn:hover, QPushButton#primaryCamBtn:hover, QPushButton#runCalibBtn:hover, QPushButton#applyBtn:hover {
            background-color: #4096FF;
        }
        QPushButton#runBtn:pressed, QPushButton#primaryCamBtn:pressed, QPushButton#runCalibBtn:pressed, QPushButton#applyBtn:pressed {
            background-color: #0958D9;
        }
        QPushButton#runBtn:disabled, QPushButton#primaryCamBtn:disabled, QPushButton#runCalibBtn:disabled, QPushButton#applyBtn:disabled {
            background-color: #93C5FD;
            color: #FFFFFF;
        }
        QPushButton#primaryCamBtn[streaming="true"] {
            background-color: #DC2626;
        }
        QPushButton#primaryCamBtn[streaming="true"]:hover {
            background-color: #EF4444;
        }
        QPushButton#primaryCamBtn[streaming="true"]:pressed {
            background-color: #B91C1C;
        }
        QPushButton.secBtn, QPushButton.secCamBtn {
            background-color: #FFFFFF;
            color: #1F2937;
            border: 1px solid #D1D5DB;
            border-radius: 6px;
            padding: 4px 10px;
            font-weight: 500;
        }
        QPushButton.secBtn:hover, QPushButton.secCamBtn:hover {
            background-color: #F9FAFB;
            border-color: #9CA3AF;
        }
        QPushButton.secBtn:pressed, QPushButton.secCamBtn:pressed {
            background-color: #F3F4F6;
        }
        QPushButton.secBtn:disabled, QPushButton.secCamBtn:disabled {
            background-color: #F9FAFB;
            border-color: #E5E7EB;
            color: #9CA3AF;
        }
        QTabWidget::pane {
            border: 1px solid #E5E7EB;
            border-radius: 8px;
            background-color: #FFFFFF;
            padding: 8px;
            top: -1px;
        }
        QTabBar::tab {
            background-color: transparent;
            color: #6B7280;
            border: none;
            border-bottom: 2px solid transparent;
            padding: 7px 16px;
            margin-right: 4px;
            font-weight: 600;
        }
        QTabBar::tab:hover {
            color: #111827;
        }
        QTabBar::tab:selected {
            color: #1677FF;
            border-bottom: 2px solid #1677FF;
        }
    )"));
}

}  // namespace

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    applyCleanLightTheme(app);
    MainWindow w;
    w.show();
    return app.exec();
}
