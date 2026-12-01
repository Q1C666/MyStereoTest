#pragma once
// =====================================================================
//  ImageViewWidget.h —— 等比缩放图像显示控件（交互测距扩展点）
// =====================================================================

#include <QLabel>
#include <QPixmap>
#include <QString>

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/core.hpp>

class QResizeEvent;

class ImageViewWidget : public QLabel {
    Q_OBJECT
public:
    explicit ImageViewWidget(QWidget* parent = nullptr,
                             const QString& placeholder = QStringLiteral(u"点击“运行”生成图像"));

    void setSourcePixmap(const QPixmap& pixmap);
    void setMatBgr(const cv::Mat& bgr);
    void clearImage(const QString& message);

    static QPixmap matBgrToPixmap(const cv::Mat& bgr);

protected:
    void resizeEvent(QResizeEvent* event) override;

private:
    void updateScaledPixmap();

    QPixmap sourcePixmap_;
};
