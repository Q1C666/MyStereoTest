#pragma once
// =====================================================================
//  ImageViewWidget.h —— 等比缩放图像显示控件（交互测距扩展点）
// =====================================================================

#include <QLabel>
#include <QPixmap>
#include <QPoint>
#include <QString>
#include <QVector>

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/core.hpp>

class QEvent;
class QMouseEvent;
class QPaintEvent;
class QResizeEvent;

class ImageViewWidget : public QLabel {
    Q_OBJECT
public:
    explicit ImageViewWidget(QWidget* parent = nullptr,
                             const QString& placeholder = QStringLiteral(u"点击“运行”生成图像"));

    void setSourcePixmap(const QPixmap& pixmap);
    void setMatBgr(const cv::Mat& bgr);
    void clearImage(const QString& message);

    void setPixelInteractionEnabled(bool enabled);
    void setMeasureOverlay(const QVector<QPoint>& imagePts, const QString& labelText);
    void clearMeasureOverlay();

    static QPixmap matBgrToPixmap(const cv::Mat& bgr);

signals:
    void pixelHovered(int x, int y);
    void pixelLeft();
    void pixelClicked(int x, int y, Qt::MouseButton button);

protected:
    void resizeEvent(QResizeEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void leaveEvent(QEvent* event) override;
    void paintEvent(QPaintEvent* event) override;

private:
    void updateScaledPixmap();
    bool mapWidgetToImagePixel(const QPointF& pos, QPoint& outPixel) const;
    QPointF mapImagePixelToWidget(const QPoint& px) const;

    QPixmap sourcePixmap_;
    bool pixelInteractionEnabled_ = false;
    bool hasHoverPixel_ = false;
    QPoint hoverPixel_;
    QPointF hoverWidgetPos_;
    QVector<QPoint> measurePoints_;
    QString measureLabel_;
};
