// =====================================================================
//  ImageViewWidget.cpp —— 等比缩放图像显示控件实现
// =====================================================================

#include "ImageViewWidget.h"

#include <opencv2/imgproc.hpp>

#include <QImage>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>
#include <QResizeEvent>

#include <algorithm>
#include <cmath>

ImageViewWidget::ImageViewWidget(QWidget* parent, const QString& placeholder)
    : QLabel(parent) {
    setAlignment(Qt::AlignCenter);
    setMinimumSize(320, 220);
    setStyleSheet(QStringLiteral(
        u"background-color: #1C1F26; color: #9CA3AF; border: 1px solid #E5E7EB; border-radius: 6px; font-size: 13px;"));
    setText(placeholder);
}

void ImageViewWidget::setSourcePixmap(const QPixmap& pixmap) {
    sourcePixmap_ = pixmap;
    if (sourcePixmap_.isNull()) {
        setPixmap(QPixmap());
        return;
    }
    updateScaledPixmap();
}

void ImageViewWidget::setMatBgr(const cv::Mat& bgr) {
    setSourcePixmap(matBgrToPixmap(bgr));
}

void ImageViewWidget::clearImage(const QString& message) {
    sourcePixmap_ = QPixmap();
    hasHoverPixel_ = false;
    measurePoints_.clear();
    measureLabel_.clear();
    setPixmap(QPixmap());
    setText(message);
}

void ImageViewWidget::setPixelInteractionEnabled(bool enabled) {
    pixelInteractionEnabled_ = enabled;
    setMouseTracking(enabled);
    setCursor(enabled ? Qt::CrossCursor : Qt::ArrowCursor);
}

void ImageViewWidget::setMeasureOverlay(const QVector<QPoint>& imagePts, const QString& labelText) {
    measurePoints_ = imagePts;
    measureLabel_ = labelText;
    update();
}

void ImageViewWidget::clearMeasureOverlay() {
    if (measurePoints_.isEmpty() && measureLabel_.isEmpty()) {
        return;
    }
    measurePoints_.clear();
    measureLabel_.clear();
    update();
}

QPixmap ImageViewWidget::matBgrToPixmap(const cv::Mat& bgr) {
    if (bgr.empty()) {
        return QPixmap();
    }
    cv::Mat rgb;
    if (bgr.channels() == 3) {
        cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    } else if (bgr.channels() == 1) {
        cv::cvtColor(bgr, rgb, cv::COLOR_GRAY2RGB);
    } else if (bgr.channels() == 4) {
        cv::cvtColor(bgr, rgb, cv::COLOR_BGRA2RGB);
    } else {
        return QPixmap();
    }
    QImage img(rgb.data, rgb.cols, rgb.rows, static_cast<int>(rgb.step), QImage::Format_RGB888);
    return QPixmap::fromImage(img);
}

void ImageViewWidget::resizeEvent(QResizeEvent* event) {
    QLabel::resizeEvent(event);
    updateScaledPixmap();
}

bool ImageViewWidget::mapWidgetToImagePixel(const QPointF& pos, QPoint& outPixel) const {
    if (sourcePixmap_.isNull()) {
        return false;
    }
    const QPixmap cur = pixmap();
    if (cur.isNull()) {
        return false;
    }
    const QSizeF dispSize = cur.deviceIndependentSize();
    if (dispSize.width() < 1.0 || dispSize.height() < 1.0) {
        return false;
    }
    const QRect cr = contentsRect();
    const double ox = cr.x() + (cr.width() - dispSize.width()) * 0.5;
    const double oy = cr.y() + (cr.height() - dispSize.height()) * 0.5;
    const double rx = (pos.x() - ox) / dispSize.width();
    const double ry = (pos.y() - oy) / dispSize.height();
    if (rx < 0.0 || rx >= 1.0 || ry < 0.0 || ry >= 1.0) {
        return false;
    }
    const int px = std::clamp(static_cast<int>(rx * sourcePixmap_.width()), 0, sourcePixmap_.width() - 1);
    const int py = std::clamp(static_cast<int>(ry * sourcePixmap_.height()), 0, sourcePixmap_.height() - 1);
    outPixel = QPoint(px, py);
    return true;
}

QPointF ImageViewWidget::mapImagePixelToWidget(const QPoint& px) const {
    const QPixmap cur = pixmap();
    const QSizeF dispSize = cur.deviceIndependentSize();
    const QRect cr = contentsRect();
    const double ox = cr.x() + (cr.width() - dispSize.width()) * 0.5;
    const double oy = cr.y() + (cr.height() - dispSize.height()) * 0.5;
    const double wx = ox + (px.x() + 0.5) * dispSize.width() / std::max(1, sourcePixmap_.width());
    const double wy = oy + (px.y() + 0.5) * dispSize.height() / std::max(1, sourcePixmap_.height());
    return QPointF(wx, wy);
}

void ImageViewWidget::mouseMoveEvent(QMouseEvent* event) {
    QLabel::mouseMoveEvent(event);
    if (!pixelInteractionEnabled_) {
        return;
    }
    QPoint px;
    if (mapWidgetToImagePixel(event->position(), px)) {
        hasHoverPixel_ = true;
        hoverPixel_ = px;
        hoverWidgetPos_ = event->position();
        update();
        emit pixelHovered(px.x(), px.y());
    } else if (hasHoverPixel_) {
        hasHoverPixel_ = false;
        update();
        emit pixelLeft();
    }
}

void ImageViewWidget::mousePressEvent(QMouseEvent* event) {
    QLabel::mousePressEvent(event);
    if (!pixelInteractionEnabled_) {
        return;
    }
    if (event->button() == Qt::RightButton) {
        emit pixelClicked(-1, -1, Qt::RightButton);
        return;
    }
    QPoint px;
    if (mapWidgetToImagePixel(event->position(), px)) {
        emit pixelClicked(px.x(), px.y(), event->button());
    }
}

void ImageViewWidget::leaveEvent(QEvent* event) {
    QLabel::leaveEvent(event);
    if (pixelInteractionEnabled_) {
        if (hasHoverPixel_) {
            hasHoverPixel_ = false;
            update();
        }
        emit pixelLeft();
    }
}

void ImageViewWidget::paintEvent(QPaintEvent* event) {
    QLabel::paintEvent(event);
    if (sourcePixmap_.isNull() || pixmap().isNull()) {
        return;
    }
    if (measurePoints_.isEmpty() && !(pixelInteractionEnabled_ && hasHoverPixel_)) {
        return;
    }

    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    QVector<QPointF> wPts;
    wPts.reserve(measurePoints_.size());
    for (const QPoint& pt : measurePoints_) {
        wPts.push_back(mapImagePixelToWidget(pt));
    }

    // 选完起点 A 后，悬停时绘制一条淡淡的虚线连向当前鼠标像素，方便贴齐物体边缘
    if (wPts.size() == 1 && pixelInteractionEnabled_ && hasHoverPixel_) {
        const QPointF curW = mapImagePixelToWidget(hoverPixel_);
        p.setPen(QPen(QColor(255, 255, 255, 110), 2.5, Qt::SolidLine));
        p.drawLine(wPts[0], curW);
        p.setPen(QPen(QColor(239, 68, 68, 150), 1.5, Qt::DashLine));
        p.drawLine(wPts[0], curW);
    }

    if (wPts.size() >= 2) {
        p.setPen(QPen(QColor(239, 68, 68), 2.0));
        p.drawLine(wPts[0], wPts[1]);
    }

    for (const QPointF& wp : wPts) {
        p.setPen(QPen(Qt::white, 2.0));
        p.setBrush(QColor(239, 68, 68));
        p.drawEllipse(wp, 4.5, 4.5);
    }

    if (wPts.size() >= 2 && !measureLabel_.isEmpty()) {
        const QPointF mid = 0.5 * (wPts[0] + wPts[1]);
        QFont f = font();
        f.setBold(true);
        f.setPointSizeF(9.5);
        p.setFont(f);
        const QRect textRc = p.fontMetrics().boundingRect(measureLabel_).adjusted(-7, -4, 7, 4);
        QRectF box(mid.x() - textRc.width() * 0.5, mid.y() - textRc.height() - 8.0,
                   textRc.width(), textRc.height());
        const QRect cr = contentsRect().adjusted(4, 4, -4, -4);
        if (box.left() < cr.left()) box.moveLeft(cr.left());
        if (box.right() > cr.right()) box.moveRight(cr.right());
        if (box.top() < cr.top()) box.moveTop(mid.y() + 10.0);

        p.setPen(QPen(QColor(239, 68, 68), 1.0));
        p.setBrush(QColor(17, 24, 39, 220));
        p.drawRoundedRect(box, 4.0, 4.0);
        p.setPen(Qt::white);
        p.drawText(box, Qt::AlignCenter, measureLabel_);
    }

    // 选点放大镜：将鼠标所在原图像素周围 25×25 区域以 5 倍清晰像素放大显示，便于精准瞄准边缘
    if (pixelInteractionEnabled_ && hasHoverPixel_) {
        constexpr int kHalfPatch = 12;
        constexpr int kPatchSize = kHalfPatch * 2 + 1;  // 25 px
        constexpr int kZoom = 5;
        constexpr int kLoupeSize = kPatchSize * kZoom;  // 125 px

        const QRect cr = contentsRect().adjusted(8, 8, -8, -8);
        double lx = hoverWidgetPos_.x() + 20.0;
        double ly = hoverWidgetPos_.y() - kLoupeSize - 20.0;
        if (lx + kLoupeSize > cr.right()) {
            lx = hoverWidgetPos_.x() - kLoupeSize - 20.0;
        }
        if (ly < cr.top()) {
            ly = hoverWidgetPos_.y() + 20.0;
        }
        lx = std::clamp(lx, static_cast<double>(cr.left()),
                        std::max(static_cast<double>(cr.left()), static_cast<double>(cr.right() - kLoupeSize)));
        ly = std::clamp(ly, static_cast<double>(cr.top()),
                        std::max(static_cast<double>(cr.top()), static_cast<double>(cr.bottom() - kLoupeSize)));

        const QRectF loupeRect(lx, ly, kLoupeSize, kLoupeSize);
        p.save();
        QPainterPath clipPath;
        clipPath.addRoundedRect(loupeRect, 6.0, 6.0);
        p.setClipPath(clipPath);
        p.setRenderHint(QPainter::SmoothPixmapTransform, false);
        p.fillRect(loupeRect, QColor(17, 24, 39));

        const QRect wanted(hoverPixel_.x() - kHalfPatch, hoverPixel_.y() - kHalfPatch,
                           kPatchSize, kPatchSize);
        const QRect clipped = wanted.intersected(sourcePixmap_.rect());
        if (!clipped.isEmpty()) {
            const QRectF dstRect(
                loupeRect.left() + (clipped.left() - wanted.left()) * kZoom,
                loupeRect.top() + (clipped.top() - wanted.top()) * kZoom,
                clipped.width() * kZoom,
                clipped.height() * kZoom);
            p.drawPixmap(dstRect, sourcePixmap_, QRectF(clipped));
        }

        // 放大镜中心十字准星（精准标出当前鼠标所在的单像素格）
        const double cx = loupeRect.left() + (kHalfPatch + 0.5) * kZoom;
        const double cy = loupeRect.top() + (kHalfPatch + 0.5) * kZoom;
        p.setRenderHint(QPainter::Antialiasing, false);
        p.setPen(QPen(QColor(255, 255, 255, 210), 1.0));
        p.drawLine(QPointF(loupeRect.left() + 2, cy), QPointF(cx - kZoom * 0.6, cy));
        p.drawLine(QPointF(cx + kZoom * 0.6, cy), QPointF(loupeRect.right() - 2, cy));
        p.drawLine(QPointF(cx, loupeRect.top() + 2), QPointF(cx, cy - kZoom * 0.6));
        p.drawLine(QPointF(cx, cy + kZoom * 0.6), QPointF(cx, loupeRect.bottom() - 2));
        p.setPen(QPen(QColor(239, 68, 68), 1.0));
        p.drawRect(QRectF(cx - kZoom * 0.5, cy - kZoom * 0.5, kZoom, kZoom));

        // 边框
        p.setRenderHint(QPainter::Antialiasing, true);
        p.setPen(QPen(QColor(255, 255, 255, 230), 2.0));
        p.setBrush(Qt::NoBrush);
        p.drawRoundedRect(loupeRect, 6.0, 6.0);
        p.restore();
    }
}

void ImageViewWidget::updateScaledPixmap() {
    if (sourcePixmap_.isNull()) {
        return;
    }
    const QSize targetSize = contentsRect().size();
    if (targetSize.width() < 2 || targetSize.height() < 2) {
        return;
    }
    // 适配高 DPI 缩放（125%/150%/200%），保持深度图与高分相机预览锐利
    const qreal dpr = std::max<qreal>(1.0, devicePixelRatioF());
    const QSize targetPx(
        std::max(2, static_cast<int>(std::lround(targetSize.width() * dpr))),
        std::max(2, static_cast<int>(std::lround(targetSize.height() * dpr))));
    QPixmap scaled = sourcePixmap_.scaled(targetPx, Qt::KeepAspectRatio, Qt::SmoothTransformation);
    scaled.setDevicePixelRatio(dpr);
    setPixmap(scaled);
}
