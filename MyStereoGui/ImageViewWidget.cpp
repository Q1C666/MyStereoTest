// =====================================================================
//  ImageViewWidget.cpp —— 等比缩放图像显示控件实现
// =====================================================================

#include "ImageViewWidget.h"

#include <opencv2/imgproc.hpp>

#include <QImage>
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
    setPixmap(QPixmap());
    setText(message);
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
