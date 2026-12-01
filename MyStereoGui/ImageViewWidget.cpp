// =====================================================================
//  ImageViewWidget.cpp —— 等比缩放图像显示控件实现
// =====================================================================

#include "ImageViewWidget.h"

#include <opencv2/imgproc.hpp>

#include <QImage>
#include <QResizeEvent>

ImageViewWidget::ImageViewWidget(QWidget* parent, const QString& placeholder)
    : QLabel(parent) {
    setAlignment(Qt::AlignCenter);
    setMinimumSize(320, 220);
    setStyleSheet(QStringLiteral(
        u"background-color: #14181F; color: #94A3B8; border-radius: 8px; font-size: 13px;"));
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
    return QPixmap::fromImage(img.copy());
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
    setPixmap(sourcePixmap_.scaled(targetSize, Qt::KeepAspectRatio, Qt::SmoothTransformation));
}
