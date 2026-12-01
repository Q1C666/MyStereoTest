// =====================================================================
//  ImagePreviewDialog.cpp —— 通用按需图像弹窗实现
// =====================================================================

#include "ImagePreviewDialog.h"
#include "ImageViewWidget.h"

#include <QLabel>
#include <QVBoxLayout>

ImagePreviewDialog::ImagePreviewDialog(const QString& title, QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(title);
    resize(1120, 520);
    setStyleSheet(QStringLiteral(u"QDialog { background-color: #F1F5F9; font-family: \"Microsoft YaHei UI\", \"Segoe UI\", sans-serif; }"));

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(12, 10, 12, 12);
    layout->setSpacing(8);

    captionLabel_ = new QLabel(this);
    captionLabel_->setStyleSheet(QStringLiteral(u"color: #475569; font-size: 12px;"));
    captionLabel_->hide();

    imageView_ = new ImageViewWidget(this, QStringLiteral(u"暂无可显示图像"));

    layout->addWidget(captionLabel_);
    layout->addWidget(imageView_, 1);
}

void ImagePreviewDialog::setImageBgr(const cv::Mat& bgr, const QString& caption) {
    if (caption.isEmpty()) {
        captionLabel_->hide();
    } else {
        captionLabel_->setText(caption);
        captionLabel_->show();
    }
    imageView_->setMatBgr(bgr);
}
