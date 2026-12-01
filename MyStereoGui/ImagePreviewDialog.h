#pragma once
// =====================================================================
//  ImagePreviewDialog.h —— 通用按需图像弹窗（用于绿线极线校验等）
// =====================================================================

#include <QDialog>
#include <QString>

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/core.hpp>

class ImageViewWidget;
class QLabel;

class ImagePreviewDialog : public QDialog {
    Q_OBJECT
public:
    explicit ImagePreviewDialog(const QString& title, QWidget* parent = nullptr);

    void setImageBgr(const cv::Mat& bgr, const QString& caption = QString());

private:
    QLabel* captionLabel_ = nullptr;
    ImageViewWidget* imageView_ = nullptr;
};
