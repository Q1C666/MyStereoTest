#pragma once
// =====================================================================
//  PointCloudWidget.h —— 轻量 Qt OpenGL 3D 点云交互预览控件
// =====================================================================

#include <QOpenGLBuffer>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <QPoint>
#include <QVector3D>

#pragma warning(disable : 26439 26495 6294 6201)
#include <opencv2/core.hpp>

#include <cstddef>
#include <vector>

class QMouseEvent;
class QWheelEvent;

class PointCloudWidget : public QOpenGLWidget, protected QOpenGLFunctions {
    Q_OBJECT
public:
    explicit PointCloudWidget(QWidget* parent = nullptr);
    ~PointCloudWidget() override;

    // 从内存 points3D + colorBgr 构建点云（与 savePly 保持一致的过滤与右手坐标系），返回有效点数
    size_t setPointCloud(const cv::Mat& points3D,
                         const cv::Mat& colorBgr,
                         float maxDepthM,
                         int stride = 2,
                         float maxEdgeJumpPct = 0.0f);

    void clearCloud();
    void resetView();
    void setPointSize(float px);
    size_t pointCount() const { return vertices_.size(); }

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;

    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    struct CloudVertex {
        float x, y, z;
        float r, g, b;
    };

    void uploadPendingCloud();

    std::vector<CloudVertex> vertices_;
    bool glInitialized_ = false;
    bool vboDirty_ = false;

    QOpenGLShaderProgram bgProgram_;
    QOpenGLShaderProgram cloudProgram_;
    QOpenGLBuffer bgVbo_{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer cloudVbo_{QOpenGLBuffer::VertexBuffer};

    // 轨道相机状态（围绕点云质心旋转/平移/缩放）
    QVector3D center_{0.0f, 0.0f, 0.0f};
    float boundRadius_ = 0.2f;
    float yawDeg_      = 0.0f;
    float pitchDeg_    = 0.0f;
    float distance_    = 0.5f;
    float panX_        = 0.0f;
    float panY_        = 0.0f;
    float pointSize_   = 2.0f;

    QPoint lastMousePos_;
};
