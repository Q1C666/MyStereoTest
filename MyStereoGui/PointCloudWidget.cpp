// =====================================================================
//  PointCloudWidget.cpp —— 轻量 Qt OpenGL 3D 点云交互预览控件实现
// =====================================================================

#include "PointCloudWidget.h"

#include <QMatrix4x4>
#include <QMouseEvent>
#include <QPainter>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>

namespace {

constexpr const char* kBgVertShader = R"(
#version 120
attribute vec2 aPos;
attribute vec3 aColor;
varying vec3 vColor;
void main() {
    vColor = aColor;
    gl_Position = vec4(aPos, 0.0, 1.0);
}
)";

constexpr const char* kBgFragShader = R"(
#version 120
varying vec3 vColor;
void main() {
    gl_FragColor = vec4(vColor, 1.0);
}
)";

constexpr const char* kCloudVertShader = R"(
#version 120
attribute vec3 aPos;
attribute vec3 aColor;
uniform mat4 uMvp;
uniform float uPointSize;
varying vec3 vColor;
void main() {
    vColor = aColor;
    gl_Position = uMvp * vec4(aPos, 1.0);
    gl_PointSize = uPointSize;
}
)";

constexpr const char* kCloudFragShader = R"(
#version 120
varying vec3 vColor;
void main() {
    gl_FragColor = vec4(vColor, 1.0);
}
)";

}  // namespace

PointCloudWidget::PointCloudWidget(QWidget* parent) : QOpenGLWidget(parent) {
    setMinimumSize(320, 220);
    setCursor(Qt::OpenHandCursor);
}

PointCloudWidget::~PointCloudWidget() {
    if (glInitialized_) {
        makeCurrent();
        bgVbo_.destroy();
        cloudVbo_.destroy();
        doneCurrent();
    }
}

size_t PointCloudWidget::setPointCloud(const cv::Mat& points3D,
                                       const cv::Mat& colorBgr,
                                       float maxDepthM,
                                       int stride,
                                       float maxEdgeJumpPct) {
    vertices_.clear();
    if (points3D.empty() || colorBgr.empty() || points3D.size() != colorBgr.size()) {
        vboDirty_ = true;
        update();
        return 0;
    }

    const int safeStride = std::max(1, stride);
    const float jumpRatio = (maxEdgeJumpPct > 0.0f) ? (maxEdgeJumpPct * 0.01f) : 0.0f;
    const int rows = points3D.rows;
    const int cols = points3D.cols;
    vertices_.reserve(points3D.total() / safeStride);

    std::vector<float> xs, ys, zs;
    xs.reserve(points3D.total() / safeStride);
    ys.reserve(points3D.total() / safeStride);
    zs.reserve(points3D.total() / safeStride);

    size_t seen = 0;
    for (int r = 0; r < rows; ++r) {
        const cv::Vec3f* p3 = points3D.ptr<cv::Vec3f>(r);
        const cv::Vec3f* pUp = (r > 0) ? points3D.ptr<cv::Vec3f>(r - 1) : nullptr;
        const cv::Vec3f* pDn = (r + 1 < rows) ? points3D.ptr<cv::Vec3f>(r + 1) : nullptr;
        const cv::Vec3b* pc = colorBgr.ptr<cv::Vec3b>(r);
        for (int c = 0; c < cols; ++c) {
            const float z = p3[c][2];
            if (!(z > 0.0f && std::isfinite(z) && z <= maxDepthM)) continue;
            if (jumpRatio > 0.0f) {
                const float maxJump = z * jumpRatio;
                auto jumps = [&](float zn) { return zn > 0.0f && std::abs(zn - z) > maxJump; };
                if ((c > 0 && jumps(p3[c - 1][2])) ||
                    (c + 1 < cols && jumps(p3[c + 1][2])) ||
                    (pUp && jumps(pUp[c][2])) ||
                    (pDn && jumps(pDn[c][2]))) {
                    continue;
                }
            }
            if ((seen++ % safeStride) != 0) continue;

            // 与 savePly 保持一致的右手坐标系 (X右 / Y上 / Z朝观察者)
            const float vx = p3[c][0];
            const float vy = -p3[c][1];
            const float vz = -z;
            vertices_.push_back(CloudVertex{
                vx, vy, vz,
                pc[c][2] / 255.0f,
                pc[c][1] / 255.0f,
                pc[c][0] / 255.0f
            });
            xs.push_back(vx);
            ys.push_back(vy);
            zs.push_back(vz);
        }
    }

    if (!vertices_.empty()) {
        // 用 5%~95% 分位计算稳健包围盒，避免个别飞点把初始相机视野拉飞
        auto quantile = [](std::vector<float>& v, size_t num, size_t den) {
            const size_t idx = std::min(v.size() - 1, v.size() * num / den);
            std::nth_element(v.begin(), v.begin() + idx, v.end());
            return v[idx];
        };
        const float minX = quantile(xs, 5, 100), maxX = quantile(xs, 95, 100);
        const float minY = quantile(ys, 5, 100), maxY = quantile(ys, 95, 100);
        const float minZ = quantile(zs, 5, 100), maxZ = quantile(zs, 95, 100);

        center_ = QVector3D(0.5f * (minX + maxX), 0.5f * (minY + maxY), 0.5f * (minZ + maxZ));
        const float dx = maxX - minX;
        const float dy = maxY - minY;
        const float dz = maxZ - minZ;
        boundRadius_ = std::max(0.02f, 0.5f * std::sqrt(dx * dx + dy * dy + dz * dz));
        resetView();
    }

    vboDirty_ = true;
    update();
    return vertices_.size();
}

void PointCloudWidget::clearCloud() {
    vertices_.clear();
    vboDirty_ = true;
    update();
}

void PointCloudWidget::resetView() {
    yawDeg_   = 0.0f;
    pitchDeg_ = 0.0f;
    panX_     = 0.0f;
    panY_     = 0.0f;
    distance_ = boundRadius_ * 2.4f;
    update();
}

void PointCloudWidget::setPointSize(float px) {
    pointSize_ = std::clamp(px, 1.0f, 10.0f);
    update();
}

void PointCloudWidget::initializeGL() {
    initializeOpenGLFunctions();
    glEnable(GL_PROGRAM_POINT_SIZE);

    bgProgram_.addShaderFromSourceCode(QOpenGLShader::Vertex, kBgVertShader);
    bgProgram_.addShaderFromSourceCode(QOpenGLShader::Fragment, kBgFragShader);
    bgProgram_.bindAttributeLocation("aPos", 0);
    bgProgram_.bindAttributeLocation("aColor", 1);
    bgProgram_.link();

    cloudProgram_.addShaderFromSourceCode(QOpenGLShader::Vertex, kCloudVertShader);
    cloudProgram_.addShaderFromSourceCode(QOpenGLShader::Fragment, kCloudFragShader);
    cloudProgram_.bindAttributeLocation("aPos", 0);
    cloudProgram_.bindAttributeLocation("aColor", 1);
    cloudProgram_.link();

    // 类 CloudCompare 经典深蓝竖向渐变背景（上 #115889 -> 下 #051626）
    const float bgVerts[] = {
        -1.0f,  1.0f,  0.067f, 0.345f, 0.537f,
        -1.0f, -1.0f,  0.020f, 0.086f, 0.149f,
         1.0f,  1.0f,  0.067f, 0.345f, 0.537f,
         1.0f, -1.0f,  0.020f, 0.086f, 0.149f,
    };
    bgVbo_.create();
    bgVbo_.bind();
    bgVbo_.allocate(bgVerts, sizeof(bgVerts));
    bgVbo_.release();

    cloudVbo_.create();
    glInitialized_ = true;
    uploadPendingCloud();
}

void PointCloudWidget::resizeGL(int w, int h) {
    const qreal dpr = std::max<qreal>(1.0, devicePixelRatioF());
    glViewport(0, 0,
               std::max(1, static_cast<int>(std::lround(w * dpr))),
               std::max(1, static_cast<int>(std::lround(h * dpr))));
}

void PointCloudWidget::uploadPendingCloud() {
    if (!glInitialized_ || !vboDirty_) {
        return;
    }
    cloudVbo_.bind();
    if (!vertices_.empty()) {
        cloudVbo_.allocate(vertices_.data(),
                           static_cast<int>(vertices_.size() * sizeof(CloudVertex)));
    } else {
        cloudVbo_.allocate(nullptr, 0);
    }
    cloudVbo_.release();
    vboDirty_ = false;
}

void PointCloudWidget::paintGL() {
    uploadPendingCloud();

    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // 1. 绘制全屏深蓝渐变背景
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    if (bgProgram_.bind()) {
        bgVbo_.bind();
        glEnableVertexAttribArray(0);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), nullptr);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float),
                              reinterpret_cast<void*>(2 * sizeof(float)));
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        glDisableVertexAttribArray(0);
        glDisableVertexAttribArray(1);
        bgVbo_.release();
        bgProgram_.release();
    }
    glDepthMask(GL_TRUE);

    // 2. 绘制 3D 彩色点云
    if (!vertices_.empty()) {
        glEnable(GL_DEPTH_TEST);
        const float aspect = static_cast<float>(std::max(1, width())) /
                             static_cast<float>(std::max(1, height()));
        const float zNear = std::max(0.002f, distance_ * 0.01f);
        const float zFar  = std::max(5.0f, distance_ + boundRadius_ * 20.0f);

        QMatrix4x4 proj;
        proj.perspective(45.0f, aspect, zNear, zFar);

        QMatrix4x4 view;
        view.translate(panX_, panY_, -distance_);
        view.rotate(pitchDeg_, 1.0f, 0.0f, 0.0f);
        view.rotate(yawDeg_,   0.0f, 1.0f, 0.0f);
        view.translate(-center_);

        const QMatrix4x4 mvp = proj * view;
        if (cloudProgram_.bind()) {
            cloudProgram_.setUniformValue("uMvp", mvp);
            cloudProgram_.setUniformValue(
                "uPointSize", static_cast<float>(pointSize_ * std::max<qreal>(1.0, devicePixelRatioF())));

            cloudVbo_.bind();
            glEnableVertexAttribArray(0);
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(CloudVertex), nullptr);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(CloudVertex),
                                  reinterpret_cast<void*>(3 * sizeof(float)));
            glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(vertices_.size()));
            glDisableVertexAttribArray(0);
            glDisableVertexAttribArray(1);
            cloudVbo_.release();
            cloudProgram_.release();
        }
        glDisable(GL_DEPTH_TEST);
    } else {
        QPainter p(this);
        p.setPen(QColor(203, 213, 225));
        p.drawText(rect(), Qt::AlignCenter, QStringLiteral(u"点击左侧“运行双目匹配”生成 3D 点云"));
    }
}

void PointCloudWidget::mousePressEvent(QMouseEvent* event) {
    lastMousePos_ = event->pos();
    if (event->button() == Qt::LeftButton || event->button() == Qt::RightButton ||
        event->button() == Qt::MiddleButton) {
        setCursor(Qt::ClosedHandCursor);
    }
}

void PointCloudWidget::mouseMoveEvent(QMouseEvent* event) {
    const QPoint delta = event->pos() - lastMousePos_;
    lastMousePos_ = event->pos();

    if (event->buttons() & Qt::LeftButton) {
        yawDeg_   += delta.x() * 0.45f;
        pitchDeg_  = std::clamp(pitchDeg_ + delta.y() * 0.45f, -89.0f, 89.0f);
        update();
    } else if (event->buttons() & (Qt::RightButton | Qt::MiddleButton)) {
        const float scale = distance_ * 0.0018f;
        panX_ += delta.x() * scale;
        panY_ -= delta.y() * scale;
        update();
    }
}

void PointCloudWidget::mouseReleaseEvent(QMouseEvent* event) {
    QOpenGLWidget::mouseReleaseEvent(event);
    setCursor(Qt::OpenHandCursor);
}

void PointCloudWidget::mouseDoubleClickEvent(QMouseEvent*) {
    resetView();
}

void PointCloudWidget::wheelEvent(QWheelEvent* event) {
    const float steps = static_cast<float>(event->angleDelta().y()) / 120.0f;
    if (std::abs(steps) < 1e-4f) {
        return;
    }
    distance_ *= std::pow(0.88f, steps);
    distance_ = std::clamp(distance_, boundRadius_ * 0.05f, boundRadius_ * 25.0f);
    update();
}
