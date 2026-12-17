#include "pcv/render/viewport_widget.h"

#include "colormap.h"
#include "pcv/core/document.h"
#include "pcv/core/point_cloud.h"
#include "pcv/platform/logging.h"
#include "pcv/platform/theme.h"

#include <QApplication>
#include <QButtonGroup>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFontMetrics>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineF>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPointer>
#include <QPolygonF>
#include <QPushButton>
#include <QRadioButton>
#include <QSignalBlocker>
#include <QSurfaceFormat>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <QVTKOpenGLNativeWidget.h>
#include <vtkActor.h>
#include <vtkBoxRepresentation.h>
#include <vtkBoxWidget2.h>
#include <vtkCallbackCommand.h>
#include <vtkCamera.h>
#include <vtkCellArray.h>
#include <vtkCommand.h>
#include <vtkFloatArray.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkMapper.h>
#include <vtkMatrix4x4.h>
#include <vtkNew.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPointData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>
#include <vtkUnsignedCharArray.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <unordered_map>
#include <vector>

namespace pcv::render {

namespace {

using pcv::render::detail::Rgb8;
using pcv::render::detail::colormapLut;
using pcv::render::detail::kLabelPaletteSize;
using pcv::render::detail::kLutSize;
using pcv::render::detail::labelPalette;
using pcv::render::detail::normalizeScalar;

// ---------------------------------------------------------------------------
// Small math helpers
// ---------------------------------------------------------------------------

inline Vec3d vadd(const Vec3d& a, const Vec3d& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3d vsub(const Vec3d& a, const Vec3d& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3d vmul(const Vec3d& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double vdot(const Vec3d& a, const Vec3d& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3d vcross(const Vec3d& a, const Vec3d& b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double vlen(const Vec3d& a) { return std::sqrt(vdot(a, a)); }
inline Vec3d vnorm(const Vec3d& a)
{
    const double l = vlen(a);
    if (l < 1e-15) {
        return {0.0, 0.0, 1.0};
    }
    return {a.x / l, a.y / l, a.z / l};
}
inline bool vfinite(const Vec3d& a)
{
    return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z);
}

inline double degToRad(double deg) { return deg * 3.14159265358979323846 / 180.0; }

Vec3d rotateAroundAxis(const Vec3d& v, const Vec3d& axisUnit, double angle)
{
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    const Vec3d cross = vcross(axisUnit, v);
    const double d = vdot(axisUnit, v);
    return {v.x * c + cross.x * s + axisUnit.x * d * (1.0 - c),
            v.y * c + cross.y * s + axisUnit.y * d * (1.0 - c),
            v.z * c + cross.z * s + axisUnit.z * d * (1.0 - c)};
}

inline QColor toQColor(const Rgb8& c) { return QColor(c.r, c.g, c.b); }

// ---------------------------------------------------------------------------
// Theme palette
// ---------------------------------------------------------------------------

struct Palette {
    QColor background;
    QColor panel;
    QColor surface;
    QColor border;
    QColor text;
    QColor textMuted;
    QColor accent;
    QColor selection;
    QColor success;
    QColor warning;
    QColor danger;
};

Palette paletteFor(bool dark)
{
    if (dark) {
        return {QColor(0x0F, 0x13, 0x1A), QColor(0x16, 0x1B, 0x24), QColor(0x1D, 0x24, 0x30),
                QColor(0x2A, 0x33, 0x42), QColor(0xE8, 0xED, 0xF4), QColor(0x93, 0xA0, 0xB4),
                QColor(0x4C, 0x8D, 0xFF), QColor(0xFF, 0xB5, 0x47), QColor(0x3C, 0xCB, 0x7F),
                QColor(0xF5, 0xA5, 0x24), QColor(0xF0, 0x54, 0x54)};
    }
    return {QColor(0xF4, 0xF6, 0xFA), QColor(0xFF, 0xFF, 0xFF), QColor(0xFF, 0xFF, 0xFF),
            QColor(0xD8, 0xDE, 0xE9), QColor(0x1C, 0x24, 0x30), QColor(0x5F, 0x6C, 0x80),
            QColor(0x2F, 0x6F, 0xED), QColor(0xD9, 0x77, 0x06), QColor(0x1F, 0x9D, 0x63),
            QColor(0xB4, 0x53, 0x09), QColor(0xD9, 0x3A, 0x3A)};
}

Palette paletteFromManager(bool dark)
{
    Palette p = paletteFor(dark);
    auto& tm = pcv::platform::ThemeManager::instance();
    auto get = [&tm](const char* token, const QColor& fallback) {
        const QColor c = tm.color(QString::fromLatin1(token));
        return c.isValid() ? c : fallback;
    };
    p.background = get("background", p.background);
    p.panel = get("panel", p.panel);
    p.surface = get("surface", p.surface);
    p.border = get("border", p.border);
    p.text = get("text", p.text);
    p.textMuted = get("textMuted", p.textMuted);
    p.accent = get("accent", p.accent);
    p.selection = get("selection", p.selection);
    p.success = get("success", p.success);
    p.warning = get("warning", p.warning);
    p.danger = get("danger", p.danger);
    return p;
}

QString panelStyleSheet(const Palette& p)
{
    auto h = [](const QColor& c) { return c.name(QColor::HexRgb); };
    QString s;
    s += QStringLiteral("QWidget#pcvOverlayPanel { background-color: %1; border: 1px solid %2; border-radius: 10px; }")
             .arg(h(p.panel), h(p.border));
    s += QStringLiteral("QToolButton, QPushButton { color: %1; background-color: %2; border: 1px solid %3;"
                        " border-radius: 6px; padding: 4px 8px; font-size: 12px; }")
             .arg(h(p.text), h(p.surface), h(p.border));
    s += QStringLiteral("QToolButton:hover, QPushButton:hover { border-color: %1; }").arg(h(p.accent));
    s += QStringLiteral("QToolButton:checked { background-color: %1; color: #FFFFFF; border-color: %1; }")
             .arg(h(p.accent));
    s += QStringLiteral("QToolButton:pressed, QPushButton:pressed { background-color: %1; color: #FFFFFF; }")
             .arg(h(p.accent));
    s += QStringLiteral("QPushButton:disabled, QToolButton:disabled { color: %1; }").arg(h(p.textMuted));
    s += QStringLiteral("QComboBox { color: %1; background-color: %2; border: 1px solid %3; border-radius: 6px;"
                        " padding: 3px 6px; font-size: 12px; min-width: 54px; }")
             .arg(h(p.text), h(p.surface), h(p.border));
    s += QStringLiteral("QComboBox:hover { border-color: %1; }").arg(h(p.accent));
    s += QStringLiteral("QComboBox QAbstractItemView { color: %1; background-color: %2; border: 1px solid %3;"
                        " selection-background-color: %4; selection-color: #FFFFFF; outline: 0; }")
             .arg(h(p.text), h(p.panel), h(p.border), h(p.accent));
    s += QStringLiteral("QLabel { color: %1; background: transparent; font-size: 12px; }").arg(h(p.text));
    s += QStringLiteral("QDoubleSpinBox { color: %1; background-color: %2; border: 1px solid %3; border-radius: 4px;"
                        " padding: 2px 4px; font-size: 12px; min-width: 78px; }")
             .arg(h(p.text), h(p.surface), h(p.border));
    s += QStringLiteral("QDoubleSpinBox:focus { border-color: %1; }").arg(h(p.accent));
    s += QStringLiteral("QRadioButton { color: %1; background: transparent; font-size: 12px; spacing: 4px; }")
             .arg(h(p.text));
    return s;
}

QString cursorLabelStyleSheet(const Palette& p)
{
    auto h = [](const QColor& c) { return c.name(QColor::HexRgb); };
    return QStringLiteral("QLabel { background-color: %1; border: 1px solid %2; border-radius: 6px; color: %3;"
                          " padding: 4px 8px; font-family: monospace; font-size: 12px; }")
        .arg(h(p.panel), h(p.border), h(p.text));
}

// ---------------------------------------------------------------------------
// Private widget subclasses (no Q_OBJECT needed; only virtual overrides/callbacks)
// ---------------------------------------------------------------------------

class ViewportNativeWidget : public QVTKOpenGLNativeWidget {
public:
    explicit ViewportNativeWidget(QWidget* parent = nullptr)
        : QVTKOpenGLNativeWidget(parent)
    {
        setFormat(QVTKOpenGLNativeWidget::defaultFormat());
        setFocusPolicy(Qt::StrongFocus);
        setMouseTracking(true);
    }

    std::function<void()> onGlInitialized;
    std::function<void()> onFramePainted;

protected:
    void initializeGL() override
    {
        QVTKOpenGLNativeWidget::initializeGL();
        if (onGlInitialized) {
            onGlInitialized();
        }
    }
    void paintGL() override
    {
        QVTKOpenGLNativeWidget::paintGL();
        if (onFramePainted) {
            onFramePainted();
        }
    }
};

class InputFilter : public QObject {
public:
    explicit InputFilter(std::function<bool(QEvent*)> fn)
        : QObject(nullptr)
        , fn_(std::move(fn))
    {
    }
    std::function<bool(QEvent*)> fn_;

protected:
    bool eventFilter(QObject* watched, QEvent* event) override
    {
        Q_UNUSED(watched);
        return fn_ ? fn_(event) : false;
    }
};

class PaintOverlay : public QWidget {
public:
    explicit PaintOverlay(QWidget* parent = nullptr)
        : QWidget(parent)
    {
        setAttribute(Qt::WA_TransparentForMouseEvents, true);
        setAttribute(Qt::WA_NoSystemBackground, true);
        setAttribute(Qt::WA_TranslucentBackground, true);
        setFocusPolicy(Qt::NoFocus);
    }
    std::function<void(QPainter&, const QSize&)> paintFn;

protected:
    void paintEvent(QPaintEvent*) override
    {
        if (!paintFn) {
            return;
        }
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.setRenderHint(QPainter::TextAntialiasing, true);
        paintFn(p, size());
    }
};

class CompassWidget : public QWidget {
public:
    struct Axes {
        double right[3] = {1, 0, 0};
        double up[3] = {0, 1, 0};
        double fwd[3] = {0, 0, -1};
    };

    explicit CompassWidget(QWidget* parent = nullptr)
        : QWidget(parent)
    {
        setFixedSize(40, 40);
        setCursor(Qt::PointingHandCursor);
        setToolTip(tr("点击切换视角预设"));
    }

    std::function<void()> onClick;
    void setPalette(const QColor& border, const QColor& bg)
    {
        border_ = border;
        bg_ = bg;
        update();
    }
    void setAxes(const Axes& a)
    {
        axes_ = a;
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
        p.setPen(QPen(border_, 1.0));
        p.setBrush(bg_);
        p.drawEllipse(r);
        const QPointF c = r.center();
        const double rad = std::min(r.width(), r.height()) * 0.32;
        struct Axis {
            double a[3];
            QColor color;
            const char* label;
        };
        const Axis axes[3] = {{{1, 0, 0}, QColor(240, 82, 82), "X"},
                              {{0, 1, 0}, QColor(60, 200, 120), "Y"},
                              {{0, 0, 1}, QColor(76, 141, 255), "Z"}};
        QFont f = font();
        f.setPointSize(7);
        p.setFont(f);
        for (const Axis& ax : axes) {
            const double sx = ax.a[0] * axes_.right[0] + ax.a[1] * axes_.right[1] + ax.a[2] * axes_.right[2];
            const double sy = ax.a[0] * axes_.up[0] + ax.a[1] * axes_.up[1] + ax.a[2] * axes_.up[2];
            const QPointF end(c.x() + sx * rad, c.y() - sy * rad);
            p.setPen(QPen(ax.color, 1.6));
            p.drawLine(c, end);
            p.setBrush(ax.color);
            p.setPen(Qt::NoPen);
            p.drawEllipse(end, 2.4, 2.4);
            p.setPen(ax.color);
            p.drawText(end + QPointF(3.0, -1.5), QString::fromLatin1(ax.label));
        }
    }

    void mousePressEvent(QMouseEvent* e) override
    {
        if (e->button() == Qt::LeftButton && onClick) {
            onClick();
            e->accept();
        } else {
            e->ignore();
        }
    }

private:
    Axes axes_;
    QColor border_{0x2A, 0x33, 0x42};
    QColor bg_{0x1D, 0x24, 0x30};
};

class LegendWidget : public QWidget {
public:
    struct Data {
        QColor panel{0x16, 0x1B, 0x24};
        QColor border{0x2A, 0x33, 0x42};
        QColor text{0xE8, 0xED, 0xF4};
        QColor textMuted{0x93, 0xA0, 0xB4};
        Colormap cmap = Colormap::Viridis;
        double minValue = 0.0;
        double maxValue = 1.0;
        QString field;
    };

    explicit LegendWidget(QWidget* parent = nullptr)
        : QWidget(parent)
    {
        setAttribute(Qt::WA_TransparentForMouseEvents, true);
        setFixedSize(206, 78);
    }

    void setData(const Data& d)
    {
        data_ = d;
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.setRenderHint(QPainter::TextAntialiasing, true);
        const QRectF box = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
        QColor bg = data_.panel;
        bg.setAlpha(238);
        p.setPen(QPen(data_.border, 1.0));
        p.setBrush(bg);
        p.drawRoundedRect(box, 10.0, 10.0);

        QFont titleFont = font();
        titleFont.setPointSize(9);
        titleFont.setWeight(QFont::DemiBold);
        p.setFont(titleFont);
        p.setPen(data_.text);
        const QRectF titleRect(box.left() + 10.0, box.top() + 6.0, box.width() - 20.0, 16.0);
        const QString title = data_.field.isEmpty() ? QStringLiteral("elevation") : data_.field;
        p.drawText(titleRect, Qt::AlignLeft | Qt::AlignVCenter,
                   QFontMetrics(titleFont).elidedText(title, Qt::ElideRight, static_cast<int>(titleRect.width())));

        QFont smallFont = font();
        smallFont.setPointSize(8);
        p.setFont(smallFont);
        p.setPen(data_.textMuted);
        p.drawText(QRectF(box.left() + 10.0, box.top() + 6.0, box.width() - 16.0, 16.0),
                   Qt::AlignRight | Qt::AlignVCenter, colormapDisplayName(data_.cmap));

        const QRectF bar(box.left() + 10.0, box.top() + 27.0, box.width() - 20.0, 13.0);
        QLinearGradient grad(bar.left(), 0.0, bar.right(), 0.0);
        const auto& lut = colormapLut(data_.cmap);
        for (int i = 0; i < kLutSize; ++i) {
            grad.setColorAt(static_cast<double>(i) / static_cast<double>(kLutSize - 1), toQColor(lut[static_cast<size_t>(i)]));
        }
        p.setPen(QPen(data_.border, 1.0));
        p.setBrush(grad);
        p.drawRoundedRect(bar, 2.0, 2.0);

        auto fmt = [](double v) {
            if (!std::isfinite(v)) {
                return QStringLiteral("NaN");
            }
            const double a = std::abs(v);
            if (a != 0.0 && (a < 1e-3 || a >= 1e6)) {
                return QString::number(v, 'g', 5);
            }
            return QString::number(v, 'f', 3);
        };
        p.setPen(data_.textMuted);
        const QRectF valueRect(box.left() + 10.0, bar.bottom() + 3.0, box.width() - 20.0, 16.0);
        p.drawText(valueRect, Qt::AlignLeft | Qt::AlignVCenter, fmt(data_.minValue));
        p.drawText(valueRect, Qt::AlignRight | Qt::AlignVCenter, fmt(data_.maxValue));
    }

private:
    Data data_;
};

// ---------------------------------------------------------------------------
// Layer render data
// ---------------------------------------------------------------------------

struct DisplayXform {
    bool preview = false;
    Vec3d offset{0.0, 0.0, 0.0}; // actor position in world coordinates (double)
    double lin[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}; // row-major 3x3

    Vec3d mapLocal(const Vec3f& p) const
    {
        return {offset.x + lin[0] * p.x + lin[1] * p.y + lin[2] * p.z,
                offset.y + lin[3] * p.x + lin[4] * p.y + lin[5] * p.z,
                offset.z + lin[6] * p.x + lin[7] * p.y + lin[8] * p.z};
    }
};

struct LayerRender {
    vtkSmartPointer<vtkPoints> points;
    vtkSmartPointer<vtkFloatArray> coords;
    vtkSmartPointer<vtkUnsignedCharArray> colors;
    vtkSmartPointer<vtkCellArray> verts;
    vtkSmartPointer<vtkPolyData> polyData;
    vtkSmartPointer<vtkPolyDataMapper> mapper;
    vtkSmartPointer<vtkActor> actor;

    vtkSmartPointer<vtkPoints> selPoints;
    vtkSmartPointer<vtkFloatArray> selCoords;
    vtkSmartPointer<vtkCellArray> selVerts;
    vtkSmartPointer<vtkPolyData> selPolyData;
    vtkSmartPointer<vtkPolyDataMapper> selMapper;
    vtkSmartPointer<vtkActor> selActor;

    std::vector<quint32> visibleIndices;
    QSet<qint32> hiddenLabelsUsed;
    QString labelFieldUsed;
    QString scalarFieldUsed;
    double scalarMin = 0.0;
    double scalarMax = 1.0;
    bool scalarRangeValid = false;
    bool warnedNoRgb = false;
    size_t selCount = 0;
    bool highlightVisible = false;
};

DisplayXform makeDisplayXform(const Layer& layer)
{
    DisplayXform x;
    const Vec3d origin = layer.data ? layer.data->origin() : Vec3d{};
    if (layer.hasPreviewTransform) {
        x.preview = true;
        x.offset = layer.previewTransform.mapPoint(origin);
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                x.lin[r * 3 + c] = layer.previewTransform(r, c);
            }
        }
    } else {
        x.offset = origin;
    }
    return x;
}

/** Builds (or reuses) a vertex cell array 0..count-1 so vtkPolyDataMapper draws points. */
void updateVertexCells(vtkSmartPointer<vtkCellArray>& cells, size_t count)
{
    if (cells && static_cast<size_t>(cells->GetNumberOfCells()) == count) {
        return;
    }
    cells = vtkSmartPointer<vtkCellArray>::New();
    cells->Use32BitStorage();
    if (count == 0) {
        return;
    }
    cells->AllocateEstimate(static_cast<vtkIdType>(count), 1);
    for (size_t k = 0; k < count; ++k) {
        const vtkIdType id = static_cast<vtkIdType>(k);
        cells->InsertNextCell(1, &id);
    }
}

bool validBounds(const Bounds& b)
{
    if (!b.valid) {
        return false;
    }
    if (!std::isfinite(b.min.x) || !std::isfinite(b.min.y) || !std::isfinite(b.min.z) ||
        !std::isfinite(b.max.x) || !std::isfinite(b.max.y) || !std::isfinite(b.max.z)) {
        return false;
    }
    return b.min.x <= b.max.x && b.min.y <= b.max.y && b.min.z <= b.max.z;
}

Bounds ensureBoundsValidity(const Bounds& b)
{
    Bounds out = b;
    out.valid = validBounds(b);
    return out;
}

// ---------------------------------------------------------------------------
// Projection cache (world -> logical widget coordinates + depth)
// ---------------------------------------------------------------------------

struct Projection {
    bool valid = false;
    Mat4d m;
    Mat4d inv;
    double width = 1.0;  // logical widget width
    double height = 1.0; // logical widget height
    int pw = 1;
    int ph = 1;
    double dprX = 1.0;
    double dprY = 1.0;

    bool project(const Vec3d& w, double& lx, double& ly, double& depth01) const
    {
        if (!valid) {
            return false;
        }
        const double x = w.x, y = w.y, z = w.z;
        const double cx = m(0, 0) * x + m(0, 1) * y + m(0, 2) * z + m(0, 3);
        const double cy = m(1, 0) * x + m(1, 1) * y + m(1, 2) * z + m(1, 3);
        const double cz = m(2, 0) * x + m(2, 1) * y + m(2, 2) * z + m(2, 3);
        const double cw = m(3, 0) * x + m(3, 1) * y + m(3, 2) * z + m(3, 3);
        if (!(cw > 1e-12) || !std::isfinite(cw)) {
            return false;
        }
        const double nx = cx / cw;
        const double ny = cy / cw;
        const double nz = cz / cw;
        if (!std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz)) {
            return false;
        }
        if (nz < -1.000001 || nz > 1.000001) {
            return false;
        }
        lx = (nx * 0.5 + 0.5) * width;
        ly = (1.0 - (ny * 0.5 + 0.5)) * height;
        depth01 = nz * 0.5 + 0.5;
        return true;
    }

    bool unprojectNdc(double nx, double ny, double nz, Vec3d& out) const
    {
        if (!valid) {
            return false;
        }
        const double hx = inv(0, 0) * nx + inv(0, 1) * ny + inv(0, 2) * nz + inv(0, 3);
        const double hy = inv(1, 0) * nx + inv(1, 1) * ny + inv(1, 2) * nz + inv(1, 3);
        const double hz = inv(2, 0) * nx + inv(2, 1) * ny + inv(2, 2) * nz + inv(2, 3);
        const double hw = inv(3, 0) * nx + inv(3, 1) * ny + inv(3, 2) * nz + inv(3, 3);
        if (std::abs(hw) < 1e-15) {
            return false;
        }
        out = {hx / hw, hy / hw, hz / hw};
        return vfinite(out);
    }
};

struct ZBuffer {
    bool valid = false;
    int w = 0;
    int h = 0;
    std::vector<float> z;

    bool occluded(double lx, double ly, double depth01, const Projection& proj, double eps = 1e-3) const
    {
        if (!valid) {
            return false;
        }
        int px = static_cast<int>(std::floor(lx * proj.dprX));
        int py = static_cast<int>(std::floor((proj.height - ly) * proj.dprY));
        px = std::clamp(px, 0, w - 1);
        py = std::clamp(py, 0, h - 1);
        const float zb = z[static_cast<size_t>(py) * static_cast<size_t>(w) + static_cast<size_t>(px)];
        if (!std::isfinite(zb)) {
            return false;
        }
        return depth01 > static_cast<double>(zb) + eps;
    }
};

struct PickResult {
    bool found = false;
    LayerId layerId = kInvalidLayerId;
    qint64 pointIndex = -1;
    Vec3d world;
    double lx = 0.0;
    double ly = 0.0;
    double depth01 = 1.0;
};

bool pointInPolygon(double x, double y, const QPolygonF& poly)
{
    const int n = poly.size();
    if (n < 3) {
        return false;
    }
    bool inside = false;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        const QPointF& a = poly[i];
        const QPointF& b = poly[j];
        const bool crosses = ((a.y() > y) != (b.y() > y));
        if (crosses) {
            const double denom = (b.y() - a.y());
            if (std::abs(denom) > 1e-300) {
                const double xCross = (b.x() - a.x()) * (y - a.y()) / denom + a.x();
                if (x <= xCross) {
                    inside = !inside;
                }
            }
        }
    }
    return inside;
}

} // namespace

// ===========================================================================
// ViewportWidget::Private
// ===========================================================================

struct ViewportWidget::Private {
    explicit Private(ViewportWidget* widget)
        : q(widget)
    {
    }
    ~Private();

    ViewportWidget* q = nullptr;

    // --- Document / VTK ---
    QPointer<Document> doc;
    ViewportNativeWidget* native = nullptr;
    std::unique_ptr<InputFilter> inputFilter;
    std::unique_ptr<InputFilter> layoutFilter;

    vtkSmartPointer<vtkGenericOpenGLRenderWindow> renderWindow;
    vtkSmartPointer<vtkRenderer> renderer;
    vtkSmartPointer<vtkCamera> camera;
    vtkSmartPointer<vtkBoxWidget2> boxWidget;
    vtkSmartPointer<vtkBoxRepresentation> boxRep;
    vtkSmartPointer<vtkCallbackCommand> boxObserver;
    std::vector<unsigned long> boxObserverTags;

    std::unordered_map<LayerId, std::unique_ptr<LayerRender>> layers;

    bool glInitialized = false;
    bool frameRendered = false;
    bool pendingRender = false;
    bool rendering = false;
    bool shutdownDone = false;

    // --- Overlays ---
    PaintOverlay* canvas = nullptr;
    PaintOverlay* emptyHint = nullptr;
    QWidget* toolPanel = nullptr;
    QWidget* viewPanel = nullptr;
    QButtonGroup* toolGroup = nullptr;
    QToolButton* toolButtons[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
    QToolButton* penetrateButton = nullptr;
    CompassWidget* compass = nullptr;
    QComboBox* presetCombo = nullptr;
    QToolButton* orthoButton = nullptr;
    QToolButton* fitAllButton = nullptr;
    QToolButton* fitSelButton = nullptr;
    LegendWidget* legend = nullptr;
    QWidget* selectionBar = nullptr;
    QLabel* selectionLabel = nullptr;
    QPushButton* btnExtract = nullptr;
    QPushButton* btnInvert = nullptr;
    QPushButton* btnHide = nullptr;
    QPushButton* btnRemove = nullptr;
    QPushButton* btnClear = nullptr;
    QWidget* cropPanel = nullptr;
    QDoubleSpinBox* spinMin[3] = {nullptr, nullptr, nullptr};
    QDoubleSpinBox* spinMax[3] = {nullptr, nullptr, nullptr};
    QRadioButton* keepInsideRadio = nullptr;
    QRadioButton* keepOutsideRadio = nullptr;
    QPushButton* applyCropButton = nullptr;
    QPushButton* cancelCropButton = nullptr;
    QLabel* cursorLabel = nullptr;
    QTimer* hoverTimer = nullptr;

    // --- Theme ---
    bool darkTheme = true;
    Palette pal;

    // --- Tool / state ---
    Tool tool = Tool::Browse;
    bool penetrate = false;

    // --- Camera ---
    Vec3d focal{0.0, 0.0, 0.0};
    Vec3d viewDir{0.5773502691896258, -0.5773502691896258, 0.5773502691896258};
    Vec3d viewUp{0.0, 0.0, 1.0};
    double distance = 10.0;
    bool ortho = false;
    double parallelScale = 5.0;
    double sceneRadius = 1.0;
    int currentPreset = 6; // ViewPreset::Iso

    // --- Interaction ---
    enum class DragMode { None, Orbit, Pan, Rect, Lasso, PickPress };
    DragMode mode = DragMode::None;
    Qt::MouseButton orbitButton = Qt::NoButton;
    QPointF lastMousePos;
    QPointF pressPos;
    bool dragMoved = false;
    bool cropForwarding = false;
    QVector<QPointF> lassoPoints;

    bool hoverValid = false;
    QPointF lastHoverPos;
    bool hoverTimerActive = false;
    Vec3d hoverWorld;
    LayerId hoverLayerId = kInvalidLayerId;
    qint64 hoverPointIndex = -1;
    bool occlusionWarned = false;

    // --- Crop box ---
    Bounds cropBounds;
    bool cropVisible = false;
    bool cropUserSet = false;
    bool updatingCropUi = false;

    // --- Setup ---
    void init();
    void shutdown();
    void buildOverlays();
    void preparePanel(QWidget* w);
    void connectDocument(Document* d);
    void disconnectDocument();
    void clearScene();

    // --- Scene sync ---
    LayerRender* ensureLayerRender(LayerId id, const Layer& layer);
    void rebuildLayerGeometry(LayerId id, const Layer& layer);
    void rebuildLayerColors(LayerId id, const Layer& layer);
    void rebuildHighlight(LayerId id, const Layer& layer);
    void applyLayerAppearance(LayerId id, const Layer& layer);
    void onLayerAdded(LayerId id);
    void onLayerRemoved(LayerId id);
    void onLayerChanged(LayerId id, LayerChangeFlags flags);
    void onActiveLayerChanged(LayerId id);
    void onSelectionChanged(LayerId id);
    void onDocumentDestroyed();

    // --- Bounds / camera ---
    Bounds layerDisplayBounds(const Layer& layer) const;
    Bounds computeSceneBounds(bool visibleOnly) const;
    void updateSceneStats();
    void fitBounds(const Bounds& bounds);
    void updateCamera();
    void updateClipping();
    void updateCompass();
    void updatePresetCombo();
    void orbitCamera(double dx, double dy);
    void panCamera(double dx, double dy);
    void zoomCamera(const QPointF& pos, double wheelDelta);
    double currentAspect() const;
    Projection makeProjection() const;
    void setViewPresetInternal(ViewPreset preset);
    void setOrthoInternal(bool value);

    // --- Events ---
    bool handleEvent(QEvent* e);
    bool handleMousePress(QMouseEvent* e);
    bool handleMouseRelease(QMouseEvent* e);
    bool handleMouseMove(QMouseEvent* e);
    bool handleWheel(QWheelEvent* e);
    bool handleKeyPress(QKeyEvent* e);
    void handleLeave();
    void cancelSelectionDrag();
    void updateCursorForTool();
    void cyclePreset();

    // --- Hover / picking / selection ---
    size_t activeVisibleCount() const;
    PickResult pickAt(const QPointF& pos, double radiusLogical) const;
    void handleHoverMove(const QPointF& pos);
    void computeHoverNow();
    void emitHover(const PickResult& res);
    void clearHover(bool emitSignal);
    void updateCursorLabel(const PickResult& res);
    void performPick(const QPointF& pos, Qt::KeyboardModifiers mods);
    void performRectSelection(const QRectF& rectLogical, Qt::KeyboardModifiers mods);
    void performLassoSelection(const QPolygonF& polyLogical, Qt::KeyboardModifiers mods);
    void applySelectionMask(LayerId id, const std::vector<quint8>& candidateMask, Qt::KeyboardModifiers mods);
    std::vector<quint8> selectByRegion(const QRectF& rectLogical, const QPolygonF& polyLogical, bool usePolygon,
                                       bool& usedOcclusion);
    ZBuffer readZBuffer();

    // --- Crop ---
    void initCropBoundsFromActive(bool expandForDisplay);
    void placeBoxWidget(const Bounds& b);
    void showBoxWidget(bool show);
    void boxInteraction(unsigned long event);
    std::pair<qint64, qint64> cropCounts(const Bounds& box) const;
    void setToolInternal(Tool t, bool emitSignal);
    void setCropBoxInternal(const Bounds& box, bool fromUser);
    void cancelCropBoxInternal();
    bool applyCropInternal(bool keepInside);
    void updateCropPanel();
    void onCropSpinChanged();

    // --- Overlay / theme ---
    void applyPalette(const Palette& p);
    void onThemeManagerChanged(bool dark);
    void updateOverlays();
    void repositionOverlays();
    void updateLegend();
    void paintRubber(QPainter& p) const;
    void paintEmptyHint(QPainter& p, const QSize& size) const;
    void updateSelectionBar();
    void updateCropPanelVisibility();
    void renderNow();
    QImage captureImage(const QSize& size);

    static void boxCallback(vtkObject* caller, unsigned long event, void* clientData, void* callData);
};

// ---------------------------------------------------------------------------
// Setup / teardown
// ---------------------------------------------------------------------------

ViewportWidget::Private::~Private()
{
    shutdown();
}

void ViewportWidget::Private::preparePanel(QWidget* w)
{
    w->setAttribute(Qt::WA_StyledBackground, true);
    w->setObjectName(QStringLiteral("pcvOverlayPanel"));
    w->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
}

void ViewportWidget::Private::init()
{
    qRegisterMetaType<pcv::Bounds>("pcv::Bounds");
    qRegisterMetaType<pcv::LayerId>("pcv::LayerId");

    if (q->objectName().isEmpty()) {
        q->setObjectName(QStringLiteral("pcvViewportWidget"));
    }
    q->setFocusPolicy(Qt::StrongFocus);
    q->setMinimumSize(200, 150);

    darkTheme = pcv::platform::ThemeManager::instance().isDark();
    pal = paletteFromManager(darkTheme);

    vtkMapper::SetResolveCoincidentTopologyToPolygonOffset();

    native = new ViewportNativeWidget(q);
    native->setObjectName(QStringLiteral("pcvViewportNative"));
    native->setGeometry(q->rect());
    native->onGlInitialized = [this]() {
        glInitialized = true;
        if (pendingRender) {
            pendingRender = false;
            renderNow();
        }
    };
    native->onFramePainted = [this]() { frameRendered = true; };

    renderWindow = vtkSmartPointer<vtkGenericOpenGLRenderWindow>::New();
    renderer = vtkSmartPointer<vtkRenderer>::New();
    renderer->SetBackground(pal.background.redF(), pal.background.greenF(), pal.background.blueF());
    camera = renderer->GetActiveCamera();
    camera->SetViewAngle(30.0);
    renderWindow->AddRenderer(renderer);

    native->setRenderWindow(renderWindow);
    vtkRenderWindowInteractor* iren = renderWindow->GetInteractor();
    if (!iren) {
        iren = native->interactor();
    }
    if (iren) {
        iren->SetInteractorStyle(nullptr);
    }

    viewDir = vnorm({1.0, -1.0, 1.0});
    viewUp = {0.0, 0.0, 1.0};
    focal = {0.0, 0.0, 0.0};
    distance = 10.0;
    currentPreset = static_cast<int>(ViewPreset::Iso);
    updateCamera();

    // Crop box widget (axis-aligned only).
    boxRep = vtkSmartPointer<vtkBoxRepresentation>::New();
    // PlaceWidget() honours PlaceFactor (VTK default is 0.5); we need the box
    // representation to match the requested world bounds exactly.
    boxRep->SetPlaceFactor(1.0);
    boxRep->SetOutlineCursorWires(1);
    boxRep->SetOutlineFaceWires(0);
    boxWidget = vtkSmartPointer<vtkBoxWidget2>::New();
    boxWidget->SetRepresentation(boxRep);
    boxWidget->SetRotationEnabled(0);
    boxWidget->SetTranslationEnabled(1);
    boxWidget->SetScalingEnabled(1);
    boxWidget->SetMoveFacesEnabled(1);
    boxWidget->ProcessEventsOn();
    boxWidget->SetPriority(1.0f);
    if (iren) {
        boxWidget->SetInteractor(iren);
    }
    boxObserver = vtkSmartPointer<vtkCallbackCommand>::New();
    boxObserver->SetClientData(this);
    boxObserver->SetCallback(&ViewportWidget::Private::boxCallback);
    boxObserverTags.push_back(boxWidget->AddObserver(vtkCommand::StartInteractionEvent, boxObserver));
    boxObserverTags.push_back(boxWidget->AddObserver(vtkCommand::InteractionEvent, boxObserver));
    boxObserverTags.push_back(boxWidget->AddObserver(vtkCommand::EndInteractionEvent, boxObserver));

    inputFilter = std::make_unique<InputFilter>([this](QEvent* e) { return handleEvent(e); });
    native->installEventFilter(inputFilter.get());
    layoutFilter = std::make_unique<InputFilter>([this](QEvent* e) {
        if (e->type() == QEvent::Resize || e->type() == QEvent::Show || e->type() == QEvent::LayoutRequest) {
            repositionOverlays();
        }
        return false;
    });
    q->installEventFilter(layoutFilter.get());

    hoverTimer = new QTimer(q);
    hoverTimer->setSingleShot(true);
    hoverTimer->setInterval(35);
    QObject::connect(hoverTimer, &QTimer::timeout, q, [this]() {
        hoverTimerActive = false;
        computeHoverNow();
    });

    buildOverlays();
    applyPalette(pal);
    updateOverlays();

    QObject::connect(&pcv::platform::ThemeManager::instance(),
                     &pcv::platform::ThemeManager::themeChanged, q,
                     [this](pcv::platform::ThemeMode mode) {
                         onThemeManagerChanged(mode == pcv::platform::ThemeMode::Dark);
                     });

    QTimer::singleShot(0, q, [this]() {
        if (!native) {
            return;
        }
        if (glInitialized) {
            renderNow();
        } else {
            native->update();
        }
    });
}

void ViewportWidget::Private::shutdown()
{
    if (shutdownDone) {
        return;
    }
    shutdownDone = true;

    if (hoverTimer) {
        hoverTimer->stop();
    }
    disconnectDocument();

    QObject::disconnect(&pcv::platform::ThemeManager::instance(), nullptr, q, nullptr);

    if (native && inputFilter) {
        native->removeEventFilter(inputFilter.get());
    }
    if (q && layoutFilter) {
        q->removeEventFilter(layoutFilter.get());
    }

    if (boxWidget) {
        for (unsigned long tag : boxObserverTags) {
            boxWidget->RemoveObserver(tag);
        }
        boxObserverTags.clear();
        if (boxWidget->GetEnabled()) {
            boxWidget->Off();
        }
        boxWidget->SetInteractor(nullptr);
    }
    boxWidget = nullptr;
    boxRep = nullptr;
    boxObserver = nullptr;

    if (renderer) {
        renderer->RemoveAllViewProps();
    }
    layers.clear();
    renderer = nullptr;
    camera = nullptr;
    renderWindow = nullptr;
    inputFilter.reset();
    layoutFilter.reset();
}

void ViewportWidget::Private::clearScene()
{
    layers.clear();
    if (renderer) {
        renderer->RemoveAllViewProps();
    }
    // Re-add no actors; box widget representation is managed by the widget itself.
}

void ViewportWidget::Private::connectDocument(Document* d)
{
    disconnectDocument();
    if (!d) {
        updateOverlays();
        return;
    }
    doc = d;
    QObject::connect(d, &Document::layerAdded, q, [this](LayerId id) { onLayerAdded(id); });
    QObject::connect(d, &Document::layerRemoved, q, [this](LayerId id) { onLayerRemoved(id); });
    QObject::connect(d, &Document::layerChanged, q,
                     [this](LayerId id, const LayerChangeFlags& flags) { onLayerChanged(id, flags); });
    QObject::connect(d, &Document::activeLayerChanged, q, [this](LayerId id) { onActiveLayerChanged(id); });
    QObject::connect(d, &Document::selectionChanged, q, [this](LayerId id) { onSelectionChanged(id); });
    QObject::connect(d, &QObject::destroyed, q, [this]() { onDocumentDestroyed(); });
}

void ViewportWidget::Private::disconnectDocument()
{
    if (!doc.isNull()) {
        QObject::disconnect(doc.data(), nullptr, q, nullptr);
    }
    doc = nullptr;
}

void ViewportWidget::Private::onDocumentDestroyed()
{
    doc = nullptr;
    clearScene();
    clearHover(false);
    cropBounds = Bounds{};
    cropVisible = false;
    if (boxWidget && boxWidget->GetEnabled()) {
        boxWidget->Off();
    }
    if (native) {
        updateCursorForTool();
    }
    updateOverlays();
    renderNow();
}

// ---------------------------------------------------------------------------
// Overlays
// ---------------------------------------------------------------------------

void ViewportWidget::Private::buildOverlays()
{
    canvas = new PaintOverlay(q);
    canvas->setObjectName(QStringLiteral("pcvRubberCanvas"));
    canvas->paintFn = [this](QPainter& p, const QSize&) { paintRubber(p); };
    canvas->setGeometry(q->rect());

    emptyHint = new PaintOverlay(q);
    emptyHint->setObjectName(QStringLiteral("pcvEmptyHint"));
    emptyHint->paintFn = [this](QPainter& p, const QSize& s) { paintEmptyHint(p, s); };
    emptyHint->setGeometry(q->rect());

    // Bottom-left legend (informational, mouse-transparent widget).
    legend = new LegendWidget(q);
    legend->setObjectName(QStringLiteral("pcvLegend"));
    legend->hide();

    // Bottom-right cursor coordinates.
    cursorLabel = new QLabel(q);
    cursorLabel->setObjectName(QStringLiteral("pcvCursorInfo"));
    cursorLabel->setTextFormat(Qt::PlainText);
    cursorLabel->setAttribute(Qt::WA_TransparentForMouseEvents, true);
    cursorLabel->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    cursorLabel->hide();

    // Top-left tool bar.
    toolPanel = new QWidget(q);
    preparePanel(toolPanel);
    {
        auto* lay = new QHBoxLayout(toolPanel);
        lay->setContentsMargins(6, 6, 6, 6);
        lay->setSpacing(4);
        toolGroup = new QButtonGroup(q);
        toolGroup->setExclusive(true);
        const struct {
            Tool tool;
            const char* text;
            const char* tip;
        } defs[5] = {
            {Tool::Browse, "浏览", "浏览：左键拖动旋转；右键旋转，中键平移，滚轮缩放"},
            {Tool::Pick, "点选", "点选：左键点击选择 6 像素内最近可见点；Shift 加选，Ctrl 减选"},
            {Tool::RectSelect, "矩形", "矩形选择：左键拖拽框选；Shift 加选，Ctrl 减选"},
            {Tool::LassoSelect, "套索", "套索选择：左键拖拽绘制多边形；Shift 加选，Ctrl 减选"},
            {Tool::CropBox, "裁剪盒", "裁剪盒：拖动盒面/手柄调整轴对齐范围，或输入数值后应用"},
        };
        for (const auto& def : defs) {
            auto* btn = new QToolButton(toolPanel);
            btn->setText(ViewportWidget::tr(def.text));
            btn->setToolTip(ViewportWidget::tr(def.tip));
            btn->setCheckable(true);
            btn->setToolButtonStyle(Qt::ToolButtonTextOnly);
            btn->setCursor(Qt::PointingHandCursor);
            btn->setFocusPolicy(Qt::NoFocus);
            btn->setMinimumHeight(26);
            lay->addWidget(btn);
            const int id = static_cast<int>(def.tool);
            toolGroup->addButton(btn, id);
            toolButtons[id] = btn;
        }
        QObject::connect(toolGroup, &QButtonGroup::idClicked, q, [this](int id) {
            setToolInternal(static_cast<Tool>(id), true);
        });
        toolButtons[static_cast<int>(Tool::Browse)]->setChecked(true);

        lay->addSpacing(6);
        penetrateButton = new QToolButton(toolPanel);
        penetrateButton->setObjectName(QStringLiteral("pcvPenetrateButton"));
        penetrateButton->setText(ViewportWidget::tr("穿透"));
        penetrateButton->setToolTip(ViewportWidget::tr(
            "选择模式：关闭时仅选择可见（未被遮挡）的点；开启时穿透选择视线上的全部点"));
        penetrateButton->setCheckable(true);
        penetrateButton->setChecked(penetrate);
        penetrateButton->setToolButtonStyle(Qt::ToolButtonTextOnly);
        penetrateButton->setCursor(Qt::PointingHandCursor);
        penetrateButton->setFocusPolicy(Qt::NoFocus);
        penetrateButton->setMinimumHeight(26);
        lay->addWidget(penetrateButton);
        QObject::connect(penetrateButton, &QToolButton::toggled, q,
                         [this](bool checked) { penetrate = checked; });
    }

    // Top-right view bar.
    viewPanel = new QWidget(q);
    preparePanel(viewPanel);
    {
        auto* lay = new QHBoxLayout(viewPanel);
        lay->setContentsMargins(6, 5, 6, 5);
        lay->setSpacing(4);

        compass = new CompassWidget(viewPanel);
        compass->onClick = [this]() { cyclePreset(); };
        lay->addWidget(compass);

        presetCombo = new QComboBox(viewPanel);
        presetCombo->setToolTip(ViewportWidget::tr("切换视角预设"));
        presetCombo->setFocusPolicy(Qt::NoFocus);
        const struct {
            ViewPreset preset;
            const char* text;
        } presets[8] = {
            {ViewPreset::Iso, "等轴"},
            {ViewPreset::Top, "顶视"},
            {ViewPreset::Bottom, "底视"},
            {ViewPreset::Front, "前视"},
            {ViewPreset::Back, "后视"},
            {ViewPreset::Left, "左视"},
            {ViewPreset::Right, "右视"},
            {ViewPreset::Iso, "自由"},
        };
        for (int i = 0; i < 8; ++i) {
            presetCombo->addItem(ViewportWidget::tr(presets[i].text),
                                 (i == 7) ? -1 : static_cast<int>(presets[i].preset));
        }
        QObject::connect(presetCombo, QOverload<int>::of(&QComboBox::activated), q,
                         [this](int index) {
                             if (!presetCombo) {
                                 return;
                             }
                             const int data = presetCombo->itemData(index).toInt();
                             if (data >= 0) {
                                 setViewPresetInternal(static_cast<ViewPreset>(data));
                             }
                         });
        lay->addWidget(presetCombo);

        orthoButton = new QToolButton(viewPanel);
        orthoButton->setCheckable(true);
        orthoButton->setToolButtonStyle(Qt::ToolButtonTextOnly);
        orthoButton->setCursor(Qt::PointingHandCursor);
        orthoButton->setFocusPolicy(Qt::NoFocus);
        orthoButton->setToolTip(ViewportWidget::tr("切换正交/透视投影"));
        orthoButton->setText(ViewportWidget::tr("透视"));
        QObject::connect(orthoButton, &QToolButton::clicked, q, [this](bool) {
            setOrthoInternal(!ortho);
        });
        lay->addWidget(orthoButton);

        fitAllButton = new QToolButton(viewPanel);
        fitAllButton->setText(ViewportWidget::tr("适应全部"));
        fitAllButton->setToolTip(ViewportWidget::tr("适应全部图层 (F)"));
        fitAllButton->setToolButtonStyle(Qt::ToolButtonTextOnly);
        fitAllButton->setCursor(Qt::PointingHandCursor);
        fitAllButton->setFocusPolicy(Qt::NoFocus);
        QObject::connect(fitAllButton, &QToolButton::clicked, q, [this]() {
            const Bounds b = computeSceneBounds(true);
            if (b.isValid()) {
                fitBounds(b);
            } else {
                const Bounds all = computeSceneBounds(false);
                if (all.isValid()) {
                    fitBounds(all);
                }
            }
        });
        lay->addWidget(fitAllButton);

        fitSelButton = new QToolButton(viewPanel);
        fitSelButton->setText(ViewportWidget::tr("适应选中"));
        fitSelButton->setToolTip(ViewportWidget::tr("适应选中点 (Shift+F)"));
        fitSelButton->setToolButtonStyle(Qt::ToolButtonTextOnly);
        fitSelButton->setCursor(Qt::PointingHandCursor);
        fitSelButton->setFocusPolicy(Qt::NoFocus);
        QObject::connect(fitSelButton, &QToolButton::clicked, q, [this]() {
            q->fitSelection();
        });
        lay->addWidget(fitSelButton);
    }

    // Bottom-center selection context bar.
    selectionBar = new QWidget(q);
    preparePanel(selectionBar);
    {
        auto* lay = new QHBoxLayout(selectionBar);
        lay->setContentsMargins(8, 5, 8, 5);
        lay->setSpacing(5);
        selectionLabel = new QLabel(selectionBar);
        selectionLabel->setObjectName(QStringLiteral("pcvSelectionCount"));
        lay->addWidget(selectionLabel);
        auto makeBtn = [&](const QString& text, const QString& tip) {
            auto* b = new QPushButton(text, selectionBar);
            b->setToolTip(tip);
            b->setCursor(Qt::PointingHandCursor);
            b->setFocusPolicy(Qt::NoFocus);
            lay->addWidget(b);
            return b;
        };
        btnExtract = makeBtn(ViewportWidget::tr("提取为新图层"), ViewportWidget::tr("将选中点提取为新图层"));
        btnInvert = makeBtn(ViewportWidget::tr("反选"), ViewportWidget::tr("反选当前图层可选点"));
        btnHide = makeBtn(ViewportWidget::tr("隐藏选中"), ViewportWidget::tr("隐藏选中点"));
        btnRemove = makeBtn(ViewportWidget::tr("移除选中点"), ViewportWidget::tr("从当前图层移除选中点"));
        btnClear = makeBtn(ViewportWidget::tr("取消选择"), ViewportWidget::tr("清除当前图层选择"));
        QObject::connect(btnExtract, &QPushButton::clicked, q, [this]() {
            if (Document* d = doc.data()) {
                d->extractSelected(d->activeLayerId());
            }
        });
        QObject::connect(btnInvert, &QPushButton::clicked, q, [this]() {
            if (Document* d = doc.data()) {
                d->invertSelection(d->activeLayerId());
            }
        });
        QObject::connect(btnHide, &QPushButton::clicked, q, [this]() {
            if (Document* d = doc.data()) {
                d->hideSelectedPoints(d->activeLayerId());
            }
        });
        QObject::connect(btnRemove, &QPushButton::clicked, q, [this]() {
            if (Document* d = doc.data()) {
                d->removeSelectedPoints(d->activeLayerId());
            }
        });
        QObject::connect(btnClear, &QPushButton::clicked, q, [this]() {
            if (Document* d = doc.data()) {
                d->clearSelection(d->activeLayerId());
            }
        });
        selectionBar->hide();
    }

    // Crop box numeric panel.
    cropPanel = new QWidget(q);
    preparePanel(cropPanel);
    {
        auto* v = new QVBoxLayout(cropPanel);
        v->setContentsMargins(8, 6, 8, 6);
        v->setSpacing(4);
        const char* axisNames[3] = {"X", "Y", "Z"};
        for (int a = 0; a < 3; ++a) {
            auto* row = new QHBoxLayout();
            row->setSpacing(4);
            auto* lbl = new QLabel(QString::fromLatin1(axisNames[a]), cropPanel);
            lbl->setMinimumWidth(10);
            row->addWidget(lbl);
            spinMin[a] = new QDoubleSpinBox(cropPanel);
            spinMin[a]->setDecimals(4);
            spinMin[a]->setRange(-1e15, 1e15);
            spinMin[a]->setSingleStep(0.1);
            spinMin[a]->setKeyboardTracking(false);
            spinMin[a]->setButtonSymbols(QAbstractSpinBox::NoButtons);
            spinMin[a]->setToolTip(ViewportWidget::tr("最小值"));
            row->addWidget(spinMin[a]);
            auto* tilde = new QLabel(QStringLiteral("—"), cropPanel);
            row->addWidget(tilde);
            spinMax[a] = new QDoubleSpinBox(cropPanel);
            spinMax[a]->setDecimals(4);
            spinMax[a]->setRange(-1e15, 1e15);
            spinMax[a]->setSingleStep(0.1);
            spinMax[a]->setKeyboardTracking(false);
            spinMax[a]->setButtonSymbols(QAbstractSpinBox::NoButtons);
            spinMax[a]->setToolTip(ViewportWidget::tr("最大值"));
            row->addWidget(spinMax[a]);
            QObject::connect(spinMin[a], QOverload<double>::of(&QDoubleSpinBox::valueChanged), q,
                             [this](double) { onCropSpinChanged(); });
            QObject::connect(spinMax[a], QOverload<double>::of(&QDoubleSpinBox::valueChanged), q,
                             [this](double) { onCropSpinChanged(); });
            v->addLayout(row);
        }
        auto* actionRow = new QHBoxLayout();
        actionRow->setSpacing(6);
        keepInsideRadio = new QRadioButton(ViewportWidget::tr("保留盒内"), cropPanel);
        keepOutsideRadio = new QRadioButton(ViewportWidget::tr("保留盒外"), cropPanel);
        keepInsideRadio->setChecked(true);
        auto* rg = new QButtonGroup(cropPanel);
        rg->addButton(keepInsideRadio);
        rg->addButton(keepOutsideRadio);
        actionRow->addWidget(keepInsideRadio);
        actionRow->addWidget(keepOutsideRadio);
        actionRow->addStretch(1);
        applyCropButton = new QPushButton(ViewportWidget::tr("应用裁剪"), cropPanel);
        applyCropButton->setFocusPolicy(Qt::NoFocus);
        cancelCropButton = new QPushButton(ViewportWidget::tr("取消"), cropPanel);
        cancelCropButton->setFocusPolicy(Qt::NoFocus);
        applyCropButton->setCursor(Qt::PointingHandCursor);
        cancelCropButton->setCursor(Qt::PointingHandCursor);
        actionRow->addWidget(applyCropButton);
        actionRow->addWidget(cancelCropButton);
        QObject::connect(applyCropButton, &QPushButton::clicked, q, [this]() {
            if (Document* d = doc.data()) {
                applyCropInternal(keepInsideRadio && keepInsideRadio->isChecked());
                Q_UNUSED(d);
            }
        });
        QObject::connect(cancelCropButton, &QPushButton::clicked, q, [this]() {
            cancelCropBoxInternal();
        });
        v->addLayout(actionRow);
        cropPanel->hide();
    }
}

void ViewportWidget::Private::applyPalette(const Palette& p)
{
    pal = p;
    if (renderer) {
        renderer->SetBackground(pal.background.redF(), pal.background.greenF(), pal.background.blueF());
    }
    if (boxRep) {
        boxRep->SetForegroundColor(pal.selection.redF(), pal.selection.greenF(), pal.selection.blueF());
        boxRep->SetInteractionColor(pal.accent.redF(), pal.accent.greenF(), pal.accent.blueF());
    }
    const QString panelCss = panelStyleSheet(pal);
    for (QWidget* w : {toolPanel, viewPanel, selectionBar, cropPanel}) {
        if (w) {
            w->setStyleSheet(panelCss);
        }
    }
    if (cursorLabel) {
        cursorLabel->setStyleSheet(cursorLabelStyleSheet(pal));
    }
    if (compass) {
        compass->setPalette(pal.border, pal.surface);
    }
    if (legend) {
        updateLegend();
    }
    if (canvas) {
        canvas->update();
    }
    if (emptyHint) {
        emptyHint->update();
    }
    for (auto& kv : layers) {
        LayerRender* rl = kv.second.get();
        if (rl && rl->selActor) {
            const QColor c = pal.selection;
            rl->selActor->GetProperty()->SetColor(c.redF(), c.greenF(), c.blueF());
        }
    }
}

void ViewportWidget::Private::onThemeManagerChanged(bool dark)
{
    darkTheme = dark;
    applyPalette(paletteFromManager(dark));
    renderNow();
}

void ViewportWidget::Private::paintRubber(QPainter& p) const
{
    if (mode == DragMode::Rect) {
        const QRectF r = QRectF(pressPos, lastMousePos).normalized();
        QColor fill = pal.accent;
        fill.setAlpha(45);
        p.setBrush(fill);
        p.setPen(QPen(pal.accent, 1.5));
        p.drawRect(r);
    } else if (mode == DragMode::Lasso) {
        if (lassoPoints.size() >= 2) {
            QPainterPath path;
            path.moveTo(lassoPoints.first());
            for (int i = 1; i < lassoPoints.size(); ++i) {
                path.lineTo(lassoPoints[i]);
            }
            QColor fill = pal.accent;
            fill.setAlpha(38);
            p.setBrush(fill);
            p.setPen(QPen(pal.accent, 1.5));
            p.drawPath(path);
        } else if (lassoPoints.size() == 1) {
            p.setBrush(Qt::NoBrush);
            p.setPen(QPen(pal.accent, 1.5));
            p.drawEllipse(lassoPoints.first(), 3.0, 3.0);
        }
    }
}

void ViewportWidget::Private::paintEmptyHint(QPainter& p, const QSize& size) const
{
    if (doc && doc->layerCount() > 0) {
        return;
    }
    const QRectF box((size.width() - 440.0) * 0.5, (size.height() - 104.0) * 0.5, 440.0, 104.0);
    QColor bg = pal.panel;
    bg.setAlpha(232);
    p.setPen(QPen(pal.border, 1.0));
    p.setBrush(bg);
    p.drawRoundedRect(box, 10.0, 10.0);

    QFont title = p.font();
    title.setPointSize(13);
    title.setWeight(QFont::DemiBold);
    p.setFont(title);
    p.setPen(pal.text);
    p.drawText(QRectF(box.left() + 16.0, box.top() + 20.0, box.width() - 32.0, 28.0),
               Qt::AlignHCenter | Qt::AlignVCenter,
               ViewportWidget::tr("拖放或点击“打开”加载点云"));

    QFont sub = p.font();
    sub.setPointSize(10);
    sub.setWeight(QFont::Normal);
    p.setFont(sub);
    p.setPen(pal.textMuted);
    p.drawText(QRectF(box.left() + 16.0, box.top() + 52.0, box.width() - 32.0, 22.0),
               Qt::AlignHCenter | Qt::AlignVCenter,
               ViewportWidget::tr("支持 PCD / PLY / CSV / XYZ / LAS / LAZ"));
    p.drawText(QRectF(box.left() + 16.0, box.top() + 72.0, box.width() - 32.0, 20.0),
               Qt::AlignHCenter | Qt::AlignVCenter,
               ViewportWidget::tr("右键拖动旋转 · 中键平移 · 滚轮向光标缩放"));
}

void ViewportWidget::Private::repositionOverlays()
{
    if (!q) {
        return;
    }
    const QSize s = q->size();
    if (native) {
        native->setGeometry(0, 0, s.width(), s.height());
    }
    if (canvas) {
        canvas->setGeometry(0, 0, s.width(), s.height());
    }
    if (emptyHint) {
        emptyHint->setGeometry(0, 0, s.width(), s.height());
    }
    const int margin = 12;
    if (toolPanel) {
        toolPanel->adjustSize();
        toolPanel->move(margin, margin);
    }
    if (viewPanel) {
        viewPanel->adjustSize();
        viewPanel->move(std::max(margin, s.width() - viewPanel->width() - margin), margin);
    }
    if (legend && legend->isVisible()) {
        legend->move(margin, std::max(margin, s.height() - legend->height() - margin));
    }
    if (cursorLabel && cursorLabel->isVisible()) {
        cursorLabel->adjustSize();
        cursorLabel->move(std::max(margin, s.width() - cursorLabel->width() - margin),
                          std::max(margin, s.height() - cursorLabel->height() - margin));
    }
    if (selectionBar) {
        selectionBar->adjustSize();
        if (selectionBar->isVisible()) {
            selectionBar->move(std::max(margin, (s.width() - selectionBar->width()) / 2),
                               std::max(margin, s.height() - selectionBar->height() - margin));
        }
    }
    if (cropPanel) {
        cropPanel->adjustSize();
        if (cropPanel->isVisible()) {
            int y = s.height() - cropPanel->height() - margin;
            if (selectionBar && selectionBar->isVisible()) {
                y = selectionBar->y() - cropPanel->height() - 8;
            }
            cropPanel->move(std::max(margin, (s.width() - cropPanel->width()) / 2), std::max(margin, y));
        }
    }
    if (emptyHint) {
        emptyHint->update();
    }
    if (canvas) {
        canvas->update();
    }
}

void ViewportWidget::Private::updateLegend()
{
    if (!legend) {
        return;
    }
    const Layer* layer = nullptr;
    if (doc) {
        layer = doc->layer(doc->activeLayerId());
    }
    if (!layer || !layer->data || layer->color.mode != ColorMode::Scalar) {
        legend->hide();
        return;
    }
    QString field = layer->color.scalarField;
    if (field.isEmpty()) {
        field = QString::fromLatin1(kElevationField);
    }
    double minV = 0.0;
    double maxV = 1.0;
    auto it = layers.find(layer->id);
    bool haveRange = false;
    if (it != layers.end() && it->second && it->second->scalarRangeValid &&
        it->second->scalarFieldUsed == field) {
        minV = it->second->scalarMin;
        maxV = it->second->scalarMax;
        haveRange = true;
    }
    if (!layer->color.autoRange) {
        minV = layer->color.rangeMin;
        maxV = layer->color.rangeMax;
        haveRange = true;
    }
    if (!haveRange) {
        // Compute over visible points (or all points when none are visible).
        const PointCloudData& data = *layer->data;
        const size_t n = data.size();
        const Vec3d origin = data.origin();
        bool first = true;
        auto consider = [&](size_t i) {
            double v = 0.0;
            if (isElevationField(field)) {
                v = origin.z + static_cast<double>(data.points()[i].z);
            } else if (data.hasScalar(field)) {
                v = static_cast<double>(data.scalars(field)[i]);
            } else {
                return;
            }
            if (!std::isfinite(v)) {
                return;
            }
            if (first) {
                minV = maxV = v;
                first = false;
            } else {
                minV = std::min(minV, v);
                maxV = std::max(maxV, v);
            }
        };
        const std::vector<qint32>* labels = nullptr;
        QString labelField = layer->color.labelField;
        if (labelField.isEmpty()) {
            const QStringList fields = data.labelFields();
            if (!fields.isEmpty()) {
                labelField = fields.first();
            }
        }
        if (!layer->hiddenLabels.isEmpty() && !labelField.isEmpty() && data.hasLabels(labelField)) {
            labels = &data.labels(labelField);
        }
        const bool allVisible = layer->visible;
        for (size_t i = 0; i < n; ++i) {
            if (!allVisible) {
                break;
            }
            if (!layer->hidden.empty() && i < layer->hidden.size() && layer->hidden[i] != 0) {
                continue;
            }
            if (labels && layer->hiddenLabels.contains((*labels)[i])) {
                continue;
            }
            consider(i);
        }
        if (first) {
            // Fall back to all points.
            for (size_t i = 0; i < n; ++i) {
                consider(i);
            }
        }
        if (first) {
            minV = 0.0;
            maxV = 1.0;
        }
    }
    LegendWidget::Data d;
    d.panel = pal.panel;
    d.border = pal.border;
    d.text = pal.text;
    d.textMuted = pal.textMuted;
    d.cmap = layer->color.colormap;
    d.minValue = minV;
    d.maxValue = maxV;
    d.field = isElevationField(field) ? ViewportWidget::tr("高程 Z (elevation)") : field;
    legend->setData(d);
    legend->adjustSize();
    legend->show();
}

void ViewportWidget::Private::updateSelectionBar()
{
    if (!selectionBar) {
        return;
    }
    const Layer* layer = nullptr;
    if (doc) {
        layer = doc->layer(doc->activeLayerId());
    }
    size_t count = 0;
    if (layer && !layer->selected.empty()) {
        for (quint8 v : layer->selected) {
            if (v != 0) {
                ++count;
            }
        }
    }
    if (!layer || count == 0) {
        selectionBar->hide();
        return;
    }
    if (selectionLabel) {
        selectionLabel->setText(ViewportWidget::tr("已选 %1 点").arg(static_cast<qulonglong>(count)));
    }
    selectionBar->adjustSize();
    selectionBar->show();
}

void ViewportWidget::Private::updateCropPanel()
{
    if (!cropPanel) {
        return;
    }
    if (!cropBounds.isValid()) {
        return;
    }
    updatingCropUi = true;
    const double vals[6] = {cropBounds.min.x, cropBounds.max.x, cropBounds.min.y,
                            cropBounds.max.y, cropBounds.min.z, cropBounds.max.z};
    for (int a = 0; a < 3; ++a) {
        if (spinMin[a]) {
            const QSignalBlocker b1(spinMin[a]);
            spinMin[a]->setValue(vals[a * 2]);
        }
        if (spinMax[a]) {
            const QSignalBlocker b2(spinMax[a]);
            spinMax[a]->setValue(vals[a * 2 + 1]);
        }
    }
    updatingCropUi = false;
    if (cropPanel->isVisible()) {
        repositionOverlays();
    }
}

void ViewportWidget::Private::updateCropPanelVisibility()
{
    if (!cropPanel) {
        return;
    }
    const bool show = tool == Tool::CropBox && cropVisible && cropBounds.isValid();
    // Use isHidden() (explicit visibility) rather than isVisible(), which is
    // also false while the parent viewport has not been shown yet.
    if (show == cropPanel->isHidden()) {
        cropPanel->setVisible(show);
    }
    if (show) {
        updateCropPanel();
        repositionOverlays();
    }
}

void ViewportWidget::Private::updateOverlays()
{
    for (int i = 0; i < 5; ++i) {
        if (toolButtons[i]) {
            const QSignalBlocker b(toolButtons[i]);
            toolButtons[i]->setChecked(i == static_cast<int>(tool));
        }
    }
    if (orthoButton) {
        const QSignalBlocker b(orthoButton);
        orthoButton->setChecked(ortho);
        orthoButton->setText(ortho ? ViewportWidget::tr("正交") : ViewportWidget::tr("透视"));
    }
    updatePresetCombo();
    updateCompass();
    updateLegend();
    updateSelectionBar();
    updateCropPanelVisibility();
    if (emptyHint) {
        const bool empty = !doc || doc->layerCount() == 0;
        emptyHint->setVisible(empty);
        emptyHint->update();
    }
    if (cursorLabel) {
        cursorLabel->setVisible(hoverValid && !cursorLabel->text().isEmpty());
    }
    if (canvas) {
        canvas->update();
    }
    repositionOverlays();
}

// ---------------------------------------------------------------------------
// Theme public helper
// ---------------------------------------------------------------------------

void ViewportWidget::Private::updatePresetCombo()
{
    if (!presetCombo) {
        return;
    }
    const QSignalBlocker blocker(presetCombo);
    const int comboPresets[8] = {static_cast<int>(ViewPreset::Iso), static_cast<int>(ViewPreset::Top),
                                 static_cast<int>(ViewPreset::Bottom), static_cast<int>(ViewPreset::Front),
                                 static_cast<int>(ViewPreset::Back), static_cast<int>(ViewPreset::Left),
                                 static_cast<int>(ViewPreset::Right), -1};
    int index = 7;
    for (int i = 0; i < 8; ++i) {
        if (comboPresets[i] == currentPreset) {
            index = i;
            break;
        }
    }
    presetCombo->setCurrentIndex(index);
}

void ViewportWidget::Private::updateCompass()
{
    if (!compass) {
        return;
    }
    const Vec3d dir = vnorm(viewDir);
    const Vec3d forward = vmul(dir, -1.0);
    Vec3d right = vcross(forward, viewUp);
    if (vlen(right) < 1e-9) {
        right = {1.0, 0.0, 0.0};
    } else {
        right = vnorm(right);
    }
    const Vec3d camUp = vnorm(vcross(right, forward));
    CompassWidget::Axes a;
    a.right[0] = right.x;
    a.right[1] = right.y;
    a.right[2] = right.z;
    a.up[0] = camUp.x;
    a.up[1] = camUp.y;
    a.up[2] = camUp.z;
    a.fwd[0] = forward.x;
    a.fwd[1] = forward.y;
    a.fwd[2] = forward.z;
    compass->setAxes(a);
}

// ---------------------------------------------------------------------------
// Scene building
// ---------------------------------------------------------------------------

LayerRender* ViewportWidget::Private::ensureLayerRender(LayerId id, const Layer& layer)
{
    auto it = layers.find(id);
    if (it != layers.end()) {
        return it->second.get();
    }
    auto rl = std::make_unique<LayerRender>();

    rl->points = vtkSmartPointer<vtkPoints>::New();
    rl->coords = vtkSmartPointer<vtkFloatArray>::New();
    rl->coords->SetNumberOfComponents(3);
    rl->points->SetData(rl->coords);
    rl->colors = vtkSmartPointer<vtkUnsignedCharArray>::New();
    rl->colors->SetNumberOfComponents(3);
    rl->polyData = vtkSmartPointer<vtkPolyData>::New();
    rl->polyData->SetPoints(rl->points);
    rl->polyData->GetPointData()->SetScalars(rl->colors);
    rl->mapper = vtkSmartPointer<vtkPolyDataMapper>::New();
    rl->mapper->SetInputData(rl->polyData);
    rl->mapper->SetScalarModeToUsePointData();
    rl->mapper->SetColorModeToDirectScalars();
    rl->mapper->ScalarVisibilityOn();
    rl->actor = vtkSmartPointer<vtkActor>::New();
    rl->actor->SetMapper(rl->mapper);
    rl->actor->GetProperty()->SetPointSize(std::max(1.0f, layer.pointSize));
    rl->actor->GetProperty()->SetOpacity(std::clamp(layer.opacity, 0.0f, 1.0f));
    rl->actor->GetProperty()->LightingOff();
    rl->actor->GetProperty()->RenderPointsAsSpheresOff();
    rl->actor->SetVisibility(layer.visible);
    renderer->AddActor(rl->actor);

    rl->selPoints = vtkSmartPointer<vtkPoints>::New();
    rl->selCoords = vtkSmartPointer<vtkFloatArray>::New();
    rl->selCoords->SetNumberOfComponents(3);
    rl->selPoints->SetData(rl->selCoords);
    rl->selPolyData = vtkSmartPointer<vtkPolyData>::New();
    rl->selPolyData->SetPoints(rl->selPoints);
    rl->selMapper = vtkSmartPointer<vtkPolyDataMapper>::New();
    rl->selMapper->SetInputData(rl->selPolyData);
    rl->selMapper->ScalarVisibilityOff();
    rl->selMapper->SetRelativeCoincidentTopologyPointOffsetParameter(-1.0);
    rl->selActor = vtkSmartPointer<vtkActor>::New();
    rl->selActor->SetMapper(rl->selMapper);
    rl->selActor->GetProperty()->SetPointSize(std::max(1.0f, layer.pointSize) + 2.0f);
    rl->selActor->GetProperty()->SetOpacity(1.0f);
    rl->selActor->GetProperty()->LightingOff();
    rl->selActor->GetProperty()->RenderPointsAsSpheresOff();
    rl->selActor->GetProperty()->SetColor(pal.selection.redF(), pal.selection.greenF(), pal.selection.blueF());
    rl->selActor->PickableOff();
    rl->selActor->SetVisibility(0);
    renderer->AddActor(rl->selActor);

    LayerRender* ptr = rl.get();
    layers.emplace(id, std::move(rl));
    return ptr;
}

void ViewportWidget::Private::rebuildLayerGeometry(LayerId id, const Layer& layer)
{
    LayerRender* rl = ensureLayerRender(id, layer);
    if (!rl) {
        return;
    }
    PointCloudData::Ptr data = layer.data;
    rl->visibleIndices.clear();
    rl->scalarRangeValid = false;
    if (!data || data->empty()) {
        rl->coords->SetNumberOfTuples(0);
        rl->points->SetData(rl->coords);
        rl->colors->SetNumberOfTuples(0);
        rl->polyData->GetPointData()->SetScalars(rl->colors);
        updateVertexCells(rl->verts, 0);
        rl->polyData->SetVerts(rl->verts);
        rl->polyData->Modified();
        rl->actor->SetVisibility(0);
        rl->selActor->SetVisibility(0);
        rl->selCount = 0;
        rl->highlightVisible = false;
        return;
    }

    const size_t n = data->size();
    QString resolvedLabelField = layer.color.labelField;
    if (resolvedLabelField.isEmpty()) {
        const QStringList fields = data->labelFields();
        if (!fields.isEmpty()) {
            resolvedLabelField = fields.first();
        }
    }
    rl->labelFieldUsed = resolvedLabelField;
    rl->hiddenLabelsUsed = layer.hiddenLabels;

    const std::vector<qint32>* labels = nullptr;
    if (!layer.hiddenLabels.isEmpty() && !resolvedLabelField.isEmpty() &&
        data->hasLabels(resolvedLabelField)) {
        labels = &data->labels(resolvedLabelField);
    }
    const std::vector<Vec3f>& pts = data->points();
    const bool hasHiddenMask = !layer.hidden.empty();
    if (layer.visible) {
        if (!hasHiddenMask && !labels) {
            rl->visibleIndices.reserve(n);
            for (size_t i = 0; i < n; ++i) {
                rl->visibleIndices.push_back(static_cast<quint32>(i));
            }
        } else {
            for (size_t i = 0; i < n; ++i) {
                if (hasHiddenMask && i < layer.hidden.size() && layer.hidden[i] != 0) {
                    continue;
                }
                if (labels && layer.hiddenLabels.contains((*labels)[i])) {
                    continue;
                }
                rl->visibleIndices.push_back(static_cast<quint32>(i));
            }
        }
    }

    const size_t m = rl->visibleIndices.size();
    if (rl->coords->GetNumberOfTuples() != static_cast<vtkIdType>(m)) {
        rl->coords->SetNumberOfTuples(static_cast<vtkIdType>(m));
    }
    float* dst = m > 0 ? rl->coords->GetPointer(0) : nullptr;
    const DisplayXform xf = makeDisplayXform(layer);
    if (!xf.preview) {
        for (size_t k = 0; k < m; ++k) {
            const Vec3f& p = pts[rl->visibleIndices[k]];
            float* d = dst + k * 3;
            d[0] = p.x;
            d[1] = p.y;
            d[2] = p.z;
        }
    } else {
        for (size_t k = 0; k < m; ++k) {
            const Vec3f& p = pts[rl->visibleIndices[k]];
            float* d = dst + k * 3;
            d[0] = static_cast<float>(xf.lin[0] * p.x + xf.lin[1] * p.y + xf.lin[2] * p.z);
            d[1] = static_cast<float>(xf.lin[3] * p.x + xf.lin[4] * p.y + xf.lin[5] * p.z);
            d[2] = static_cast<float>(xf.lin[6] * p.x + xf.lin[7] * p.y + xf.lin[8] * p.z);
        }
    }
    rl->coords->Modified();
    rl->points->SetData(rl->coords);
    rl->points->Modified();
    rl->polyData->SetPoints(rl->points);
    updateVertexCells(rl->verts, m);
    rl->polyData->SetVerts(rl->verts);
    rl->actor->SetPosition(xf.offset.x, xf.offset.y, xf.offset.z);
    rl->actor->GetProperty()->SetPointSize(std::max(1.0f, layer.pointSize));
    rl->actor->GetProperty()->SetOpacity(std::clamp(layer.opacity, 0.0f, 1.0f));
    rl->actor->SetVisibility(layer.visible && m > 0);

    rl->selActor->SetPosition(xf.offset.x, xf.offset.y, xf.offset.z);
    rl->selActor->GetProperty()->SetPointSize(std::max(1.0f, layer.pointSize) + 2.0f);
    const QColor sc = pal.selection;
    rl->selActor->GetProperty()->SetColor(sc.redF(), sc.greenF(), sc.blueF());

    rebuildLayerColors(id, layer);
    rebuildHighlight(id, layer);
}

void ViewportWidget::Private::rebuildLayerColors(LayerId id, const Layer& layer)
{
    auto it = layers.find(id);
    if (it == layers.end() || !it->second) {
        return;
    }
    LayerRender* rl = it->second.get();
    if (!rl->actor) {
        return;
    }
    const size_t m = rl->visibleIndices.size();
    if (!layer.data || m == 0) {
        rl->colors->SetNumberOfTuples(0);
        rl->polyData->GetPointData()->SetScalars(rl->colors);
        rl->polyData->Modified();
        rl->scalarRangeValid = false;
        return;
    }
    const PointCloudData& data = *layer.data;
    if (rl->colors->GetNumberOfTuples() != static_cast<vtkIdType>(m)) {
        rl->colors->SetNumberOfTuples(static_cast<vtkIdType>(m));
    }
    unsigned char* dst = rl->colors->GetPointer(0);
    const ColorConfig& cfg = layer.color;
    rl->scalarRangeValid = false;

    auto fillSingle = [&](const Color3u8& c) {
        for (size_t k = 0; k < m; ++k) {
            unsigned char* d = dst + k * 3;
            d[0] = c.r;
            d[1] = c.g;
            d[2] = c.b;
        }
    };

    if (cfg.mode == ColorMode::Single) {
        fillSingle(cfg.singleColor);
        rl->scalarFieldUsed.clear();
    } else if (cfg.mode == ColorMode::Rgb) {
        if (data.hasColors()) {
            const std::vector<Color3u8>& colors = data.colors();
            for (size_t k = 0; k < m; ++k) {
                const Color3u8& c = colors[rl->visibleIndices[k]];
                unsigned char* d = dst + k * 3;
                d[0] = c.r;
                d[1] = c.g;
                d[2] = c.b;
            }
        } else {
            fillSingle(cfg.singleColor);
            if (!rl->warnedNoRgb) {
                rl->warnedNoRgb = true;
                pcv::platform::logWarning(
                    QStringLiteral("render"),
                    ViewportWidget::tr("图层“%1”没有颜色数据，回退为单色显示").arg(layer.name));
            }
        }
        rl->scalarFieldUsed.clear();
    } else if (cfg.mode == ColorMode::Scalar) {
        QString field = cfg.scalarField;
        if (field.isEmpty()) {
            field = QString::fromLatin1(kElevationField);
        }
        const bool elevation = isElevationField(field);
        const bool hasScalar = data.hasScalar(field);
        const std::vector<float>* scalarValues = hasScalar ? &data.scalars(field) : nullptr;
        const Vec3d origin = data.origin();
        const std::vector<Vec3f>& pts = data.points();

        auto valueAt = [&](size_t orig) -> double {
            if (elevation) {
                return origin.z + static_cast<double>(pts[orig].z);
            }
            if (scalarValues) {
                return static_cast<double>((*scalarValues)[orig]);
            }
            return std::numeric_limits<double>::quiet_NaN();
        };

        double minV = 0.0;
        double maxV = 1.0;
        if (cfg.autoRange) {
            bool first = true;
            for (size_t k = 0; k < m; ++k) {
                const double v = valueAt(rl->visibleIndices[k]);
                if (!std::isfinite(v)) {
                    continue;
                }
                if (first) {
                    minV = maxV = v;
                    first = false;
                } else {
                    minV = std::min(minV, v);
                    maxV = std::max(maxV, v);
                }
            }
            if (first) {
                minV = 0.0;
                maxV = 1.0;
            }
        } else {
            minV = static_cast<double>(cfg.rangeMin);
            maxV = static_cast<double>(cfg.rangeMax);
        }
        const auto& lut = colormapLut(cfg.colormap);
        for (size_t k = 0; k < m; ++k) {
            const double v = valueAt(rl->visibleIndices[k]);
            const double t = normalizeScalar(v, minV, maxV);
            const int idx = std::clamp(static_cast<int>(std::lround(t * (kLutSize - 1))), 0, kLutSize - 1);
            const Rgb8& c = lut[static_cast<size_t>(idx)];
            unsigned char* d = dst + k * 3;
            d[0] = c.r;
            d[1] = c.g;
            d[2] = c.b;
        }
        rl->scalarFieldUsed = field;
        rl->scalarMin = minV;
        rl->scalarMax = maxV;
        rl->scalarRangeValid = true;
    } else { // Label
        QString field = cfg.labelField;
        if (field.isEmpty()) {
            const QStringList fields = data.labelFields();
            if (!fields.isEmpty()) {
                field = fields.first();
            }
        }
        if (field.isEmpty() || !data.hasLabels(field)) {
            fillSingle(cfg.singleColor);
            rl->scalarFieldUsed.clear();
        } else {
            const QList<qint32> uniq = data.uniqueLabels(field);
            QHash<qint32, int> slot;
            slot.reserve(uniq.size());
            for (int i = 0; i < uniq.size(); ++i) {
                slot.insert(uniq[i], i);
            }
            const std::vector<qint32>& labels = data.labels(field);
            const auto& palette = labelPalette();
            for (size_t k = 0; k < m; ++k) {
                const qint32 lab = labels[rl->visibleIndices[k]];
                const int s = slot.value(lab, 0);
                const int pi = ((s % kLabelPaletteSize) + kLabelPaletteSize) % kLabelPaletteSize;
                const Rgb8& c = palette[static_cast<size_t>(pi)];
                unsigned char* d = dst + k * 3;
                d[0] = c.r;
                d[1] = c.g;
                d[2] = c.b;
            }
            rl->scalarFieldUsed.clear();
        }
    }
    rl->polyData->GetPointData()->SetScalars(rl->colors);
    rl->polyData->Modified();
}

void ViewportWidget::Private::rebuildHighlight(LayerId id, const Layer& layer)
{
    auto it = layers.find(id);
    if (it == layers.end() || !it->second) {
        return;
    }
    LayerRender* rl = it->second.get();
    if (!rl->selActor) {
        return;
    }
    std::vector<size_t> selSlots;
    if (layer.visible && !layer.selected.empty()) {
        selSlots.reserve(std::min(rl->visibleIndices.size(), layer.selected.size()));
        for (size_t k = 0; k < rl->visibleIndices.size(); ++k) {
            const size_t orig = rl->visibleIndices[k];
            if (orig < layer.selected.size() && layer.selected[orig] != 0) {
                selSlots.push_back(k);
            }
        }
    }
    const vtkIdType cnt = static_cast<vtkIdType>(selSlots.size());
    rl->selCount = selSlots.size();
    if (rl->selCoords->GetNumberOfTuples() != cnt) {
        rl->selCoords->SetNumberOfTuples(cnt);
    }
    if (cnt > 0) {
        float* dst = rl->selCoords->GetPointer(0);
        const float* src = rl->coords->GetNumberOfTuples() > 0 ? rl->coords->GetPointer(0) : nullptr;
        if (src) {
            for (vtkIdType i = 0; i < cnt; ++i) {
                const size_t k = selSlots[static_cast<size_t>(i)];
                dst[i * 3 + 0] = src[k * 3 + 0];
                dst[i * 3 + 1] = src[k * 3 + 1];
                dst[i * 3 + 2] = src[k * 3 + 2];
            }
        }
        rl->selCoords->Modified();
        rl->selPoints->SetData(rl->selCoords);
        rl->selPoints->Modified();
        rl->selPolyData->SetPoints(rl->selPoints);
        updateVertexCells(rl->selVerts, selSlots.size());
        rl->selPolyData->SetVerts(rl->selVerts);
        rl->selActor->SetVisibility(layer.visible && layer.opacity > 0.0f ? 1 : 0);
        rl->highlightVisible = true;
    } else {
        rl->selPolyData->SetPoints(rl->selPoints);
        updateVertexCells(rl->selVerts, 0);
        rl->selPolyData->SetVerts(rl->selVerts);
        rl->selActor->SetVisibility(0);
        rl->highlightVisible = false;
    }
    rl->selActor->GetProperty()->SetPointSize(std::max(1.0f, layer.pointSize) + 2.0f);
    const QColor sc = pal.selection;
    rl->selActor->GetProperty()->SetColor(sc.redF(), sc.greenF(), sc.blueF());
    rl->selPolyData->Modified();
}

void ViewportWidget::Private::applyLayerAppearance(LayerId id, const Layer& layer)
{
    auto it = layers.find(id);
    if (it == layers.end() || !it->second) {
        return;
    }
    LayerRender* rl = it->second.get();
    const float ps = std::max(1.0f, layer.pointSize);
    if (rl->actor) {
        rl->actor->GetProperty()->SetPointSize(ps);
        rl->actor->GetProperty()->SetOpacity(std::clamp(layer.opacity, 0.0f, 1.0f));
    }
    if (rl->selActor) {
        rl->selActor->GetProperty()->SetPointSize(ps + 2.0f);
        const bool show = layer.visible && rl->selCount > 0 && layer.opacity > 0.0f;
        rl->selActor->SetVisibility(show ? 1 : 0);
    }
}

void ViewportWidget::Private::onLayerAdded(LayerId id)
{
    if (!doc) {
        return;
    }
    const Layer* layer = doc->layer(id);
    if (!layer) {
        return;
    }
    ensureLayerRender(id, *layer);
    rebuildLayerGeometry(id, *layer);
    updateSceneStats();
    const bool firstLayer = doc->layerCount() == 1;
    if (firstLayer) {
        const Bounds b = computeSceneBounds(false);
        if (b.isValid()) {
            fitBounds(b);
        }
    }
    updateOverlays();
    renderNow();
}

void ViewportWidget::Private::onLayerRemoved(LayerId id)
{
    auto it = layers.find(id);
    if (it != layers.end()) {
        LayerRender* rl = it->second.get();
        if (renderer) {
            if (rl->actor) {
                renderer->RemoveActor(rl->actor);
            }
            if (rl->selActor) {
                renderer->RemoveActor(rl->selActor);
            }
        }
        layers.erase(it);
    }
    if (doc && doc->layerCount() == 0) {
        clearHover(true);
        if (cropVisible) {
            showBoxWidget(false);
        }
        cropBounds = Bounds{};
        cropUserSet = false;
    }
    updateSceneStats();
    updateOverlays();
    renderNow();
}

void ViewportWidget::Private::onLayerChanged(LayerId id, LayerChangeFlags flags)
{
    if (!doc) {
        return;
    }
    const Layer* layer = doc->layer(id);
    if (!layer) {
        return;
    }
    const bool geometryDirty = flags.testFlag(LayerChange::Geometry);
    const bool visibility = flags.testFlag(LayerChange::Visibility);
    const bool appearance = flags.testFlag(LayerChange::Appearance);
    const bool color = flags.testFlag(LayerChange::Color);
    const bool selection = flags.testFlag(LayerChange::Selection);
    const bool transform = flags.testFlag(LayerChange::Transform);

    if (geometryDirty || visibility || transform) {
        rebuildLayerGeometry(id, *layer);
    } else if (color) {
        // The visible point set can change when hidden labels apply to a different label field.
        const PointCloudData* data = layer->data.get();
        QString resolvedLabelField = layer->color.labelField;
        if (resolvedLabelField.isEmpty() && data && !data->labelFields().isEmpty()) {
            resolvedLabelField = data->labelFields().first();
        }
        auto it = layers.find(id);
        bool visibleSetChanged = false;
        if (it != layers.end() && it->second) {
            LayerRender* rl = it->second.get();
            if (!layer->hiddenLabels.isEmpty() || !rl->hiddenLabelsUsed.isEmpty()) {
                if (resolvedLabelField != rl->labelFieldUsed ||
                    layer->hiddenLabels != rl->hiddenLabelsUsed) {
                    visibleSetChanged = true;
                }
            }
        }
        if (visibleSetChanged) {
            rebuildLayerGeometry(id, *layer);
        } else {
            rebuildLayerColors(id, *layer);
        }
    }
    if ((appearance || color || visibility) && !(geometryDirty || visibility || transform)) {
        applyLayerAppearance(id, *layer);
    }
    if (selection || geometryDirty || visibility || transform) {
        rebuildHighlight(id, *layer);
    }
    if (geometryDirty || transform || (visibility && layer->visible)) {
        updateSceneStats();
    }
    if (doc && doc->activeLayerId() == id) {
        updateLegend();
    }
    updateSelectionBar();
    if (doc && doc->activeLayerId() == id && cropVisible && !cropUserSet &&
        (geometryDirty || transform)) {
        initCropBoundsFromActive(false);
        placeBoxWidget(cropBounds);
        updateCropPanel();
    }
    updateOverlays();
    renderNow();
}

void ViewportWidget::Private::onActiveLayerChanged(LayerId id)
{
    Q_UNUSED(id);
    clearHover(true);
    if (doc && tool == Tool::CropBox && cropVisible) {
        if (!cropUserSet) {
            initCropBoundsFromActive(false);
            if (cropBounds.isValid()) {
                showBoxWidget(true);
                updateCropPanel();
                const auto counts = cropCounts(cropBounds);
                emit q->cropRegionChanged(cropBounds, counts.first, counts.second);
            } else {
                showBoxWidget(false);
            }
        }
    }
    updateOverlays();
    renderNow();
}

void ViewportWidget::Private::onSelectionChanged(LayerId id)
{
    if (!doc) {
        return;
    }
    const Layer* layer = doc->layer(id);
    if (layer) {
        rebuildHighlight(id, *layer);
    }
    updateOverlays();
    renderNow();
}

// ---------------------------------------------------------------------------
// Bounds and camera
// ---------------------------------------------------------------------------

Bounds ViewportWidget::Private::layerDisplayBounds(const Layer& layer) const
{
    if (!layer.data || layer.data->empty()) {
        return Bounds{};
    }
    Bounds b = layer.data->bounds();
    if (!b.isValid()) {
        return Bounds{};
    }
    b = ensureBoundsValidity(b);
    if (!b.isValid()) {
        return Bounds{};
    }
    if (!layer.hasPreviewTransform) {
        return b;
    }
    Bounds out;
    out.valid = true;
    bool first = true;
    for (int i = 0; i < 8; ++i) {
        const Vec3d corner{(i & 1) ? b.max.x : b.min.x, (i & 2) ? b.max.y : b.min.y,
                           (i & 4) ? b.max.z : b.min.z};
        const Vec3d p = layer.previewTransform.mapPoint(corner);
        if (!vfinite(p)) {
            continue;
        }
        if (first) {
            out.min = out.max = p;
            first = false;
        } else {
            out.min.x = std::min(out.min.x, p.x);
            out.min.y = std::min(out.min.y, p.y);
            out.min.z = std::min(out.min.z, p.z);
            out.max.x = std::max(out.max.x, p.x);
            out.max.y = std::max(out.max.y, p.y);
            out.max.z = std::max(out.max.z, p.z);
        }
    }
    return first ? Bounds{} : out;
}

Bounds ViewportWidget::Private::computeSceneBounds(bool visibleOnly) const
{
    if (!doc) {
        return Bounds{};
    }
    Bounds acc;
    bool first = true;
    const QList<LayerId> ids = doc->layerIds();
    for (LayerId id : ids) {
        const Layer* l = doc->layer(id);
        if (!l) {
            continue;
        }
        if (visibleOnly && !l->visible) {
            continue;
        }
        const Bounds b = layerDisplayBounds(*l);
        if (!b.isValid()) {
            continue;
        }
        if (first) {
            acc = b;
            first = false;
        } else {
            acc.min.x = std::min(acc.min.x, b.min.x);
            acc.min.y = std::min(acc.min.y, b.min.y);
            acc.min.z = std::min(acc.min.z, b.min.z);
            acc.max.x = std::max(acc.max.x, b.max.x);
            acc.max.y = std::max(acc.max.y, b.max.y);
            acc.max.z = std::max(acc.max.z, b.max.z);
        }
    }
    if (!first) {
        acc.valid = true;
    }
    return acc;
}

void ViewportWidget::Private::updateSceneStats()
{
    const Bounds b = computeSceneBounds(false);
    if (b.isValid()) {
        const double diag = b.diagonal();
        sceneRadius = std::max(diag * 0.5, 1e-3);
    } else {
        sceneRadius = 1.0;
    }
}

double ViewportWidget::Private::currentAspect() const
{
    if (native && native->height() > 0 && native->width() > 0) {
        return static_cast<double>(native->width()) / static_cast<double>(native->height());
    }
    return 1.0;
}

void ViewportWidget::Private::updateClipping()
{
    if (!camera) {
        return;
    }
    const double r = std::max(sceneRadius, 1e-3);
    const double dist = std::max(distance, 1e-6);
    double nearZ = dist - r * 1.5;
    if (nearZ <= 1e-6 * r || nearZ > dist * 0.95) {
        nearZ = std::max(dist * 0.001, 1e-5 * r);
    }
    if (ortho) {
        nearZ = std::max(1e-5 * r, std::min(dist, r * 0.01));
        if (dist - r * 1.5 > nearZ && dist - r * 1.5 < dist) {
            nearZ = dist - r * 1.5;
        }
    }
    double farZ = dist + r * 4.0 + 1e-2 * r;
    if (!(farZ > nearZ * 1.0001)) {
        farZ = nearZ * 100.0 + 1.0;
    }
    camera->SetClippingRange(nearZ, farZ);
}

void ViewportWidget::Private::updateCamera()
{
    if (!camera) {
        return;
    }
    Vec3d dir = vnorm(viewDir);
    Vec3d up = viewUp;
    double d = vdot(up, dir);
    Vec3d upProj = vsub(up, vmul(dir, d));
    if (vlen(upProj) < 1e-6) {
        const Vec3d fallback = std::abs(dir.z) > 0.9 ? Vec3d{0.0, 1.0, 0.0} : Vec3d{0.0, 0.0, 1.0};
        upProj = vsub(fallback, vmul(dir, vdot(fallback, dir)));
        if (vlen(upProj) < 1e-6) {
            upProj = {1.0, 0.0, 0.0};
        }
    }
    viewDir = dir;
    viewUp = vnorm(upProj);
    const Vec3d pos = vadd(focal, vmul(viewDir, distance));
    camera->SetFocalPoint(focal.x, focal.y, focal.z);
    camera->SetPosition(pos.x, pos.y, pos.z);
    camera->SetViewUp(viewUp.x, viewUp.y, viewUp.z);
    camera->SetParallelProjection(ortho ? 1 : 0);
    camera->SetParallelScale(std::max(parallelScale, 1e-9));
    updateClipping();
    updateCompass();
}

Projection ViewportWidget::Private::makeProjection() const
{
    Projection p;
    if (!renderWindow || !renderer) {
        return p;
    }
    int pw = 0, ph = 0;
    if (const int* sz = renderWindow->GetSize()) {
        pw = sz[0];
        ph = sz[1];
    }
    int lw = native ? native->width() : 0;
    int lh = native ? native->height() : 0;
    if (lw <= 0) {
        lw = std::max(1, q->width());
    }
    if (lh <= 0) {
        lh = std::max(1, q->height());
    }
    if (pw <= 0 || ph <= 0) {
        const double dpr = native ? native->devicePixelRatioF() : 1.0;
        pw = std::max(1, static_cast<int>(std::lround(lw * dpr)));
        ph = std::max(1, static_cast<int>(std::lround(lh * dpr)));
    }
    vtkCamera* cam = renderer->GetActiveCamera();
    if (!cam) {
        return p;
    }
    const double aspect = static_cast<double>(pw) / static_cast<double>(ph);
    vtkMatrix4x4* vm = cam->GetCompositeProjectionTransformMatrix(aspect, -1.0, 1.0);
    if (!vm) {
        return p;
    }
    Mat4d m;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            m(r, c) = vm->Element[r][c];
        }
    }
    bool invOk = false;
    const Mat4d inv = m.inverse(&invOk);
    if (!invOk) {
        return p;
    }
    p.valid = true;
    p.m = m;
    p.inv = inv;
    p.width = lw;
    p.height = lh;
    p.pw = pw;
    p.ph = ph;
    p.dprX = static_cast<double>(pw) / static_cast<double>(lw);
    p.dprY = static_cast<double>(ph) / static_cast<double>(lh);
    return p;
}

void ViewportWidget::Private::fitBounds(const Bounds& bounds)
{
    if (!bounds.isValid()) {
        return;
    }
    const double diag = bounds.diagonal();
    const double radius = std::max(diag * 0.5, 1e-4);
    focal = bounds.center();
    const double aspect = std::max(0.01, currentAspect());
    const double vHalf = degToRad(15.0); // 30 degree vertical view angle
    const double margin = 1.18;
    if (ortho) {
        parallelScale = radius * margin / std::min(1.0, aspect);
        distance = std::max(radius * 4.0, 1e-3);
    } else {
        double minHalf = vHalf;
        if (aspect < 1.0) {
            minHalf = std::atan(std::tan(vHalf) * aspect);
        }
        distance = radius * margin / std::max(1e-4, std::sin(minHalf));
        parallelScale = distance * std::tan(vHalf);
    }
    distance = std::max(distance, 1e-6);
    updateCamera();
    emit q->cameraChanged();
    renderNow();
}

void ViewportWidget::Private::orbitCamera(double dx, double dy)
{
    const double sens = 0.006;
    Vec3d dir = vnorm(viewDir);
    Vec3d up = vnorm(viewUp);
    const Vec3d forward = vmul(dir, -1.0);
    Vec3d right = vcross(forward, up);
    if (vlen(right) < 1e-9) {
        right = {1.0, 0.0, 0.0};
    } else {
        right = vnorm(right);
    }
    const double yaw = -dx * sens;
    if (std::abs(dir.z) < 0.9995) {
        const Vec3d worldUp{0.0, 0.0, 1.0};
        dir = rotateAroundAxis(dir, worldUp, yaw);
        up = rotateAroundAxis(up, worldUp, yaw);
    } else {
        // Near top/bottom view: rotate the view around the view axis (screen-space spin).
        up = rotateAroundAxis(up, dir, -yaw);
    }
    const double pitch = -dy * sens;
    dir = rotateAroundAxis(dir, right, pitch);
    up = rotateAroundAxis(up, right, pitch);

    // Clamp elevation to avoid flipping over the poles.
    const double el = std::asin(std::clamp(dir.z, -1.0, 1.0));
    const double maxEl = degToRad(89.2);
    if (el > maxEl || el < -maxEl) {
        const double az = std::atan2(dir.y, dir.x);
        const double cl = std::clamp(el, -maxEl, maxEl);
        const Vec3d oldDir = dir;
        dir = {std::cos(cl) * std::cos(az), std::cos(cl) * std::sin(az), std::sin(cl)};
        const Vec3d axis = vcross(oldDir, dir);
        const double s = vlen(axis);
        if (s > 1e-9) {
            const double ang = std::atan2(s, vdot(oldDir, dir));
            up = rotateAroundAxis(up, vmul(axis, 1.0 / s), ang);
        }
    }
    double upDot = vdot(up, dir);
    up = vsub(up, vmul(dir, upDot));
    if (vlen(up) < 1e-6) {
        const Vec3d fb = std::abs(dir.z) > 0.9 ? Vec3d{0.0, 1.0, 0.0} : Vec3d{0.0, 0.0, 1.0};
        up = vsub(fb, vmul(dir, vdot(fb, dir)));
    }
    viewDir = vnorm(dir);
    viewUp = vnorm(up);
    currentPreset = -1;
    updatePresetCombo();
}

void ViewportWidget::Private::panCamera(double dx, double dy)
{
    const double h = static_cast<double>(std::max(1, native ? native->height() : 1));
    const double wpp = ortho ? (2.0 * parallelScale / h)
                             : (2.0 * distance * std::tan(degToRad(15.0)) / h);
    const Vec3d dir = vnorm(viewDir);
    const Vec3d forward = vmul(dir, -1.0);
    Vec3d right = vcross(forward, viewUp);
    if (vlen(right) < 1e-9) {
        right = {1.0, 0.0, 0.0};
    } else {
        right = vnorm(right);
    }
    const Vec3d camUp = vnorm(vcross(right, forward));
    focal = vadd(focal, vadd(vmul(right, -dx * wpp), vmul(camUp, dy * wpp)));
}

void ViewportWidget::Private::zoomCamera(const QPointF& pos, double wheelDelta)
{
    if (std::abs(wheelDelta) < 1e-6) {
        return;
    }
    double factor = std::pow(0.85, wheelDelta / 120.0);
    factor = std::clamp(factor, 0.02, 50.0);

    Vec3d anchor = focal;
    const Projection proj = makeProjection();
    if (proj.valid) {
        const double lw = std::max(1.0, static_cast<double>(native ? native->width() : q->width()));
        const double lh = std::max(1.0, static_cast<double>(native ? native->height() : q->height()));
        const double nx = 2.0 * pos.x() / lw - 1.0;
        const double ny = 1.0 - 2.0 * pos.y() / lh;
        Vec3d nearP, farP;
        if (proj.unprojectNdc(nx, ny, -1.0, nearP) && proj.unprojectNdc(nx, ny, 1.0, farP)) {
            const Vec3d dir = vnorm(viewDir);
            const Vec3d ray = vsub(farP, nearP);
            const double denom = vdot(ray, dir);
            if (std::abs(denom) > 1e-12) {
                const double t = vdot(vsub(focal, nearP), dir) / denom;
                const Vec3d hit = vadd(nearP, vmul(ray, t));
                if (vfinite(hit)) {
                    anchor = hit;
                }
            }
        }
    }

    if (ortho) {
        const double minScale = std::max(sceneRadius * 1e-5, 1e-7);
        const double maxScale = std::max(sceneRadius * 1e5, 1e6);
        const double newScale = std::clamp(parallelScale * factor, minScale, maxScale);
        const double ratio = newScale / std::max(parallelScale, 1e-15);
        focal = vadd(anchor, vmul(vsub(focal, anchor), ratio));
        parallelScale = newScale;
    } else {
        const double minDist = std::max(sceneRadius * 1e-4, 1e-6);
        const double maxDist = std::max(sceneRadius * 1e5, 1e6);
        const double newDist = std::clamp(distance * factor, minDist, maxDist);
        const double ratio = newDist / std::max(distance, 1e-15);
        focal = vadd(anchor, vmul(vsub(focal, anchor), ratio));
        distance = newDist;
    }
    updateCamera();
    emit q->cameraChanged();
    renderNow();
}

void ViewportWidget::Private::setViewPresetInternal(ViewPreset preset)
{
    Vec3d dir;
    Vec3d up;
    switch (preset) {
    case ViewPreset::Top:
        dir = {0.0, 0.0, 1.0};
        up = {0.0, 1.0, 0.0};
        break;
    case ViewPreset::Bottom:
        dir = {0.0, 0.0, -1.0};
        up = {0.0, 1.0, 0.0};
        break;
    case ViewPreset::Front:
        dir = {0.0, -1.0, 0.0};
        up = {0.0, 0.0, 1.0};
        break;
    case ViewPreset::Back:
        dir = {0.0, 1.0, 0.0};
        up = {0.0, 0.0, 1.0};
        break;
    case ViewPreset::Left:
        dir = {-1.0, 0.0, 0.0};
        up = {0.0, 0.0, 1.0};
        break;
    case ViewPreset::Right:
        dir = {1.0, 0.0, 0.0};
        up = {0.0, 0.0, 1.0};
        break;
    case ViewPreset::Iso:
    default:
        dir = vnorm({1.0, -1.0, 1.0});
        up = {0.0, 0.0, 1.0};
        break;
    }
    viewDir = dir;
    viewUp = up;
    currentPreset = static_cast<int>(preset);
    updatePresetCombo();
    updateCamera();
    emit q->cameraChanged();
    renderNow();
}

void ViewportWidget::Private::setOrthoInternal(bool value)
{
    if (ortho == value) {
        if (orthoButton) {
            const QSignalBlocker b(orthoButton);
            orthoButton->setChecked(ortho);
            orthoButton->setText(ortho ? ViewportWidget::tr("正交") : ViewportWidget::tr("透视"));
        }
        return;
    }
    const double vHalf = degToRad(15.0);
    if (value) {
        parallelScale = distance * std::tan(vHalf);
    } else {
        distance = std::max(parallelScale / std::tan(vHalf), 1e-6);
    }
    ortho = value;
    updateCamera();
    if (orthoButton) {
        const QSignalBlocker b(orthoButton);
        orthoButton->setChecked(ortho);
        orthoButton->setText(ortho ? ViewportWidget::tr("正交") : ViewportWidget::tr("透视"));
    }
    emit q->cameraChanged();
    renderNow();
}

void ViewportWidget::Private::cyclePreset()
{
    static const ViewPreset order[7] = {ViewPreset::Iso, ViewPreset::Top, ViewPreset::Front,
                                        ViewPreset::Right, ViewPreset::Back, ViewPreset::Left,
                                        ViewPreset::Bottom};
    int idx = 0;
    for (int i = 0; i < 7; ++i) {
        if (static_cast<int>(order[i]) == currentPreset) {
            idx = i;
            break;
        }
    }
    setViewPresetInternal(order[(idx + 1) % 7]);
}

// ---------------------------------------------------------------------------
// Rendering / capture
// ---------------------------------------------------------------------------

void ViewportWidget::Private::renderNow()
{
    if (!renderWindow || shutdownDone) {
        return;
    }
    if (!glInitialized) {
        pendingRender = true;
        if (native) {
            native->update();
        }
        return;
    }
    if (rendering) {
        return;
    }
    rendering = true;
    renderWindow->Render();
    rendering = false;
    frameRendered = true;
    if (native) {
        native->update();
    }
}

QImage ViewportWidget::Private::captureImage(const QSize& size)
{
    if (!native || !glInitialized) {
        return QImage();
    }
    renderNow();
    QImage img = native->grabFramebuffer();
    if (img.isNull() || img.width() <= 0 || img.height() <= 0) {
        img = q->grab().toImage();
    }
    if (img.isNull()) {
        return QImage();
    }
    if (size.isValid() && size.width() > 0 && size.height() > 0 && img.size() != size) {
        img = img.scaled(size, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
    }
    return img;
}

// ---------------------------------------------------------------------------
// Tool / crop box
// ---------------------------------------------------------------------------

void ViewportWidget::Private::showBoxWidget(bool show)
{
    if (!boxWidget || !boxRep) {
        cropVisible = false;
        return;
    }
    if (show) {
        if (!cropBounds.isValid()) {
            cropVisible = false;
            return;
        }
        placeBoxWidget(cropBounds);
        if (!boxWidget->GetEnabled()) {
            if (renderer) {
                boxWidget->SetCurrentRenderer(renderer);
            }
            boxWidget->On();
        }
        cropVisible = true;
    } else {
        if (boxWidget->GetEnabled()) {
            boxWidget->Off();
        }
        cropVisible = false;
    }
    updateCropPanelVisibility();
    renderNow();
}

void ViewportWidget::Private::placeBoxWidget(const Bounds& b)
{
    if (!boxRep || !validBounds(b)) {
        return;
    }
    double bounds[6] = {b.min.x, b.max.x, b.min.y, b.max.y, b.min.z, b.max.z};
    boxRep->PlaceWidget(bounds);
    boxRep->Modified();
}

void ViewportWidget::Private::initCropBoundsFromActive(bool expandForDisplay)
{
    Q_UNUSED(expandForDisplay);
    cropBounds = Bounds{};
    if (!doc) {
        return;
    }
    const Layer* layer = doc->layer(doc->activeLayerId());
    if (!layer || !layer->data || layer->data->empty()) {
        return;
    }
    Bounds b = layer->data->bounds();
    b = ensureBoundsValidity(b);
    if (!b.isValid()) {
        return;
    }
    cropBounds = b;
}

void ViewportWidget::Private::boxCallback(vtkObject* caller, unsigned long event, void* clientData,
                                          void* callData)
{
    Q_UNUSED(caller);
    Q_UNUSED(callData);
    auto* self = static_cast<Private*>(clientData);
    if (self) {
        self->boxInteraction(event);
    }
}

void ViewportWidget::Private::boxInteraction(unsigned long event)
{
    Q_UNUSED(event);
    if (!boxRep || !doc || !cropVisible) {
        return;
    }
    double* b = boxRep->GetBounds();
    if (!b) {
        return;
    }
    Bounds nb;
    nb.valid = true;
    nb.min = {b[0], b[2], b[4]};
    nb.max = {b[1], b[3], b[5]};
    if (!validBounds(nb)) {
        return;
    }
    cropBounds = nb;
    cropUserSet = true;
    updateCropPanel();
    const auto counts = cropCounts(cropBounds);
    emit q->cropRegionChanged(cropBounds, counts.first, counts.second);
    renderNow();
}

std::pair<qint64, qint64> ViewportWidget::Private::cropCounts(const Bounds& box) const
{
    if (!doc || !validBounds(box)) {
        return {0, 0};
    }
    const Layer* layer = doc->layer(doc->activeLayerId());
    if (!layer || !layer->data) {
        return {0, 0};
    }
    const PointCloudData& data = *layer->data;
    const size_t n = data.size();
    const Vec3d origin = data.origin();
    const std::vector<Vec3f>& pts = data.points();
    qint64 inside = 0;
    for (size_t i = 0; i < n; ++i) {
        const Vec3d p{origin.x + pts[i].x, origin.y + pts[i].y, origin.z + pts[i].z};
        if (box.contains(p)) {
            ++inside;
        }
    }
    return {inside, static_cast<qint64>(n)};
}

void ViewportWidget::Private::setToolInternal(Tool t, bool emitSignal)
{
    if (tool != t) {
        const Tool old = tool;
        tool = t;
        cancelSelectionDrag();
        if (old == Tool::CropBox && t != Tool::CropBox) {
            cropForwarding = false;
            if (cropVisible || (boxWidget && boxWidget->GetEnabled())) {
                showBoxWidget(false);
            }
        }
        if (t == Tool::CropBox) {
            if (!cropUserSet || !cropBounds.isValid()) {
                initCropBoundsFromActive(false);
                cropUserSet = false;
            }
            if (cropBounds.isValid()) {
                showBoxWidget(true);
                updateCropPanel();
                const auto counts = cropCounts(cropBounds);
                emit q->cropRegionChanged(cropBounds, counts.first, counts.second);
            } else {
                showBoxWidget(false);
            }
        }
        updateCursorForTool();
        updateOverlays();
        if (emitSignal) {
            emit q->toolChanged(tool);
        }
    } else if (emitSignal) {
        // Keep signals consistent if requested explicitly.
        updateOverlays();
    }
}

void ViewportWidget::Private::updateCursorForTool()
{
    if (!native) {
        return;
    }
    switch (tool) {
    case Tool::Pick:
    case Tool::RectSelect:
    case Tool::LassoSelect:
        native->setCursor(Qt::CrossCursor);
        break;
    case Tool::CropBox:
        native->setCursor(Qt::ArrowCursor);
        break;
    case Tool::Browse:
    default:
        native->setCursor(Qt::ArrowCursor);
        break;
    }
}

void ViewportWidget::Private::setCropBoxInternal(const Bounds& box, bool fromUser)
{
    const Bounds b = ensureBoundsValidity(box);
    if (!b.isValid()) {
        return;
    }
    cropBounds = b;
    if (fromUser) {
        cropUserSet = true;
    }
    // setCropBox shows the box.
    if (boxWidget && boxRep) {
        if (boxWidget->GetEnabled()) {
            placeBoxWidget(cropBounds);
        } else {
            placeBoxWidget(cropBounds);
            if (renderer) {
                boxWidget->SetCurrentRenderer(renderer);
            }
            boxWidget->On();
        }
        cropVisible = true;
    }
    updateCropPanel();
    updateCropPanelVisibility();
    const auto counts = cropCounts(cropBounds);
    emit q->cropRegionChanged(cropBounds, counts.first, counts.second);
    renderNow();
}

void ViewportWidget::Private::cancelCropBoxInternal()
{
    cropForwarding = false;
    if (boxWidget && boxWidget->GetEnabled()) {
        boxWidget->Off();
    }
    cropVisible = false;
    updateCropPanelVisibility();
    renderNow();
}

void ViewportWidget::Private::onCropSpinChanged()
{
    if (updatingCropUi) {
        return;
    }
    Bounds b;
    b.valid = true;
    b.min = {spinMin[0] ? spinMin[0]->value() : 0.0, spinMin[1] ? spinMin[1]->value() : 0.0,
             spinMin[2] ? spinMin[2]->value() : 0.0};
    b.max = {spinMax[0] ? spinMax[0]->value() : 0.0, spinMax[1] ? spinMax[1]->value() : 0.0,
             spinMax[2] ? spinMax[2]->value() : 0.0};
    if (!validBounds(b)) {
        return;
    }
    cropUserSet = true;
    cropBounds = b;
    if (boxWidget && boxRep) {
        placeBoxWidget(cropBounds);
        if (!boxWidget->GetEnabled() && cropVisible) {
            if (renderer) {
                boxWidget->SetCurrentRenderer(renderer);
            }
            boxWidget->On();
        }
    }
    const auto counts = cropCounts(cropBounds);
    emit q->cropRegionChanged(cropBounds, counts.first, counts.second);
    renderNow();
}

bool ViewportWidget::Private::applyCropInternal(bool keepInside)
{
    if (!doc || !cropBounds.isValid()) {
        return false;
    }
    const LayerId active = doc->activeLayerId();
    if (active == kInvalidLayerId) {
        return false;
    }
    const LayerId created = doc->cropLayer(active, cropBounds, keepInside);
    if (created == kInvalidLayerId) {
        return false;
    }
    cancelCropBoxInternal();
    // Next time the crop tool is entered, start from the new active layer bounds.
    cropUserSet = false;
    if (tool == Tool::CropBox) {
        setToolInternal(Tool::Browse, true);
    }
    return true;
}

// ---------------------------------------------------------------------------
// Event handling
// ---------------------------------------------------------------------------

void ViewportWidget::Private::cancelSelectionDrag()
{
    if (mode == DragMode::Rect || mode == DragMode::Lasso || mode == DragMode::PickPress) {
        mode = DragMode::None;
        lassoPoints.clear();
        if (canvas) {
            canvas->update();
        }
    }
}

bool ViewportWidget::Private::handleEvent(QEvent* e)
{
    switch (e->type()) {
    case QEvent::MouseButtonPress:
        return handleMousePress(static_cast<QMouseEvent*>(e));
    case QEvent::MouseButtonRelease:
        return handleMouseRelease(static_cast<QMouseEvent*>(e));
    case QEvent::MouseMove:
        return handleMouseMove(static_cast<QMouseEvent*>(e));
    case QEvent::MouseButtonDblClick:
        return true;
    case QEvent::Wheel:
        return handleWheel(static_cast<QWheelEvent*>(e));
    case QEvent::KeyPress:
        return handleKeyPress(static_cast<QKeyEvent*>(e));
    case QEvent::Leave:
        handleLeave();
        return true;
    case QEvent::Enter:
        return false;
    default:
        return false;
    }
}

bool ViewportWidget::Private::handleMousePress(QMouseEvent* e)
{
    if (!native) {
        return false;
    }
    const QPointF pos = e->position();
    native->setFocus(Qt::MouseFocusReason);
    const Qt::MouseButton b = e->button();

    if (b == Qt::RightButton) {
        cancelSelectionDrag();
        mode = DragMode::Orbit;
        orbitButton = Qt::RightButton;
        lastMousePos = pos;
        pressPos = pos;
        dragMoved = false;
        native->setCursor(Qt::ClosedHandCursor);
        return true;
    }
    if (b == Qt::MiddleButton) {
        cancelSelectionDrag();
        mode = DragMode::Pan;
        orbitButton = Qt::NoButton;
        lastMousePos = pos;
        pressPos = pos;
        dragMoved = false;
        native->setCursor(Qt::ClosedHandCursor);
        return true;
    }
    if (b == Qt::LeftButton) {
        if (tool == Tool::CropBox) {
            if (cropVisible && boxWidget && boxWidget->GetEnabled()) {
                cropForwarding = true;
                return false; // let QVTK deliver the left-drag to the box widget
            }
            return true;
        }
        pressPos = pos;
        lastMousePos = pos;
        dragMoved = false;
        if (tool == Tool::Browse) {
            mode = DragMode::Orbit;
            orbitButton = Qt::LeftButton;
            native->setCursor(Qt::ClosedHandCursor);
        } else if (tool == Tool::Pick) {
            mode = DragMode::PickPress;
        } else if (tool == Tool::RectSelect) {
            mode = DragMode::Rect;
            lassoPoints.clear();
            if (canvas) {
                canvas->update();
            }
        } else if (tool == Tool::LassoSelect) {
            mode = DragMode::Lasso;
            lassoPoints.clear();
            lassoPoints.append(pos);
            if (canvas) {
                canvas->update();
            }
        }
        return true;
    }
    return false;
}

bool ViewportWidget::Private::handleMouseMove(QMouseEvent* e)
{
    const QPointF pos = e->position();
    if (cropForwarding) {
        return false; // forward to VTK box widget
    }
    if (mode == DragMode::Orbit || mode == DragMode::Pan) {
        const double dx = pos.x() - lastMousePos.x();
        const double dy = pos.y() - lastMousePos.y();
        if (std::abs(dx) > 1e-9 || std::abs(dy) > 1e-9) {
            if (mode == DragMode::Orbit) {
                orbitCamera(dx, dy);
            } else {
                panCamera(dx, dy);
            }
            lastMousePos = pos;
            dragMoved = true;
            updateCamera();
            emit q->cameraChanged();
            renderNow();
        }
        return true;
    }
    if (mode == DragMode::Rect) {
        lastMousePos = pos;
        dragMoved = true;
        if (canvas) {
            canvas->update();
        }
        return true;
    }
    if (mode == DragMode::Lasso) {
        lastMousePos = pos;
        dragMoved = true;
        if (lassoPoints.isEmpty() || QLineF(lassoPoints.last(), pos).length() > 2.0) {
            lassoPoints.append(pos);
        }
        if (canvas) {
            canvas->update();
        }
        return true;
    }
    if (mode == DragMode::PickPress) {
        lastMousePos = pos;
        return true;
    }
    handleHoverMove(pos);
    return true;
}

bool ViewportWidget::Private::handleMouseRelease(QMouseEvent* e)
{
    const QPointF pos = e->position();
    const Qt::MouseButton b = e->button();
    const Qt::KeyboardModifiers mods = e->modifiers();

    if (b == Qt::RightButton || b == Qt::MiddleButton) {
        if ((mode == DragMode::Orbit && b == Qt::RightButton && orbitButton == Qt::RightButton) ||
            (mode == DragMode::Pan && b == Qt::MiddleButton)) {
            mode = DragMode::None;
            orbitButton = Qt::NoButton;
            dragMoved = false;
            updateCursorForTool();
        }
        return true;
    }
    if (b == Qt::LeftButton) {
        if (cropForwarding) {
            cropForwarding = false;
            return false; // forward release to VTK box widget
        }
        if (tool == Tool::CropBox) {
            return true;
        }
        if (mode == DragMode::Orbit && orbitButton == Qt::LeftButton) {
            mode = DragMode::None;
            orbitButton = Qt::NoButton;
            dragMoved = false;
            updateCursorForTool();
            return true;
        }
        if (mode == DragMode::PickPress) {
            mode = DragMode::None;
            performPick(pos, mods);
            updateCursorForTool();
            return true;
        }
        if (mode == DragMode::Rect) {
            const QRectF rect = QRectF(pressPos, pos).normalized();
            mode = DragMode::None;
            lassoPoints.clear();
            if (canvas) {
                canvas->update();
            }
            performRectSelection(rect, mods);
            updateCursorForTool();
            return true;
        }
        if (mode == DragMode::Lasso) {
            if (lassoPoints.isEmpty() || QLineF(lassoPoints.last(), pos).length() > 0.5) {
                lassoPoints.append(pos);
            }
            QPolygonF poly;
            poly.reserve(lassoPoints.size());
            for (const QPointF& p : lassoPoints) {
                poly.append(p);
            }
            mode = DragMode::None;
            lassoPoints.clear();
            if (canvas) {
                canvas->update();
            }
            performLassoSelection(poly, mods);
            updateCursorForTool();
            return true;
        }
        return true;
    }
    return false;
}

bool ViewportWidget::Private::handleWheel(QWheelEvent* e)
{
    const double delta = static_cast<double>(e->angleDelta().y());
    if (std::abs(delta) > 1e-9) {
        zoomCamera(e->position(), delta);
    }
    return true;
}

bool ViewportWidget::Private::handleKeyPress(QKeyEvent* e)
{
    if (e->key() == Qt::Key_Escape) {
        if (mode == DragMode::Rect || mode == DragMode::Lasso || mode == DragMode::PickPress) {
            cancelSelectionDrag();
            updateCursorForTool();
            return true;
        }
        if (!doc) {
            return true;
        }
        if (tool != Tool::CropBox && (mode == DragMode::None || mode == DragMode::Orbit ||
                                      mode == DragMode::Pan)) {
            const LayerId active = doc->activeLayerId();
            if (active != kInvalidLayerId) {
                doc->clearSelection(active);
            }
        }
        return true;
    }
    return false;
}

void ViewportWidget::Private::handleLeave()
{
    if (hoverTimer) {
        hoverTimer->stop();
    }
    hoverTimerActive = false;
    if (hoverValid) {
        clearHover(true);
        updateOverlays();
    }
}

// ---------------------------------------------------------------------------
// Hover / pick / selection
// ---------------------------------------------------------------------------

size_t ViewportWidget::Private::activeVisibleCount() const
{
    if (!doc) {
        return 0;
    }
    const LayerId active = doc->activeLayerId();
    auto it = layers.find(active);
    if (it == layers.end() || !it->second) {
        return 0;
    }
    return it->second->visibleIndices.size();
}

PickResult ViewportWidget::Private::pickAt(const QPointF& pos, double radiusLogical) const
{
    PickResult result;
    if (!doc) {
        return result;
    }
    const LayerId active = doc->activeLayerId();
    const Layer* layer = doc->layer(active);
    if (!layer || !layer->data || layer->data->empty()) {
        return result;
    }
    auto it = layers.find(active);
    if (it == layers.end() || !it->second) {
        return result;
    }
    const LayerRender* rl = it->second.get();
    if (rl->visibleIndices.empty()) {
        return result;
    }
    const Projection proj = makeProjection();
    if (!proj.valid) {
        return result;
    }
    const DisplayXform xf = makeDisplayXform(*layer);
    const std::vector<Vec3f>& pts = layer->data->points();
    const double r2 = radiusLogical * radiusLogical;
    double bestD2 = r2 + 1e-9;
    double bestDepth = 2.0;
    bool found = false;
    size_t bestOrig = 0;
    const double px = pos.x();
    const double py = pos.y();

    for (size_t k = 0; k < rl->visibleIndices.size(); ++k) {
        const size_t orig = rl->visibleIndices[k];
        const Vec3d w = xf.mapLocal(pts[orig]);
        double lx = 0.0, ly = 0.0, depth = 0.0;
        if (!proj.project(w, lx, ly, depth)) {
            continue;
        }
        const double dx = lx - px;
        const double dy = ly - py;
        const double d2 = dx * dx + dy * dy;
        if (d2 > r2 + 1e-9) {
            continue;
        }
        if (!found || d2 < bestD2 - 1e-9 || (std::abs(d2 - bestD2) <= 1e-9 && depth < bestDepth)) {
            found = true;
            bestD2 = d2;
            bestDepth = depth;
            bestOrig = orig;
            result.lx = lx;
            result.ly = ly;
            result.depth01 = depth;
        }
    }
    if (!found) {
        return result;
    }
    const Vec3f& lp = pts[bestOrig];
    result.found = true;
    result.layerId = active;
    result.pointIndex = static_cast<qint64>(bestOrig);
    // Displayed world position (preview transform applied) so hover/pick matches what is seen.
    result.world = xf.mapLocal(lp);
    return result;
}

void ViewportWidget::Private::handleHoverMove(const QPointF& pos)
{
    lastHoverPos = pos;
    if (activeVisibleCount() > 300000) {
        if (!hoverTimerActive) {
            hoverTimerActive = true;
            if (hoverTimer) {
                hoverTimer->start();
            }
        }
    } else {
        if (hoverTimer) {
            hoverTimer->stop();
        }
        hoverTimerActive = false;
        computeHoverNow();
    }
}

void ViewportWidget::Private::emitHover(const PickResult& res)
{
    if (res.found) {
        hoverValid = true;
        hoverWorld = res.world;
        hoverLayerId = res.layerId;
        hoverPointIndex = res.pointIndex;
        emit q->cursorWorldPositionChanged(true, res.world.x, res.world.y, res.world.z, res.layerId,
                                           res.pointIndex);
        updateCursorLabel(res);
    } else {
        hoverValid = false;
        hoverWorld = {};
        hoverLayerId = kInvalidLayerId;
        hoverPointIndex = -1;
        emit q->cursorWorldPositionChanged(false, 0.0, 0.0, 0.0, kInvalidLayerId, -1);
        updateCursorLabel(res);
    }
}

void ViewportWidget::Private::computeHoverNow()
{
    const PickResult res = pickAt(lastHoverPos, 6.0);
    emitHover(res);
    repositionOverlays();
}

void ViewportWidget::Private::clearHover(bool emitSignal)
{
    if (hoverTimer) {
        hoverTimer->stop();
    }
    hoverTimerActive = false;
    const bool wasValid = hoverValid;
    hoverValid = false;
    hoverWorld = {};
    hoverLayerId = kInvalidLayerId;
    hoverPointIndex = -1;
    if (cursorLabel) {
        cursorLabel->clear();
        cursorLabel->hide();
    }
    if (emitSignal && wasValid) {
        emit q->cursorWorldPositionChanged(false, 0.0, 0.0, 0.0, kInvalidLayerId, -1);
    }
}

void ViewportWidget::Private::updateCursorLabel(const PickResult& res)
{
    if (!cursorLabel) {
        return;
    }
    if (!res.found) {
        cursorLabel->clear();
        cursorLabel->hide();
        return;
    }
    QString layerName;
    if (doc) {
        if (const Layer* l = doc->layer(res.layerId)) {
            layerName = l->name;
        }
    }
    if (layerName.size() > 20) {
        layerName = layerName.left(19) + QStringLiteral("…");
    }
    const QString text = QStringLiteral("X %1  Y %2  Z %3\n图层: %4 · 点 #%5")
                             .arg(QString::number(res.world.x, 'f', 4),
                                  QString::number(res.world.y, 'f', 4),
                                  QString::number(res.world.z, 'f', 4), layerName)
                             .arg(res.pointIndex);
    cursorLabel->setText(text);
    cursorLabel->adjustSize();
    cursorLabel->show();
}

void ViewportWidget::Private::applySelectionMask(LayerId id, const std::vector<quint8>& candidateMask,
                                                 Qt::KeyboardModifiers mods)
{
    if (!doc) {
        return;
    }
    const Layer* layer = doc->layer(id);
    if (!layer) {
        return;
    }
    const bool subtract = (mods & Qt::ControlModifier) != 0;
    const bool add = !subtract && ((mods & Qt::ShiftModifier) != 0);
    const size_t n = candidateMask.size();
    if (n == 0) {
        return;
    }
    if (subtract || add) {
        std::vector<quint8> out(n, 0);
        if (layer->selected.size() == n) {
            out = layer->selected;
        }
        if (subtract) {
            for (size_t i = 0; i < n; ++i) {
                if (candidateMask[i] != 0) {
                    out[i] = 0;
                }
            }
        } else {
            for (size_t i = 0; i < n; ++i) {
                if (candidateMask[i] != 0) {
                    out[i] = 1;
                }
            }
        }
        doc->setSelection(id, std::move(out));
    } else {
        doc->setSelection(id, candidateMask);
    }
}

void ViewportWidget::Private::performPick(const QPointF& pos, Qt::KeyboardModifiers mods)
{
    if (!doc) {
        return;
    }
    const LayerId active = doc->activeLayerId();
    const Layer* layer = doc->layer(active);
    if (!layer) {
        return;
    }
    const size_t n = layer->pointCount();
    const PickResult res = pickAt(pos, 6.0);
    if (res.found) {
        std::vector<quint8> mask(n, 0);
        if (res.pointIndex >= 0 && static_cast<size_t>(res.pointIndex) < n) {
            mask[static_cast<size_t>(res.pointIndex)] = 1;
        }
        applySelectionMask(active, mask, mods);
        emitHover(res);
    } else {
        if ((mods & (Qt::ShiftModifier | Qt::ControlModifier)) == 0 && n > 0) {
            std::vector<quint8> zero(n, 0);
            doc->setSelection(active, std::move(zero));
        }
        PickResult none;
        emitHover(none);
    }
    repositionOverlays();
}

ZBuffer ViewportWidget::Private::readZBuffer()
{
    ZBuffer zb;
    if (!glInitialized || !renderWindow) {
        return zb;
    }
    int w = 0, h = 0;
    if (const int* sz = renderWindow->GetSize()) {
        w = sz[0];
        h = sz[1];
    }
    if (w <= 0 || h <= 0 || w > 20000 || h > 20000) {
        return zb;
    }
    const size_t count = static_cast<size_t>(w) * static_cast<size_t>(h);
    zb.w = w;
    zb.h = h;
    zb.z.resize(count);
    const int ok = renderWindow->GetZbufferData(0, 0, w - 1, h - 1, zb.z.data());
    if (ok == 0) {
        zb.z.clear();
        return zb;
    }
    bool hasGeometry = false;
    for (size_t i = 0; i < count; ++i) {
        const float v = zb.z[i];
        if (std::isfinite(v) && v < 0.99999f) {
            hasGeometry = true;
            break;
        }
    }
    if (!hasGeometry) {
        zb.z.clear();
        return zb;
    }
    zb.valid = true;
    return zb;
}

std::vector<quint8> ViewportWidget::Private::selectByRegion(const QRectF& rectLogical,
                                                           const QPolygonF& polyLogical, bool usePolygon,
                                                           bool& usedOcclusion)
{
    usedOcclusion = false;
    if (!doc) {
        return {};
    }
    const LayerId active = doc->activeLayerId();
    const Layer* layer = doc->layer(active);
    if (!layer || !layer->data || layer->data->empty()) {
        return {};
    }
    auto it = layers.find(active);
    if (it == layers.end() || !it->second) {
        return {};
    }
    const LayerRender* rl = it->second.get();
    const size_t n = layer->pointCount();
    std::vector<quint8> mask(n, 0);
    if (rl->visibleIndices.empty()) {
        return mask;
    }
    const Projection proj = makeProjection();
    if (!proj.valid) {
        return mask;
    }

    const bool bigCloud = rl->visibleIndices.size() > 200000;
    if (bigCloud) {
        QApplication::setOverrideCursor(Qt::WaitCursor);
    }

    renderNow();
    bool useOcclusion = false;
    ZBuffer zb;
    if (!penetrate) {
        zb = readZBuffer();
        useOcclusion = zb.valid;
        if (!useOcclusion && !occlusionWarned) {
            occlusionWarned = true;
            pcv::platform::logWarning(QStringLiteral("render"),
                                      ViewportWidget::tr("深度缓冲不可用，遮挡选择已降级为穿透模式"));
        }
    }
    usedOcclusion = useOcclusion;

    const DisplayXform xf = makeDisplayXform(*layer);
    const std::vector<Vec3f>& pts = layer->data->points();
    const QRectF bbox = usePolygon ? polyLogical.boundingRect() : rectLogical;
    const double left = bbox.left();
    const double right = bbox.right();
    const double top = bbox.top();
    const double bottom = bbox.bottom();

    for (size_t k = 0; k < rl->visibleIndices.size(); ++k) {
        const size_t orig = rl->visibleIndices[k];
        const Vec3d w = xf.mapLocal(pts[orig]);
        double lx = 0.0, ly = 0.0, depth = 0.0;
        if (!proj.project(w, lx, ly, depth)) {
            continue;
        }
        if (lx < left || lx > right || ly < top || ly > bottom) {
            continue;
        }
        if (usePolygon && !pointInPolygon(lx, ly, polyLogical)) {
            continue;
        }
        if (useOcclusion && zb.occluded(lx, ly, depth, proj)) {
            continue;
        }
        mask[orig] = 1;
    }

    if (bigCloud) {
        QApplication::restoreOverrideCursor();
    }
    return mask;
}

void ViewportWidget::Private::performRectSelection(const QRectF& rectLogical,
                                                  Qt::KeyboardModifiers mods)
{
    if (!doc) {
        return;
    }
    const LayerId active = doc->activeLayerId();
    const Layer* layer = doc->layer(active);
    if (!layer) {
        return;
    }
    bool usedOcclusion = false;
    const std::vector<quint8> mask = selectByRegion(rectLogical, QPolygonF(), false, usedOcclusion);
    if (mask.empty()) {
        return;
    }
    applySelectionMask(active, mask, mods);
}

void ViewportWidget::Private::performLassoSelection(const QPolygonF& polyLogical,
                                                   Qt::KeyboardModifiers mods)
{
    if (!doc) {
        return;
    }
    const LayerId active = doc->activeLayerId();
    const Layer* layer = doc->layer(active);
    if (!layer) {
        return;
    }
    const QPolygonF poly = polyLogical;
    bool usedOcclusion = false;
    const std::vector<quint8> mask = selectByRegion(QRectF(), poly, true, usedOcclusion);
    if (mask.empty()) {
        return;
    }
    applySelectionMask(active, mask, mods);
}

} // namespace pcv::render

// ===========================================================================
// Public ViewportWidget API
// ===========================================================================

namespace pcv::render {

ViewportWidget::ViewportWidget(QWidget* parent)
    : QWidget(parent)
    , d(new Private(this))
{
    d->init();
}

ViewportWidget::~ViewportWidget()
{
    if (d) {
        d->shutdown();
    }
}

void ViewportWidget::setDocument(pcv::Document* document)
{
    if (d->doc.data() == document) {
        return;
    }
    d->disconnectDocument();
    d->clearScene();
    d->clearHover(true);
    d->cropBounds = Bounds{};
    d->cropVisible = false;
    d->cropUserSet = false;
    if (d->boxWidget && d->boxWidget->GetEnabled()) {
        d->boxWidget->Off();
    }

    if (!document) {
        d->updateSceneStats();
        d->updateOverlays();
        d->renderNow();
        return;
    }

    d->connectDocument(document);
    const QList<LayerId> ids = document->layerIds();
    for (LayerId id : ids) {
        const Layer* layer = document->layer(id);
        if (!layer) {
            continue;
        }
        d->ensureLayerRender(id, *layer);
        d->rebuildLayerGeometry(id, *layer);
    }
    d->updateSceneStats();
    if (!ids.isEmpty()) {
        const Bounds b = d->computeSceneBounds(false);
        if (b.isValid()) {
            d->fitBounds(b);
        }
    } else {
        d->updateCamera();
    }
    if (d->tool == Tool::CropBox) {
        if (!d->cropUserSet || !d->cropBounds.isValid()) {
            d->initCropBoundsFromActive(false);
        }
        if (d->cropBounds.isValid()) {
            d->showBoxWidget(true);
        }
    }
    d->updateOverlays();
    d->renderNow();
}

pcv::Document* ViewportWidget::document() const
{
    return d->doc.data();
}

void ViewportWidget::setTool(Tool tool)
{
    d->setToolInternal(tool, true);
}

ViewportWidget::Tool ViewportWidget::tool() const
{
    return d->tool;
}

void ViewportWidget::setPenetrateSelection(bool enabled)
{
    d->penetrate = enabled;
    if (d->penetrateButton) {
        const QSignalBlocker blocker(d->penetrateButton);
        d->penetrateButton->setChecked(enabled);
    }
}

bool ViewportWidget::penetrateSelection() const
{
    return d->penetrate;
}

void ViewportWidget::fitAll()
{
    Bounds b = d->computeSceneBounds(true);
    if (!b.isValid()) {
        b = d->computeSceneBounds(false);
    }
    if (b.isValid()) {
        d->fitBounds(b);
    }
}

void ViewportWidget::fitLayer(pcv::LayerId id)
{
    if (!d->doc) {
        return;
    }
    const Layer* layer = d->doc->layer(id);
    if (!layer) {
        return;
    }
    const Bounds b = d->layerDisplayBounds(*layer);
    if (b.isValid()) {
        d->fitBounds(b);
    }
}

void ViewportWidget::fitSelection()
{
    if (!d->doc) {
        return;
    }
    const LayerId active = d->doc->activeLayerId();
    const Layer* layer = d->doc->layer(active);
    if (!layer || !layer->data || layer->data->empty()) {
        return;
    }
    auto it = d->layers.find(active);
    if (it == d->layers.end() || !it->second) {
        return;
    }
    const LayerRender* rl = it->second.get();
    if (rl->visibleIndices.empty() || layer->selected.empty()) {
        return;
    }
    const DisplayXform xf = makeDisplayXform(*layer);
    const std::vector<Vec3f>& pts = layer->data->points();
    Bounds b;
    bool first = true;
    for (size_t k = 0; k < rl->visibleIndices.size(); ++k) {
        const size_t orig = rl->visibleIndices[k];
        if (orig >= layer->selected.size() || layer->selected[orig] == 0) {
            continue;
        }
        const Vec3d p = xf.mapLocal(pts[orig]);
        if (!vfinite(p)) {
            continue;
        }
        if (first) {
            b.min = b.max = p;
            first = false;
        } else {
            b.min.x = std::min(b.min.x, p.x);
            b.min.y = std::min(b.min.y, p.y);
            b.min.z = std::min(b.min.z, p.z);
            b.max.x = std::max(b.max.x, p.x);
            b.max.y = std::max(b.max.y, p.y);
            b.max.z = std::max(b.max.z, p.z);
        }
    }
    if (!first) {
        b.valid = true;
        d->fitBounds(b);
    }
}

void ViewportWidget::setViewPreset(ViewPreset preset)
{
    d->setViewPresetInternal(preset);
}

void ViewportWidget::setOrthographic(bool orthographic)
{
    d->setOrthoInternal(orthographic);
}

bool ViewportWidget::isOrthographic() const
{
    return d->ortho;
}

void ViewportWidget::setCropBox(const Bounds& boxWorld)
{
    d->setCropBoxInternal(boxWorld, true);
}

Bounds ViewportWidget::cropBox() const
{
    return d->cropBounds;
}

bool ViewportWidget::applyCrop(bool keepInside)
{
    return d->applyCropInternal(keepInside);
}

void ViewportWidget::cancelCropBox()
{
    d->cancelCropBoxInternal();
}

void ViewportWidget::setTheme(bool dark)
{
    d->darkTheme = dark;
    d->applyPalette(paletteFor(dark));
    d->renderNow();
}

QImage ViewportWidget::captureImage(const QSize& size)
{
    return d->captureImage(size);
}

bool ViewportWidget::isReady() const
{
    return d->glInitialized && d->frameRendered;
}

} // namespace pcv::render
