#include "pcv/core/document.h"
#include "pcv/core/point_cloud.h"
#include "pcv/render/viewport_widget.h"

#include <QApplication>
#include <QDoubleSpinBox>
#include <QKeyEvent>
#include <QLabel>
#include <QPushButton>
#include <QSignalSpy>
#include <QToolButton>
#include <QWheelEvent>
#include <QtTest>

#include <algorithm>
#include <cmath>
#include <vector>

using namespace pcv;
using namespace pcv::render;

namespace {

PointCloudData::Ptr makeGridCloud(int nx, int ny, int nz, const Vec3d& origin, bool withColors)
{
    PointCloudBuilder builder;
    builder.setOrigin(origin);
    std::vector<Vec3f> pts;
    std::vector<float> intensity;
    std::vector<qint32> labels;
    pts.reserve(static_cast<size_t>(nx * ny * nz));
    for (int z = 0; z < nz; ++z) {
        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                pts.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)});
                intensity.push_back(static_cast<float>(x + 10 * y + 100 * z));
                labels.push_back((x + y + z) % 3);
            }
        }
    }
    builder.setPoints(std::move(pts));
    if (withColors) {
        std::vector<Color3u8> colors;
        colors.reserve(static_cast<size_t>(nx * ny * nz));
        for (int i = 0; i < nx * ny * nz; ++i) {
            colors.push_back({static_cast<quint8>(20 + (i * 7) % 200),
                              static_cast<quint8>(20 + (i * 11) % 200),
                              static_cast<quint8>(20 + (i * 13) % 200)});
        }
        builder.setColors(std::move(colors));
    }
    builder.setScalar(QStringLiteral("intensity"), std::move(intensity));
    builder.setLabels(QStringLiteral("class"), std::move(labels),
                      {{0, QStringLiteral("ground")}, {1, QStringLiteral("wall")}, {2, QStringLiteral("roof")}});
    QString err;
    PointCloudData::Ptr cloud = builder.build(&err);
    if (!cloud) {
        qWarning("failed to build test cloud: %s", qPrintable(err));
    }
    return cloud;
}

PointCloudData::Ptr makeSparseSymmetricCloud()
{
    PointCloudBuilder builder;
    builder.setOrigin({10.0, 20.0, 30.0});
    const std::vector<Vec3f> pts = {{0, 0, 0},   {3, 0, 0},  {-3, 0, 0}, {0, 2, 0},
                                    {0, -2, 0},  {0, 0, 4},  {0, 0, -4}};
    builder.setPoints(pts);
    std::vector<float> intensities = {1, 2, 3, 4, 5, 6, 7};
    builder.setScalar(QStringLiteral("intensity"), std::move(intensities));
    QString err;
    PointCloudData::Ptr cloud = builder.build(&err);
    if (!cloud) {
        qWarning("failed to build sparse cloud: %s", qPrintable(err));
    }
    return cloud;
}

Layer makeLayer(const QString& name, const PointCloudData::Ptr& data)
{
    Layer layer;
    layer.name = name;
    layer.data = data;
    layer.color.mode = ColorMode::Scalar;
    layer.color.scalarField = QStringLiteral("intensity");
    layer.color.autoRange = true;
    return layer;
}

QToolButton* findToolButton(ViewportWidget& w, const QString& text)
{
    const auto buttons = w.findChildren<QToolButton*>();
    for (QToolButton* b : buttons) {
        if (b->text() == text) {
            return b;
        }
    }
    return nullptr;
}

QPushButton* findButton(ViewportWidget& w, const QString& text)
{
    const auto buttons = w.findChildren<QPushButton*>();
    for (QPushButton* b : buttons) {
        if (b->text() == text) {
            return b;
        }
    }
    return nullptr;
}

} // namespace

class TestViewport : public QObject {
    Q_OBJECT

private slots:
    void toolSignalsAndOverlayButtons();
    void penetrateFlag();
    void cameraPresetsAndProjection();
    void themeSwitch();
    void overlayVisibilityStates();
    void documentLayerColorAndSelectionLifecycle();
    void cropBoxFlow();
    void documentDestructionSafety();
    void renderOffscreenOrSkip();
    void interactionWithRenderWindowOrSkip();
    void cropBoxDragWithRenderWindowOrSkip();
    void occlusionSelectionWithRenderWindowOrSkip();
};

void TestViewport::toolSignalsAndOverlayButtons()
{
    ViewportWidget w;
    w.resize(640, 480);
    QCOMPARE(w.tool(), ViewportWidget::Tool::Browse);

    QSignalSpy spy(&w, &ViewportWidget::toolChanged);
    w.setTool(ViewportWidget::Tool::Pick);
    QCOMPARE(w.tool(), ViewportWidget::Tool::Pick);
    QCOMPARE(spy.count(), 1);
    QCOMPARE(spy.takeFirst().at(0).value<ViewportWidget::Tool>(), ViewportWidget::Tool::Pick);

    w.setTool(ViewportWidget::Tool::RectSelect);
    QCOMPARE(w.tool(), ViewportWidget::Tool::RectSelect);
    QCOMPARE(spy.count(), 1);
    QCOMPARE(spy.takeFirst().at(0).value<ViewportWidget::Tool>(), ViewportWidget::Tool::RectSelect);

    // Overlay tool buttons must exist and drive the current tool.
    QToolButton* lassoBtn = findToolButton(w, QStringLiteral("套索"));
    QVERIFY2(lassoBtn != nullptr, "lasso tool button overlay missing");
    lassoBtn->click();
    QCoreApplication::processEvents();
    QCOMPARE(w.tool(), ViewportWidget::Tool::LassoSelect);
    QCOMPARE(spy.count(), 1);
    QCOMPARE(spy.takeFirst().at(0).value<ViewportWidget::Tool>(), ViewportWidget::Tool::LassoSelect);

    QToolButton* cropBtn = findToolButton(w, QStringLiteral("裁剪盒"));
    QVERIFY2(cropBtn != nullptr, "crop tool button overlay missing");
    cropBtn->click();
    QCoreApplication::processEvents();
    QCOMPARE(w.tool(), ViewportWidget::Tool::CropBox);
    QVERIFY(spy.count() >= 1);

    // Switching back away from crop hides the crop panel.
    w.setTool(ViewportWidget::Tool::Browse);
    QCOMPARE(w.tool(), ViewportWidget::Tool::Browse);
}

void TestViewport::penetrateFlag()
{
    ViewportWidget w;
    const bool initial = w.penetrateSelection();
    QCOMPARE(initial, false);
    w.setPenetrateSelection(true);
    QCOMPARE(w.penetrateSelection(), true);
    w.setPenetrateSelection(false);
    QCOMPARE(w.penetrateSelection(), false);
}

void TestViewport::cameraPresetsAndProjection()
{
    ViewportWidget w;
    w.resize(640, 480);
    QSignalSpy camSpy(&w, &ViewportWidget::cameraChanged);

    for (ViewportWidget::ViewPreset p :
         {ViewportWidget::ViewPreset::Top, ViewportWidget::ViewPreset::Bottom,
          ViewportWidget::ViewPreset::Front, ViewportWidget::ViewPreset::Back,
          ViewportWidget::ViewPreset::Left, ViewportWidget::ViewPreset::Right,
          ViewportWidget::ViewPreset::Iso}) {
        w.setViewPreset(p);
        QVERIFY(camSpy.count() >= 1);
        camSpy.clear();
    }

    const bool orthoDefault = w.isOrthographic();
    w.setOrthographic(!orthoDefault);
    QCOMPARE(w.isOrthographic(), !orthoDefault);
    QVERIFY(camSpy.count() >= 1);
    camSpy.clear();
    w.setOrthographic(orthoDefault);
    QCOMPARE(w.isOrthographic(), orthoDefault);
    QVERIFY(camSpy.count() >= 1);
}

void TestViewport::themeSwitch()
{
    ViewportWidget w;
    w.resize(320, 240);
    w.setTheme(true);
    w.setTheme(false);
    w.setTheme(true);
    QCoreApplication::processEvents();
}

void TestViewport::overlayVisibilityStates()
{
    ViewportWidget w;
    w.resize(640, 480);

    QWidget* emptyHint = w.findChild<QWidget*>(QStringLiteral("pcvEmptyHint"));
    QWidget* legend = w.findChild<QWidget*>(QStringLiteral("pcvLegend"));
    QToolButton* browseBtn = findToolButton(w, QStringLiteral("浏览"));
    QToolButton* fitAllBtn = findToolButton(w, QStringLiteral("适应全部"));
    QPushButton* clearBtn = findButton(w, QStringLiteral("取消选择"));
    QPushButton* applyBtn = findButton(w, QStringLiteral("应用裁剪"));
    QVERIFY(emptyHint != nullptr);
    QVERIFY(legend != nullptr);
    QVERIFY(browseBtn != nullptr && fitAllBtn != nullptr);
    QVERIFY(clearBtn != nullptr && applyBtn != nullptr);
    QWidget* toolPanel = browseBtn->parentWidget();
    QWidget* viewPanel = fitAllBtn->parentWidget();
    QWidget* selectionBar = clearBtn->parentWidget();
    QWidget* cropPanel = applyBtn->parentWidget();
    QVERIFY(toolPanel != nullptr && !toolPanel->isHidden());
    QVERIFY(viewPanel != nullptr && !viewPanel->isHidden());

    // No document -> empty-state hint; legend / selection bar / crop panel hidden.
    QVERIFY(!emptyHint->isHidden());
    QVERIFY(legend->isHidden());
    QVERIFY(selectionBar->isHidden());
    QVERIFY(cropPanel->isHidden());

    const PointCloudData::Ptr cloud = makeGridCloud(4, 4, 3, {100.0, 200.0, 300.0}, true);
    QVERIFY(cloud != nullptr);
    Document doc;
    const LayerId id = doc.addLayer(makeLayer(QStringLiteral("grid"), cloud), true);
    QVERIFY(id != kInvalidLayerId);
    w.setDocument(&doc);
    QCoreApplication::processEvents();

    // Layer exists -> empty hint hidden; active layer is Scalar -> legend shown.
    QVERIFY(emptyHint->isHidden());
    QVERIFY(!legend->isHidden());

    ColorConfig cfg;
    cfg.mode = ColorMode::Single;
    cfg.singleColor = {200, 100, 50};
    doc.setLayerColorConfig(id, cfg);
    QCoreApplication::processEvents();
    QVERIFY(legend->isHidden());

    cfg.mode = ColorMode::Label;
    cfg.labelField = QStringLiteral("class");
    doc.setLayerColorConfig(id, cfg);
    QCoreApplication::processEvents();
    QVERIFY(legend->isHidden());

    cfg.mode = ColorMode::Scalar;
    cfg.colormap = Colormap::Turbo;
    cfg.autoRange = true;
    doc.setLayerColorConfig(id, cfg);
    QCoreApplication::processEvents();
    QVERIFY(!legend->isHidden());

    // Selection bar appears only when selection is non-empty.
    QVERIFY(selectionBar->isHidden());
    doc.setSelectionIndices(id, {0, 3});
    QCoreApplication::processEvents();
    QVERIFY(!selectionBar->isHidden());
    doc.clearSelection(id);
    QCoreApplication::processEvents();
    QVERIFY(selectionBar->isHidden());

    // Crop panel follows the CropBox tool and visible crop box.
    w.setTool(ViewportWidget::Tool::CropBox);
    QCoreApplication::processEvents();
    QVERIFY(!cropPanel->isHidden());
    w.cancelCropBox();
    QCoreApplication::processEvents();
    QVERIFY(cropPanel->isHidden());
    w.setTool(ViewportWidget::Tool::Browse);
    QCoreApplication::processEvents();
    QVERIFY(cropPanel->isHidden());

    doc.removeLayer(id);
    QCoreApplication::processEvents();
    QVERIFY(!emptyHint->isHidden());
    QVERIFY(legend->isHidden());
    w.setDocument(nullptr);
}

void TestViewport::documentLayerColorAndSelectionLifecycle()
{
    const PointCloudData::Ptr cloud = makeGridCloud(4, 4, 3, {1000.0, 2000.0, 3000.0}, true);
    QVERIFY(cloud != nullptr);

    Document doc;
    const LayerId id = doc.addLayer(makeLayer(QStringLiteral("grid"), cloud), true);
    QVERIFY(id != kInvalidLayerId);
    QCOMPARE(doc.activeLayerId(), id);

    ViewportWidget w;
    w.resize(640, 480);
    QSignalSpy camSpy(&w, &ViewportWidget::cameraChanged);
    w.setDocument(&doc);
    QCoreApplication::processEvents();
    QCOMPARE(w.document(), &doc);
    // First layer added to an empty document auto-fits the camera.
    QVERIFY(camSpy.count() >= 1);

    // Color modes.
    {
        ColorConfig cfg;
        cfg.mode = ColorMode::Single;
        cfg.singleColor = {10, 200, 30};
        doc.setLayerColorConfig(id, cfg);
        QCoreApplication::processEvents();

        cfg.mode = ColorMode::Rgb;
        doc.setLayerColorConfig(id, cfg);
        QCoreApplication::processEvents();

        cfg.mode = ColorMode::Scalar;
        for (Colormap cm : {Colormap::Viridis, Colormap::Turbo, Colormap::Plasma,
                            Colormap::Thermal, Colormap::Grayscale}) {
            cfg.colormap = cm;
            cfg.autoRange = false;
            cfg.rangeMin = 0.0f;
            cfg.rangeMax = 500.0f;
            doc.setLayerColorConfig(id, cfg);
        }
        cfg.autoRange = true;
        doc.setLayerColorConfig(id, cfg);
        QCoreApplication::processEvents();

        cfg.mode = ColorMode::Label;
        cfg.labelField.clear();
        doc.setLayerColorConfig(id, cfg);
        cfg.labelField = QStringLiteral("class");
        doc.setLayerColorConfig(id, cfg);
        QCoreApplication::processEvents();
    }

    // Missing RGB attributes fall back to single color without crashing.
    {
        const PointCloudData::Ptr noColor = makeGridCloud(2, 2, 2, {0.0, 0.0, 0.0}, false);
        QVERIFY(noColor != nullptr);
        const LayerId id2 = doc.addLayer(makeLayer(QStringLiteral("nocolor"), noColor), true);
        QVERIFY(id2 != kInvalidLayerId);
        ColorConfig cfg;
        cfg.mode = ColorMode::Rgb;
        doc.setLayerColorConfig(id2, cfg);
        QCoreApplication::processEvents();
        doc.setActiveLayer(id);
        doc.removeLayer(id2);
    }

    // Visibility, labels, appearance.
    doc.setLayerHiddenLabels(id, {1});
    doc.setLayerVisible(id, false);
    doc.setLayerVisible(id, true);
    doc.setLayerPointSize(id, 4.5f);
    doc.setLayerOpacity(id, 0.6f);
    doc.setLayerHiddenLabels(id, {});
    QCoreApplication::processEvents();

    // Preview transform: non-destructive translation; clearing restores.
    Mat4d translation = Mat4d::identity();
    translation(0, 3) = 5.0;
    translation(1, 3) = -7.0;
    translation(2, 3) = 3.0;
    doc.setPreviewTransform(id, &translation);
    QCoreApplication::processEvents();
    doc.setPreviewTransform(id, nullptr);
    QCoreApplication::processEvents();

    // Selection + context bar actions.
    doc.setSelectionIndices(id, {0, 2, 4});
    QCoreApplication::processEvents();
    QCOMPARE(doc.selectedCount(id), size_t(3));
    QPushButton* clearBtn = findButton(w, QStringLiteral("取消选择"));
    QVERIFY2(clearBtn != nullptr, "selection bar clear button missing");
    clearBtn->click();
    QCoreApplication::processEvents();
    QCOMPARE(doc.selectedCount(id), size_t(0));

    doc.setSelectionIndices(id, {0, 1});
    QCoreApplication::processEvents();
    QPushButton* invertBtn = findButton(w, QStringLiteral("反选"));
    QVERIFY(invertBtn != nullptr);
    invertBtn->click();
    QCoreApplication::processEvents();
    QCOMPARE(doc.selectedCount(id), cloud->size() - 2);

    // Fit operations.
    w.fitAll();
    w.fitLayer(id);
    w.fitSelection();
    QCoreApplication::processEvents();

    // Hide all points should not break rendering paths.
    std::vector<quint8> allHidden(cloud->size(), 1);
    doc.setLayerHiddenLabels(id, {});
    doc.setSelection(id, std::vector<quint8>(cloud->size(), 0));
    doc.hideSelectedPoints(id);
    QCoreApplication::processEvents();
    doc.showAllPoints(id);
    QCoreApplication::processEvents();
    Q_UNUSED(allHidden);

    doc.removeLayer(id);
    QCoreApplication::processEvents();
    QCOMPARE(doc.layerCount(), 0);
    w.setDocument(nullptr);
    QCOMPARE(w.document(), nullptr);
}

void TestViewport::cropBoxFlow()
{
    const PointCloudData::Ptr cloud = makeGridCloud(10, 10, 5, {500000.0, 4000000.0, 100.0}, false);
    QVERIFY(cloud != nullptr);
    Document doc;
    const LayerId id = doc.addLayer(makeLayer(QStringLiteral("big"), cloud), true);
    QVERIFY(id != kInvalidLayerId);

    ViewportWidget w;
    w.resize(640, 480);
    w.setDocument(&doc);

    // Invalid boxes are ignored.
    w.setCropBox(Bounds{});
    QVERIFY(!w.cropBox().isValid());

    QSignalSpy cropSpy(&w, &ViewportWidget::cropRegionChanged);
    Bounds box;
    box.valid = true;
    box.min = {500000.0 + 2.0, 4000000.0 + 2.0, 100.0 + 1.0};
    box.max = {500000.0 + 7.0, 4000000.0 + 7.0, 100.0 + 3.0};
    w.setCropBox(box);
    QVERIFY(cropSpy.count() >= 1);
    QVERIFY(w.cropBox() == box);
    QCOMPARE(cropSpy.last().at(0).value<Bounds>(), box);
    QCOMPARE(cropSpy.last().at(1).toLongLong(), qint64(6 * 6 * 3)); // 108 points inside
    QCOMPARE(cropSpy.last().at(2).toLongLong(), qint64(500));

    w.setTool(ViewportWidget::Tool::CropBox);
    w.setCropBox(box);
    QVERIFY(cropSpy.count() >= 1);

    const bool applied = w.applyCrop(true);
    QVERIFY(applied);
    QCOMPARE(doc.layerCount(), 2);
    const LayerId resultId = doc.activeLayerId();
    QVERIFY(resultId != id);
    const Layer* result = doc.layer(resultId);
    QVERIFY(result != nullptr);
    QCOMPARE(result->pointCount(), size_t(108));
    QCOMPARE(w.tool(), ViewportWidget::Tool::Browse);

    // Result layer bounds should respect origin (double precision preserved).
    const Bounds rb = result->data->bounds();
    QVERIFY(rb.isValid());
    QVERIFY(std::abs(rb.min.x - box.min.x) < 1e-6);
    QVERIFY(std::abs(rb.max.y - box.max.y) < 1e-6);
    QVERIFY(std::abs(rb.max.z - box.max.z) < 1e-6);

    // keepOutside path: apply the same box to the original layer.
    doc.setActiveLayer(id);
    w.setCropBox(box);
    QCoreApplication::processEvents();
    const bool appliedOut = w.applyCrop(false);
    QVERIFY(appliedOut);
    QCOMPARE(doc.layerCount(), 3);
    const Layer* outside = doc.layer(doc.activeLayerId());
    QVERIFY(outside != nullptr);
    QCOMPARE(outside->pointCount(), size_t(500 - 108));

    w.cancelCropBox();
    QCoreApplication::processEvents();
}

void TestViewport::documentDestructionSafety()
{
    ViewportWidget w;
    w.resize(320, 240);
    {
        const PointCloudData::Ptr cloud = makeGridCloud(3, 3, 2, {10.0, 20.0, 30.0}, true);
        QVERIFY(cloud != nullptr);
        Document doc;
        const LayerId id = doc.addLayer(makeLayer(QStringLiteral("temp"), cloud), true);
        QVERIFY(id != kInvalidLayerId);
        w.setDocument(&doc);
        QCoreApplication::processEvents();
        w.setTool(ViewportWidget::Tool::Pick);
        QCoreApplication::processEvents();
    }
    // Document destroyed: widget must have detached safely.
    QCoreApplication::processEvents();
    w.setDocument(nullptr);
    w.fitAll();
    w.setTool(ViewportWidget::Tool::Browse);
    QCoreApplication::processEvents();
}

void TestViewport::renderOffscreenOrSkip()
{
    const PointCloudData::Ptr cloud = makeGridCloud(6, 6, 4, {0.0, 0.0, 0.0}, true);
    QVERIFY(cloud != nullptr);
    Document doc;
    const LayerId id = doc.addLayer(makeLayer(QStringLiteral("grid"), cloud), true);
    QVERIFY(id != kInvalidLayerId);

    ViewportWidget w;
    w.resize(480, 360);
    w.setDocument(&doc);
    w.show();
    for (int i = 0; i < 5; ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(20);
    }

    if (!w.isReady()) {
        w.hide();
        QSKIP("VTK OpenGL window not initialized in this environment (no GL context)");
    }

    const QImage img = w.captureImage(QSize(320, 200));
    QVERIFY2(!img.isNull(), "captureImage returned null after initialization");
    QCOMPARE(img.size(), QSize(320, 200));

    const QImage full = w.captureImage();
    QVERIFY(!full.isNull());
    QVERIFY(full.width() > 0 && full.height() > 0);

    // Changing color modes and camera still renders successfully.
    ColorConfig cfg;
    cfg.mode = ColorMode::Label;
    cfg.labelField = QStringLiteral("class");
    doc.setLayerColorConfig(id, cfg);
    w.setViewPreset(ViewportWidget::ViewPreset::Top);
    w.setOrthographic(true);
    QCoreApplication::processEvents();
    const QImage after = w.captureImage(QSize(160, 120));
    QVERIFY(!after.isNull());
    QCOMPARE(after.size(), QSize(160, 120));

    w.hide();
}

namespace {

QWidget* nativeChild(ViewportWidget& w)
{
    return w.findChild<QWidget*>(QStringLiteral("pcvViewportNative"));
}

void sendMouse(QWidget* target, QEvent::Type type, const QPointF& pos, Qt::MouseButton button,
               Qt::MouseButtons buttons, Qt::KeyboardModifiers mods = Qt::NoModifier)
{
    QMouseEvent ev(type, pos, target->mapToGlobal(pos.toPoint()), button, buttons, mods);
    QCoreApplication::sendEvent(target, &ev);
    QCoreApplication::processEvents();
}

void sendWheel(QWidget* target, const QPointF& pos, int delta)
{
    QWheelEvent ev(pos, target->mapToGlobal(pos.toPoint()), QPoint(), QPoint(0, delta),
                   Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
    QCoreApplication::sendEvent(target, &ev);
    QCoreApplication::processEvents();
}

bool isNeutralGray(QRgb p)
{
    const int r = qRed(p), g = qGreen(p), b = qBlue(p);
    const int mx = std::max(r, std::max(g, b));
    const int mn = std::min(r, std::min(g, b));
    return (mx - mn) <= 14 && (r + g + b) / 3 >= 70;
}

bool findExtremeGrayHandle(const QImage& img, bool rightmost, QPointF& center)
{
    if (img.isNull()) {
        return false;
    }
    const int w = img.width();
    const int h = img.height();
    std::vector<quint8> mask(static_cast<size_t>(w) * static_cast<size_t>(h), 0);
    for (int y = 0; y < h; ++y) {
        const auto* line = reinterpret_cast<const QRgb*>(img.constScanLine(y));
        for (int x = 0; x < w; ++x) {
            if (isNeutralGray(line[x])) {
                mask[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)] = 1;
            }
        }
    }
    std::vector<quint8> seen(mask.size(), 0);
    std::vector<int> stack;
    bool found = false;
    double bestCoord = rightmost ? -1e30 : 1e30;
    center = QPointF();
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const size_t start = static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x);
            if (!mask[start] || seen[start]) {
                continue;
            }
            stack.clear();
            stack.push_back(static_cast<int>(start));
            seen[start] = 1;
            double sx = 0.0, sy = 0.0;
            int count = 0;
            while (!stack.empty()) {
                const int idx = stack.back();
                stack.pop_back();
                const int cx = idx % w;
                const int cy = idx / w;
                sx += cx;
                sy += cy;
                ++count;
                const int dx[4] = {1, -1, 0, 0};
                const int dy[4] = {0, 0, 1, -1};
                for (int k = 0; k < 4; ++k) {
                    const int nx = cx + dx[k];
                    const int ny = cy + dy[k];
                    if (nx < 0 || ny < 0 || nx >= w || ny >= h) {
                        continue;
                    }
                    const size_t ni = static_cast<size_t>(ny) * static_cast<size_t>(w) + static_cast<size_t>(nx);
                    if (mask[ni] && !seen[ni]) {
                        seen[ni] = 1;
                        stack.push_back(static_cast<int>(ni));
                    }
                }
            }
            if (count < 6) {
                continue;
            }
            const double cx = sx / count;
            const double cy = sy / count;
            if (!found || (rightmost ? cx > bestCoord : cx < bestCoord)) {
                found = true;
                bestCoord = cx;
                center = QPointF(cx, cy);
            }
        }
    }
    return found;
}

bool blueCentroid(const QImage& img, QPointF& out)
{
    if (img.isNull()) {
        return false;
    }
    double sx = 0.0, sy = 0.0;
    int count = 0;
    for (int y = 0; y < img.height(); ++y) {
        const auto* line = reinterpret_cast<const QRgb*>(img.constScanLine(y));
        for (int x = 0; x < img.width(); ++x) {
            const QRgb p = line[x];
            const int r = qRed(p), g = qGreen(p), b = qBlue(p);
            if (b > 150 && b > r + 60 && b > g + 50) {
                sx += x + 0.5;
                sy += y + 0.5;
                ++count;
            }
        }
    }
    if (count < 5) {
        return false;
    }
    out = QPointF(sx / count, sy / count);
    return true;
}

bool refineRedPoint(const QImage& img, const QPointF& expected, double radius, QPointF& out)
{
    if (img.isNull()) {
        return false;
    }
    double sx = 0.0, sy = 0.0;
    int count = 0;
    const double r2 = radius * radius;
    for (int y = 0; y < img.height(); ++y) {
        const auto* line = reinterpret_cast<const QRgb*>(img.constScanLine(y));
        for (int x = 0; x < img.width(); ++x) {
            const QRgb p = line[x];
            if (qRed(p) < 150 || qGreen(p) > 110 || qBlue(p) > 110) {
                continue;
            }
            const double dx = x + 0.5 - expected.x();
            const double dy = y + 0.5 - expected.y();
            if (dx * dx + dy * dy <= r2) {
                sx += x + 0.5;
                sy += y + 0.5;
                ++count;
            }
        }
    }
    if (count < 3) {
        return false;
    }
    out = QPointF(sx / count, sy / count);
    return true;
}

int countPixelsDifferentFrom(const QImage& img, const QColor& background)
{
    if (img.isNull()) {
        return 0;
    }
    const QRgb bg = background.rgb();
    int count = 0;
    for (int y = 0; y < img.height(); ++y) {
        const QRgb* line = reinterpret_cast<const QRgb*>(img.constScanLine(y));
        for (int x = 0; x < img.width(); ++x) {
            if ((line[x] & 0x00FFFFFF) != (bg & 0x00FFFFFF)) {
                ++count;
            }
        }
    }
    return count;
}

} // namespace

void TestViewport::interactionWithRenderWindowOrSkip()
{
    if (QGuiApplication::platformName() == QLatin1String("offscreen")) {
        QSKIP("Offscreen Qt platform has no OpenGL context for QVTKOpenGLNativeWidget");
    }

    const PointCloudData::Ptr cloud = makeSparseSymmetricCloud();
    QVERIFY(cloud != nullptr);

    Document doc;
    Layer layer = makeLayer(QStringLiteral("grid"), cloud);
    layer.pointSize = 6.0f;
    ColorConfig single;
    single.mode = ColorMode::Single;
    single.singleColor = {30, 90, 240};
    layer.color = single;
    const LayerId id = doc.addLayer(layer, true);
    QVERIFY(id != kInvalidLayerId);

    ViewportWidget w;
    w.resize(640, 480);
    w.setDocument(&doc);
    w.show();
    for (int i = 0; i < 40 && !w.isReady(); ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(20);
    }
    if (!w.isReady()) {
        w.hide();
        QSKIP("VTK OpenGL window not initialized in this environment (no GL context)");
    }
    // Let the first frame and layout settle.
    for (int i = 0; i < 5; ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(20);
    }

    QWidget* native = nativeChild(w);
    QVERIFY2(native != nullptr, "native VTK child widget not found");
    QVERIFY(native->width() > 100 && native->height() > 100);
    const QPointF center(native->width() * 0.5, native->height() * 0.5);

    const QImage baseImg = w.captureImage();
    QVERIFY(!baseImg.isNull());
    const QColor bg = baseImg.pixelColor(2, 2);
    const int baseNonBg = countPixelsDifferentFrom(baseImg, bg);
    if (qEnvironmentVariableIsSet("PCV_DUMP_DIR")) {
        const QString dir = qEnvironmentVariable("PCV_DUMP_DIR");
        baseImg.save(dir + "/viewport_base.png");
        w.grab().toImage().save(dir + "/viewport_base_full.png");
        qWarning() << "capture size" << baseImg.size() << "format" << baseImg.format()
                   << "bg" << bg << "native" << native->size() << "geom" << native->geometry()
                   << "visible" << native->isVisible() << "ready" << w.isReady();
    }
    QVERIFY2(baseNonBg > 20, qPrintable(QStringLiteral("rendered frame has no point pixels (%1)").arg(baseNonBg)));

    // --- Pick at exact center (center grid point projects to viewport center after fitAll) ---
    QSignalSpy cursorSpy(&w, &ViewportWidget::cursorWorldPositionChanged);
    QSignalSpy camSpy(&w, &ViewportWidget::cameraChanged);
    w.setTool(ViewportWidget::Tool::Pick);
    sendMouse(native, QEvent::MouseMove, center + QPointF(1.0, 1.0), Qt::NoButton, Qt::NoButton);
    for (int i = 0; i < 10 && cursorSpy.isEmpty(); ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(10);
    }
    QVERIFY2(!cursorSpy.isEmpty(), "hover did not emit cursorWorldPositionChanged");
    const QList<QVariant> hoverArgs = cursorSpy.last();
    QCOMPARE(hoverArgs.at(0).toBool(), true);
    QCOMPARE(hoverArgs.at(4).toLongLong(), qint64(id)); // layer id
    QCOMPARE(hoverArgs.at(5).toLongLong(), qint64(0));  // original point index
    QVERIFY(std::abs(hoverArgs.at(1).toDouble() - 10.0) < 0.01);
    QVERIFY(std::abs(hoverArgs.at(2).toDouble() - 20.0) < 0.01);
    QVERIFY(std::abs(hoverArgs.at(3).toDouble() - 30.0) < 0.01);

    sendMouse(native, QEvent::MouseButtonPress, center, Qt::LeftButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseButtonRelease, center, Qt::LeftButton, Qt::NoButton);
    QCOMPARE(doc.selectedCount(id), size_t(1));
    QCOMPARE(doc.layer(id)->selected[0], quint8(1));

    const QImage selectedImg = w.captureImage();
    QVERIFY(!selectedImg.isNull());
    QVERIFY(selectedImg.pixelColor(selectedImg.width() / 2, selectedImg.height() / 2) !=
            baseImg.pixelColor(baseImg.width() / 2, baseImg.height() / 2));
    if (qEnvironmentVariableIsSet("PCV_DUMP_DIR")) {
        selectedImg.save(qEnvironmentVariable("PCV_DUMP_DIR") + "/viewport_selected.png");
    }

    // Shift-click adds (idempotent on same point); Ctrl-click subtracts.
    sendMouse(native, QEvent::MouseButtonPress, center, Qt::LeftButton, Qt::LeftButton,
              Qt::ShiftModifier);
    sendMouse(native, QEvent::MouseButtonRelease, center, Qt::LeftButton, Qt::NoButton,
              Qt::ShiftModifier);
    QCOMPARE(doc.selectedCount(id), size_t(1));
    sendMouse(native, QEvent::MouseButtonPress, center, Qt::LeftButton, Qt::LeftButton,
              Qt::ControlModifier);
    sendMouse(native, QEvent::MouseButtonRelease, center, Qt::LeftButton, Qt::NoButton,
              Qt::ControlModifier);
    QCOMPARE(doc.selectedCount(id), size_t(0));

    // Esc clears selection.
    doc.setSelectionIndices(id, {0, 1});
    QCoreApplication::processEvents();
    QKeyEvent esc(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QCoreApplication::sendEvent(native, &esc);
    QCoreApplication::processEvents();
    QCOMPARE(doc.selectedCount(id), size_t(0));

    // --- Rect selection ---
    w.setTool(ViewportWidget::Tool::RectSelect);
    sendMouse(native, QEvent::MouseButtonPress, center - QPointF(40, 40), Qt::LeftButton,
              Qt::LeftButton);
    sendMouse(native, QEvent::MouseMove, center + QPointF(40, 40), Qt::NoButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseButtonRelease, center + QPointF(40, 40), Qt::LeftButton,
              Qt::NoButton);
    const size_t rectCount = doc.selectedCount(id);
    QVERIFY2(rectCount >= 1, "rect selection selected no points");
    QVERIFY(doc.layer(id)->selected[0] == 1);

    // Ctrl rect subtracts the same region.
    sendMouse(native, QEvent::MouseButtonPress, center - QPointF(40, 40), Qt::LeftButton,
              Qt::LeftButton, Qt::ControlModifier);
    sendMouse(native, QEvent::MouseMove, center + QPointF(40, 40), Qt::NoButton, Qt::LeftButton,
              Qt::ControlModifier);
    sendMouse(native, QEvent::MouseButtonRelease, center + QPointF(40, 40), Qt::LeftButton,
              Qt::NoButton, Qt::ControlModifier);
    QCOMPARE(doc.selectedCount(id), size_t(0));

    // Penetrate mode also works.
    w.setPenetrateSelection(true);
    sendMouse(native, QEvent::MouseButtonPress, center - QPointF(40, 40), Qt::LeftButton,
              Qt::LeftButton);
    sendMouse(native, QEvent::MouseMove, center + QPointF(40, 40), Qt::NoButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseButtonRelease, center + QPointF(40, 40), Qt::LeftButton,
              Qt::NoButton);
    QVERIFY(doc.selectedCount(id) >= rectCount);
    doc.clearSelection(id);
    w.setPenetrateSelection(false);

    // --- Lasso selection ---
    w.setTool(ViewportWidget::Tool::LassoSelect);
    const QPointF corners[4] = {center + QPointF(-45, -45), center + QPointF(45, -45),
                                center + QPointF(45, 45), center + QPointF(-45, 45)};
    sendMouse(native, QEvent::MouseButtonPress, corners[0], Qt::LeftButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseMove, corners[1], Qt::NoButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseMove, corners[2], Qt::NoButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseMove, corners[3], Qt::NoButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseButtonRelease, corners[3], Qt::LeftButton, Qt::NoButton);
    QVERIFY2(doc.selectedCount(id) >= 1, "lasso selection selected no points");
    QVERIFY(doc.layer(id)->selected[0] == 1);
    doc.clearSelection(id);

    // --- Camera interactions: orbit (right drag), pan (middle drag), wheel zoom ---
    w.setTool(ViewportWidget::Tool::Browse);
    camSpy.clear();
    const QImage orbitBefore = w.captureImage();
    sendMouse(native, QEvent::MouseButtonPress, center, Qt::RightButton, Qt::RightButton);
    sendMouse(native, QEvent::MouseMove, center + QPointF(60, 15), Qt::NoButton, Qt::RightButton);
    sendMouse(native, QEvent::MouseButtonRelease, center + QPointF(60, 15), Qt::RightButton,
              Qt::NoButton);
    QVERIFY(camSpy.count() >= 1);
    const QImage orbitAfter = w.captureImage();
    QVERIFY(orbitAfter != orbitBefore);

    // Left drag in Browse also orbits.
    camSpy.clear();
    sendMouse(native, QEvent::MouseButtonPress, center, Qt::LeftButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseMove, center + QPointF(-30, 20), Qt::NoButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseButtonRelease, center + QPointF(-30, 20), Qt::LeftButton,
              Qt::NoButton);
    QVERIFY(camSpy.count() >= 1);

    // Middle drag pans.
    camSpy.clear();
    const QImage panBefore = w.captureImage();
    sendMouse(native, QEvent::MouseButtonPress, center, Qt::MiddleButton, Qt::MiddleButton);
    sendMouse(native, QEvent::MouseMove, center + QPointF(50, 30), Qt::NoButton, Qt::MiddleButton);
    sendMouse(native, QEvent::MouseButtonRelease, center + QPointF(50, 30), Qt::MiddleButton,
              Qt::NoButton);
    QVERIFY(camSpy.count() >= 1);
    QVERIFY(w.captureImage() != panBefore);

    // Wheel zoom.
    camSpy.clear();
    const QImage zoomBefore = w.captureImage();
    sendWheel(native, center, 120);
    QVERIFY(camSpy.count() >= 1);
    QVERIFY(w.captureImage() != zoomBefore);

    // Presets / ortho still render and change the frame.
    w.setViewPreset(ViewportWidget::ViewPreset::Front);
    w.setOrthographic(true);
    QCoreApplication::processEvents();
    const QImage orthoImg = w.captureImage(QSize(320, 240));
    QVERIFY(!orthoImg.isNull());
    QCOMPARE(orthoImg.size(), QSize(320, 240));

    // --- Crop box panel editing and apply button ---
    w.fitAll();
    w.setTool(ViewportWidget::Tool::CropBox);
    Bounds box;
    box.valid = true;
    box.min = {10.0 - 4.01, 20.0 - 4.01, 30.0 - 4.01};
    box.max = {10.0 + 4.01, 20.0 + 4.01, 34.01};
    w.setCropBox(box);
    QCoreApplication::processEvents();
    const QImage cropImg = w.captureImage();
    QVERIFY(!cropImg.isNull());
    const QImage cropFull = w.grab().toImage();
    if (qEnvironmentVariableIsSet("PCV_DUMP_DIR")) {
        cropImg.save(qEnvironmentVariable("PCV_DUMP_DIR") + "/viewport_crop.png");
        cropFull.save(qEnvironmentVariable("PCV_DUMP_DIR") + "/viewport_crop_full.png");
    }

    QSignalSpy cropSpy(&w, &ViewportWidget::cropRegionChanged);
    const auto spins = w.findChildren<QDoubleSpinBox*>();
    QVERIFY(spins.size() >= 6);
    spins.at(1)->setValue(10.0 + 0.01); // max X excludes the (+3,0,0) point
    QCoreApplication::processEvents();
    QVERIFY(cropSpy.count() >= 1);
    QVERIFY(std::abs(w.cropBox().max.x - 10.01) < 1e-9);
    QCOMPARE(cropSpy.last().at(1).toLongLong(), qint64(6)); // 6 of 7 points inside
    QCOMPARE(cropSpy.last().at(2).toLongLong(), qint64(7));

    QPushButton* applyBtn = findButton(w, QStringLiteral("应用裁剪"));
    QVERIFY2(applyBtn != nullptr, "crop apply button missing");
    applyBtn->click();
    QCoreApplication::processEvents();
    QCOMPARE(doc.layerCount(), 2);
    QCOMPARE(doc.activeLayerId() != id, true);
    QCOMPARE(w.tool(), ViewportWidget::Tool::Browse);

    const QImage afterCrop = w.captureImage();
    QVERIFY(!afterCrop.isNull());
    if (qEnvironmentVariableIsSet("PCV_DUMP_DIR")) {
        afterCrop.save(qEnvironmentVariable("PCV_DUMP_DIR") + "/viewport_after_crop.png");
        w.grab().toImage().save(qEnvironmentVariable("PCV_DUMP_DIR") + "/viewport_after_crop_full.png");
    }

    w.hide();
}

void TestViewport::cropBoxDragWithRenderWindowOrSkip()
{
    if (QGuiApplication::platformName() == QLatin1String("offscreen")) {
        QSKIP("Offscreen Qt platform has no OpenGL context for QVTKOpenGLNativeWidget");
    }

    const PointCloudData::Ptr cloud = makeSparseSymmetricCloud();
    QVERIFY(cloud != nullptr);
    Document doc;
    Layer layer = makeLayer(QStringLiteral("grid"), cloud);
    layer.pointSize = 6.0f;
    ColorConfig single;
    single.mode = ColorMode::Single;
    single.singleColor = {30, 90, 240};
    layer.color = single;
    const LayerId id = doc.addLayer(layer, true);
    QVERIFY(id != kInvalidLayerId);

    ViewportWidget w;
    w.resize(640, 480);
    w.setDocument(&doc);
    w.show();
    for (int i = 0; i < 40 && !w.isReady(); ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(20);
    }
    if (!w.isReady()) {
        w.hide();
        QSKIP("VTK OpenGL window not initialized in this environment (no GL context)");
    }
    for (int i = 0; i < 5; ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(20);
    }
    QWidget* native = nativeChild(w);
    QVERIFY(native != nullptr);

    // Orthographic front view makes face handles project to predictable screen spots.
    w.setViewPreset(ViewportWidget::ViewPreset::Front);
    w.setOrthographic(true);
    w.fitAll();
    w.setTool(ViewportWidget::Tool::CropBox);

    Bounds box;
    box.valid = true;
    box.min = {6.0, 19.0, 25.0};
    box.max = {14.0, 21.0, 35.0};
    w.setCropBox(box);
    for (int i = 0; i < 3; ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(20);
    }

    const QImage beforeImg = w.captureImage();
    QVERIFY(!beforeImg.isNull());
    QPointF handle;
    QVERIFY2(findExtremeGrayHandle(beforeImg, true, handle),
             "could not locate a box handle in the crop box render");
    // Handle should be on the +X face (right of the cloud center).
    QVERIFY2(handle.x() > beforeImg.width() * 0.55,
             qPrintable(QStringLiteral("unexpected +X handle position %1,%2").arg(handle.x()).arg(handle.y())));

    const Bounds before = w.cropBox();
    QVERIFY(before == box);
    QPointF cloudBefore;
    QVERIFY2(blueCentroid(beforeImg, cloudBefore), "could not locate rendered cloud before crop drag");
    QSignalSpy cropSpy(&w, &ViewportWidget::cropRegionChanged);
    QSignalSpy camSpy(&w, &ViewportWidget::cameraChanged);

    const QPointF end = handle + QPointF(46.0, 0.0);
    sendMouse(native, QEvent::MouseButtonPress, handle, Qt::LeftButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseMove, handle + QPointF(15.0, 0.0), Qt::NoButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseMove, handle + QPointF(30.0, 0.0), Qt::NoButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseMove, end, Qt::NoButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseButtonRelease, end, Qt::LeftButton, Qt::NoButton);
    for (int i = 0; i < 3; ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(20);
    }

    const Bounds after = w.cropBox();
    QVERIFY2(cropSpy.count() >= 1, "dragging the crop box did not emit cropRegionChanged");
    QVERIFY2(after.max.x > before.max.x + 0.3,
             qPrintable(QStringLiteral("dragging +X handle did not expand max.x (%1 -> %2)")
                            .arg(before.max.x)
                            .arg(after.max.x)));
    QVERIFY(std::abs(after.min.x - before.min.x) < 1e-6);
    QVERIFY(std::abs(after.min.y - before.min.y) < 1e-6);
    QVERIFY(std::abs(after.max.y - before.max.y) < 1e-6);
    QVERIFY(std::abs(after.min.z - before.min.z) < 1e-6);
    QVERIFY(std::abs(after.max.z - before.max.z) < 1e-6);
    QCOMPARE(camSpy.count(), 0);

    // The cloud itself must stay put while the box face is dragged.
    const QImage afterImg = w.captureImage();
    QVERIFY(!afterImg.isNull());
    QPointF cloudAfter;
    QVERIFY2(blueCentroid(afterImg, cloudAfter), "could not locate rendered cloud after crop drag");
    QVERIFY2(std::abs(cloudAfter.x() - cloudBefore.x()) < 1.5 &&
                 std::abs(cloudAfter.y() - cloudBefore.y()) < 1.5,
             "dragging the crop box moved the rendered cloud (unexpected camera/selection effect)");

    // Numeric panel follows the VTK box drag.
    const auto spins = w.findChildren<QDoubleSpinBox*>();
    QVERIFY(spins.size() >= 6);
    QVERIFY2(std::abs(spins.at(1)->value() - after.max.x) < 1e-3,
             "crop panel max X did not follow box drag");
    QVERIFY(std::abs(spins.at(5)->value() - after.max.z) < 1e-3);

    w.hide();
}

void TestViewport::occlusionSelectionWithRenderWindowOrSkip()
{
    if (QGuiApplication::platformName() == QLatin1String("offscreen")) {
        QSKIP("Offscreen Qt platform has no OpenGL context for QVTKOpenGLNativeWidget");
    }

    // A point (0,0,0) and another point directly behind it (0,5,0) along the
    // front (+Y) view axis; offset anchors make the pair project off-center so
    // z-buffer row orientation is exercised.
    PointCloudBuilder builder;
    builder.setOrigin({10.0, 20.0, 30.0});
    builder.setPoints({{0, 0, 0}, {0, 5, 0}, {10, 0, 0}, {0, 0, 10}});
    std::vector<float> intensity = {0, 1, 2, 3};
    builder.setScalar(QStringLiteral("intensity"), std::move(intensity));
    QString err;
    const PointCloudData::Ptr cloud = builder.build(&err);
    QVERIFY2(cloud != nullptr, qPrintable(err));

    Document doc;
    Layer layer = makeLayer(QStringLiteral("occlusion"), cloud);
    layer.pointSize = 8.0f;
    ColorConfig single;
    single.mode = ColorMode::Single;
    single.singleColor = {255, 0, 0};
    layer.color = single;
    const LayerId id = doc.addLayer(layer, true);
    QVERIFY(id != kInvalidLayerId);

    ViewportWidget w;
    w.resize(640, 480);
    w.setDocument(&doc);
    w.show();
    for (int i = 0; i < 40 && !w.isReady(); ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(20);
    }
    if (!w.isReady()) {
        w.hide();
        QSKIP("VTK OpenGL window not initialized in this environment (no GL context)");
    }
    for (int i = 0; i < 5; ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(20);
    }
    QWidget* native = nativeChild(w);
    QVERIFY(native != nullptr);

    w.setViewPreset(ViewportWidget::ViewPreset::Front);
    w.setOrthographic(true);
    w.fitAll();
    for (int i = 0; i < 3; ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(20);
    }

    const QImage frame = w.captureImage();
    QVERIFY(!frame.isNull());
    const double nw = native->width();
    const double nh = native->height();
    const double diag = std::sqrt(10.0 * 10.0 + 5.0 * 5.0 + 10.0 * 10.0);
    const double parallelScale = 0.5 * diag * 1.18 / std::min(1.0, nw / nh);
    const double ppx = nh / (2.0 * parallelScale);
    const QPointF expectedA(nw * 0.5 - 5.0 * ppx, nh * 0.5 + 5.0 * ppx);
    QPointF aPos;
    QVERIFY2(refineRedPoint(frame, expectedA, 25.0, aPos),
             "could not find rendered point A at expected screen location");

    // Hover updates cursor world position / point index and bottom-right label.
    w.setTool(ViewportWidget::Tool::Pick);
    QSignalSpy cursorSpy(&w, &ViewportWidget::cursorWorldPositionChanged);
    sendMouse(native, QEvent::MouseMove, aPos, Qt::NoButton, Qt::NoButton);
    for (int i = 0; i < 10 && cursorSpy.isEmpty(); ++i) {
        QCoreApplication::processEvents();
        QTest::qWait(10);
    }
    QVERIFY(!cursorSpy.isEmpty());
    QCOMPARE(cursorSpy.last().at(0).toBool(), true);
    QCOMPARE(cursorSpy.last().at(4).toLongLong(), qint64(id));
    QCOMPARE(cursorSpy.last().at(5).toLongLong(), qint64(0));
    QVERIFY(std::abs(cursorSpy.last().at(1).toDouble() - 10.0) < 0.05);
    QVERIFY(std::abs(cursorSpy.last().at(2).toDouble() - 20.0) < 0.05);
    QVERIFY(std::abs(cursorSpy.last().at(3).toDouble() - 30.0) < 0.05);
    QLabel* cursorLabel = w.findChild<QLabel*>(QStringLiteral("pcvCursorInfo"));
    QVERIFY(cursorLabel != nullptr);
    QVERIFY(cursorLabel->isVisible());
    QVERIFY(cursorLabel->text().contains(QStringLiteral("点 #0")));

    // Pick: of the two coincident points, the front one (index 0) is chosen.
    w.setTool(ViewportWidget::Tool::Pick);
    sendMouse(native, QEvent::MouseButtonPress, aPos, Qt::LeftButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseButtonRelease, aPos, Qt::LeftButton, Qt::NoButton);
    QCOMPARE(doc.selectedCount(id), size_t(1));
    QCOMPARE(doc.layer(id)->selected[0], quint8(1));
    QCOMPARE(doc.layer(id)->selected[1], quint8(0));
    doc.clearSelection(id);
    QCoreApplication::processEvents();

    // Rect selection without penetration: occluded point 1 must be excluded.
    const QPointF rectA = aPos - QPointF(14.0, 14.0);
    const QPointF rectB = aPos + QPointF(14.0, 14.0);
    w.setTool(ViewportWidget::Tool::RectSelect);
    sendMouse(native, QEvent::MouseButtonPress, rectA, Qt::LeftButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseMove, rectB, Qt::NoButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseButtonRelease, rectB, Qt::LeftButton, Qt::NoButton);
    QCOMPARE(doc.selectedCount(id), size_t(1));
    QCOMPARE(doc.layer(id)->selected[0], quint8(1));
    QCOMPARE(doc.layer(id)->selected[1], quint8(0));

    // With penetration enabled, both coincident points are selected.
    doc.clearSelection(id);
    w.setPenetrateSelection(true);
    sendMouse(native, QEvent::MouseButtonPress, rectA, Qt::LeftButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseMove, rectB, Qt::NoButton, Qt::LeftButton);
    sendMouse(native, QEvent::MouseButtonRelease, rectB, Qt::LeftButton, Qt::NoButton);
    QCOMPARE(doc.selectedCount(id), size_t(2));
    QCOMPARE(doc.layer(id)->selected[0], quint8(1));
    QCOMPARE(doc.layer(id)->selected[1], quint8(1));
    w.setPenetrateSelection(false);

    w.hide();
}

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    TestViewport tc;
    return QTest::qExec(&tc, argc, argv);
}

#include "test_viewport.moc"
