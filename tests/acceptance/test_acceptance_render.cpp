// Independent acceptance tests for viewport/render module (A3).
#include "pcv/core/document.h"
#include "pcv/core/point_cloud.h"
#include "pcv/platform/theme.h"
#include "pcv/render/viewport_widget.h"

#include <QApplication>
#include <QSignalSpy>
#include <QUndoStack>
#include <QtTest>

#include <cmath>
#include <vector>

using namespace pcv;
using namespace pcv::render;

namespace {

PointCloudData::Ptr makeGrid(int n, double spacing, double z = 0.0)
{
    PointCloudBuilder b;
    std::vector<Vec3d> world;
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j)
            world.push_back({i * spacing, j * spacing, z});
    b.setWorldPoints(world, true);
    std::vector<Color3u8> colors;
    std::vector<float> scalars;
    std::vector<qint32> labels;
    for (size_t i = 0; i < world.size(); ++i) {
        colors.push_back(Color3u8{quint8(i % 256), quint8((i * 5) % 256), quint8((i * 9) % 256)});
        scalars.push_back(float(i) * 0.25f);
        labels.push_back(qint32(i % 3));
    }
    b.setColors(colors);
    b.setScalar("intensity", scalars);
    b.setLabels("classification", labels, {{0, "地面"}, {1, "植被"}, {2, "建筑"}});
    return b.build();
}

bool boundsNear(const Bounds& a, const Bounds& b, double eps = 1e-6)
{
    return a.valid == b.valid && std::abs(a.min.x - b.min.x) <= eps &&
           std::abs(a.min.y - b.min.y) <= eps && std::abs(a.min.z - b.min.z) <= eps &&
           std::abs(a.max.x - b.max.x) <= eps && std::abs(a.max.y - b.max.y) <= eps &&
           std::abs(a.max.z - b.max.z) <= eps;
}

} // namespace

class TestAcceptanceRender : public QObject {
    Q_OBJECT

private slots:
    void initTestCase()
    {
        pcv::platform::ThemeManager::instance().applyTheme(pcv::platform::ThemeMode::Dark, qApp);
    }

    void viewportBasics()
    {
        Document doc;
        ViewportWidget vp;
        vp.resize(640, 480);
        vp.setDocument(&doc);
        QCOMPARE(vp.document(), &doc);

        QCOMPARE(vp.tool(), ViewportWidget::Tool::Browse);
        QVERIFY(!vp.penetrateSelection());
        vp.setPenetrateSelection(true);
        QVERIFY(vp.penetrateSelection());

        int toolChanges = 0;
        ViewportWidget::Tool lastTool = ViewportWidget::Tool::Browse;
        connect(&vp, &ViewportWidget::toolChanged, this,
                [&](ViewportWidget::Tool t) {
                    ++toolChanges;
                    lastTool = t;
                });
        const QList<ViewportWidget::Tool> tools = {
            ViewportWidget::Tool::Pick, ViewportWidget::Tool::RectSelect,
            ViewportWidget::Tool::LassoSelect, ViewportWidget::Tool::CropBox,
            ViewportWidget::Tool::Browse};
        for (auto t : tools) {
            vp.setTool(t);
            QCOMPARE(vp.tool(), t);
        }
        QCOMPARE(toolChanges, int(tools.size()));
        QCOMPARE(lastTool, ViewportWidget::Tool::Browse);

        // Empty document must not crash on any camera / crop operation.
        vp.show();
        QTest::qWait(50);
        vp.fitAll();
        vp.fitSelection();
        vp.cancelCropBox();
        QVERIFY(!vp.applyCrop(true));
        QVERIFY(!vp.applyCrop(false));
        QVERIFY(!vp.cropBox().isValid());
        QImage emptyShot = vp.captureImage(QSize(320, 220));
        if (!emptyShot.isNull())
            QCOMPARE(emptyShot.size(), QSize(320, 220));
        vp.hide();
    }

    void reactiveUpdatesAndCamera()
    {
        Document doc;
        ViewportWidget vp;
        vp.resize(800, 600);
        vp.setDocument(&doc);
        vp.show();
        QCoreApplication::processEvents();

        int cameraSignals = 0;
        connect(&vp, &ViewportWidget::cameraChanged, this, [&]() { ++cameraSignals; });

        Layer l1;
        l1.name = "L1";
        l1.data = makeGrid(8, 0.5);
        const LayerId id1 = doc.addLayer(l1);
        QVERIFY(id1 != kInvalidLayerId);

        Layer l2;
        l2.name = "L2";
        l2.data = makeGrid(6, 0.4, 1.0);
        l2.visible = false;
        const LayerId id2 = doc.addLayer(l2);
        QVERIFY(id2 != kInvalidLayerId);
        QTest::qWait(50);

        // Camera presets and projection toggles.
        for (auto preset :
             {ViewportWidget::ViewPreset::Top, ViewportWidget::ViewPreset::Bottom,
              ViewportWidget::ViewPreset::Front, ViewportWidget::ViewPreset::Back,
              ViewportWidget::ViewPreset::Left, ViewportWidget::ViewPreset::Right,
              ViewportWidget::ViewPreset::Iso}) {
            vp.setViewPreset(preset);
            QCoreApplication::processEvents();
        }
        vp.setOrthographic(true);
        QVERIFY(vp.isOrthographic());
        vp.setOrthographic(false);
        QVERIFY(!vp.isOrthographic());
        vp.fitAll();
        vp.fitLayer(id1);
        vp.fitLayer(id2);
        QCoreApplication::processEvents();
        QVERIFY(cameraSignals > 0);

        // Color modes and appearance updates must not crash.
        ColorConfig cfg;
        cfg.mode = ColorMode::Label;
        cfg.labelField = "classification";
        doc.setLayerColorConfig(id1, cfg);
        QCoreApplication::processEvents();
        cfg.mode = ColorMode::Scalar;
        cfg.scalarField = kElevationField;
        cfg.colormap = Colormap::Turbo;
        doc.setLayerColorConfig(id1, cfg);
        cfg.mode = ColorMode::Rgb;
        doc.setLayerColorConfig(id1, cfg);
        cfg.mode = ColorMode::Single;
        cfg.singleColor = Color3u8{200, 100, 50};
        doc.setLayerColorConfig(id1, cfg);
        doc.setLayerPointSize(id1, 5.0f);
        doc.setLayerOpacity(id1, 0.5f);
        doc.setLayerVisible(id2, true);
        QCoreApplication::processEvents();

        // Selection + preview transform + label hiding.
        doc.setSelectionIndices(id1, {0, 1, 2, 3, 4});
        QCOMPARE(doc.selectedCount(id1), size_t(5));
        vp.fitSelection();
        Mat4d m;
        m(0, 3) = 0.5;
        doc.setPreviewTransform(id1, &m);
        QCoreApplication::processEvents();
        doc.setPreviewTransform(id1, nullptr);
        doc.setLayerHiddenLabels(id1, {1});
        QTest::qWait(30);

        QImage shot = vp.captureImage(QSize(400, 300));
        if (vp.isReady())
            QVERIFY2(!shot.isNull(), "isReady() is true but captureImage returned null");
        if (!shot.isNull())
            QCOMPARE(shot.size(), QSize(400, 300));

        // Removing the active layer must keep the viewport alive.
        doc.removeLayer(id1);
        QCoreApplication::processEvents();
        vp.fitAll();
        QVERIFY(vp.document() == &doc);
        vp.hide();
    }

    void cropBoxAndApply()
    {
        Document doc;
        ViewportWidget vp;
        vp.resize(700, 520);
        vp.setDocument(&doc);
        vp.show();
        QCoreApplication::processEvents();

        Layer l;
        l.name = "Grid";
        l.data = makeGrid(5, 1.0); // 25 points, x,y in [0,4], z=0
        const LayerId id = doc.addLayer(l);
        QVERIFY(id != kInvalidLayerId);
        QCOMPARE(doc.layer(id)->data->size(), size_t(25));

        int regionSignals = 0;
        Bounds lastBox;
        qint64 lastInside = -1, lastTotal = -1;
        connect(&vp, &ViewportWidget::cropRegionChanged, this,
                [&](const Bounds& box, qint64 inside, qint64 total) {
                    ++regionSignals;
                    lastBox = box;
                    lastInside = inside;
                    lastTotal = total;
                });

        Bounds box;
        box.valid = true;
        box.min = {1.0, 1.0, -1.0};
        box.max = {3.0, 3.0, 1.0};
        vp.setTool(ViewportWidget::Tool::CropBox);
        vp.setCropBox(box);
        QCoreApplication::processEvents();
        QVERIFY(vp.cropBox().isValid());
        QVERIFY2(boundsNear(vp.cropBox(), box),
                 "setCropBox must keep the provided world-space box");
        QVERIFY(regionSignals > 0);
        QVERIFY(boundsNear(lastBox, box));
        QCOMPARE(lastInside, qint64(9)); // 3x3 points inside [1,3]x[1,3]
        QCOMPARE(lastTotal, qint64(25));

        QVERIFY(vp.applyCrop(true));
        QCOMPARE(doc.layerCount(), 2);
        QCOMPARE(doc.layer(id)->visible, false);
        const Layer* result = doc.layer(doc.activeLayerId());
        QVERIFY(result != nullptr);
        QVERIFY(result->id != id);
        QCOMPARE(result->data->size(), size_t(9));
        QCOMPARE(result->kind, LayerKind::Cropped);
        QVERIFY(result->name.contains("裁剪"));
        for (size_t i = 0; i < result->data->size(); ++i) {
            const Vec3d p = result->data->worldPoint(i);
            QVERIFY(p.x >= 1.0 - 1e-6 && p.x <= 3.0 + 1e-6);
            QVERIFY(p.y >= 1.0 - 1e-6 && p.y <= 3.0 + 1e-6);
        }

        // Undo/redo through Document remains consistent while viewport is attached.
        doc.undoStack()->undo();
        QCoreApplication::processEvents();
        QCOMPARE(doc.layerCount(), 1);
        QCOMPARE(doc.layer(id)->visible, true);
        doc.undoStack()->redo();
        QCoreApplication::processEvents();
        QCOMPARE(doc.layerCount(), 2);

        // Keep-outside crop on the original layer after undoing again.
        doc.undoStack()->undo();
        doc.setActiveLayer(id);
        vp.setCropBox(box);
        QVERIFY(vp.applyCrop(false));
        QCOMPARE(doc.layerCount(), 2);
        const Layer* outside = doc.layer(doc.activeLayerId());
        QVERIFY(outside != nullptr && outside->id != id);
        QCOMPARE(outside->data->size(), size_t(16));

        vp.cancelCropBox();
        QCoreApplication::processEvents();
        vp.hide();
    }

    void themeFollowAndCapture()
    {
        Document doc;
        ViewportWidget vp;
        vp.resize(640, 480);
        vp.setDocument(&doc);
        Layer l;
        l.name = "Themed";
        l.data = makeGrid(5, 1.0);
        ColorConfig cfg;
        cfg.mode = ColorMode::Scalar;
        cfg.scalarField = kElevationField;
        l.color = cfg;
        doc.addLayer(l);
        vp.show();
        QCoreApplication::processEvents();

        vp.setTheme(true);
        vp.setTheme(false);
        QCoreApplication::processEvents();
        pcv::platform::ThemeManager::instance().applyTheme(pcv::platform::ThemeMode::Light, qApp);
        QTest::qWait(30);
        pcv::platform::ThemeManager::instance().applyTheme(pcv::platform::ThemeMode::Dark, qApp);
        QTest::qWait(30);

        QImage shot = vp.captureImage(QSize(320, 240));
        if (!shot.isNull())
            QCOMPARE(shot.size(), QSize(320, 240));
        vp.hide();
    }
};

QTEST_MAIN(TestAcceptanceRender)
#include "test_acceptance_render.moc"
