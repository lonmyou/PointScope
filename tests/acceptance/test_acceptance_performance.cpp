// Independent 5M-point performance baseline / acceptance checks.
//
// The hard assertions here are intentionally generous so the test is stable on
// busy CI machines and software OpenGL (llvmpipe). Measured timings are printed
// with qInfo() so they can be recorded in docs/TEST_REPORT.md. The interactive
// target (>=30 FPS on reference hardware OpenGL) requires a real GPU and is
// measured separately with the GUI screenshot run.
#include "pcv/core/document.h"
#include "pcv/core/point_cloud.h"
#include "pcv/io/cloud_io.h"
#include "pcv/render/viewport_widget.h"

#include <QApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QTemporaryDir>
#include <QtTest>

#include <cmath>
#include <vector>

using namespace pcv;
using namespace pcv::render;

namespace {

constexpr size_t kPointCount = 5000000;

PointCloudData::Ptr makeFiveMillionCloud(const std::vector<float>& scalars)
{
    const int w = 2500;
    const int h = 2000; // 5,000,000 points
    std::vector<Vec3d> world;
    world.reserve(kPointCount);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            // Gently undulating terrain so elevation/scalar coloring is meaningful.
            const double px = static_cast<double>(x) * 0.02;
            const double py = static_cast<double>(y) * 0.02;
            const double pz = 0.25 * std::sin(px * 1.7) * std::cos(py * 1.3);
            world.push_back(Vec3d{px, py, pz});
        }
    }
    PointCloudBuilder b;
    b.setWorldPoints(world, true);
    b.setScalar("intensity", scalars);
    QString err;
    PointCloudData::Ptr data = b.build(&err);
    if (!data) {
        qWarning() << "build failed:" << err;
    }
    return data;
}

} // namespace

class TestAcceptancePerformance : public QObject {
    Q_OBJECT

private slots:
    void load5mBinaryPcd()
    {
        QTemporaryDir dir;
        QVERIFY(dir.isValid());
        const QString path = dir.filePath(QStringLiteral("cloud5m.pcd"));

        std::vector<float> scalars(kPointCount);
        for (size_t i = 0; i < kPointCount; ++i)
            scalars[i] = static_cast<float>((i % 4096) * 0.01);

        QElapsedTimer t;
        t.start();
        const PointCloudData::Ptr data = makeFiveMillionCloud(scalars);
        const qint64 buildMs = t.elapsed();
        QVERIFY(data != nullptr);
        QCOMPARE(data->size(), kPointCount);

        QString err;
        t.restart();
        QVERIFY2(io::CloudIO::save(path, *data, &err), qPrintable(err));
        const qint64 saveMs = t.elapsed();

        t.restart();
        const io::LoadResult loaded = io::CloudIO::load(path);
        const qint64 loadMs = t.elapsed();
        QVERIFY2(loaded.ok(), qPrintable(loaded.error));
        QCOMPARE(loaded.data->size(), kPointCount);
        QVERIFY(loaded.data->hasScalar(QStringLiteral("intensity")));
        qInfo().noquote() << QStringLiteral("PERF 5M: build=%1ms save_binary_pcd=%2ms load_binary_pcd=%3ms "
                                           "(file %4 MB)")
                                 .arg(buildMs)
                                 .arg(saveMs)
                                 .arg(loadMs)
                                 .arg(QFileInfo(path).size() / (1024 * 1024));

        // Generous upper bounds for offscreen/CI; expected values are far lower.
        QVERIFY2(loadMs < 20000, "5M binary PCD load exceeded 20s");
    }

    void viewportSelection5m()
    {
        std::vector<float> scalars(kPointCount);
        for (size_t i = 0; i < kPointCount; ++i)
            scalars[i] = static_cast<float>(i % 4096);
        const PointCloudData::Ptr data = makeFiveMillionCloud(scalars);
        QVERIFY(data != nullptr);

        Document doc;
        Layer layer;
        layer.name = QStringLiteral("5M 性能测试");
        layer.kind = LayerKind::Imported;
        layer.data = data;
        layer.color.mode = ColorMode::Scalar;
        layer.color.scalarField = QString::fromLatin1(kElevationField);
        layer.pointSize = 1.0f;
        const LayerId id = doc.addLayer(layer, true);
        QVERIFY(id != kInvalidLayerId);

        ViewportWidget vp;
        vp.resize(960, 640);
        vp.setDocument(&doc);
        vp.show();
        QCoreApplication::processEvents();

        QElapsedTimer t;
        t.start();
        vp.fitAll();
        QCoreApplication::processEvents();
        const qint64 firstSyncMs = t.elapsed();

        // Camera orbit updates must not rebuild geometry or take long.
        t.restart();
        for (int i = 0; i < 12; ++i) {
            vp.setViewPreset(static_cast<ViewportWidget::ViewPreset>(i % 7));
            QCoreApplication::processEvents();
        }
        const qint64 presetMs = t.elapsed();

        // Rectangle selection in penetrate mode around the center (about 10% x 10%).
        vp.setViewPreset(ViewportWidget::ViewPreset::Top);
        vp.fitAll();
        vp.setPenetrateSelection(true);
        vp.setTool(ViewportWidget::Tool::RectSelect);
        QCoreApplication::processEvents();
        QWidget* native = vp.findChild<QWidget*>(QStringLiteral("pcvViewportNative"));
        QVERIFY2(native != nullptr, "native VTK viewport child not found");
        const QPointF c(native->width() * 0.5, native->height() * 0.5);
        const QPointF p0 = c - QPointF(30, 30);
        const QPointF p1 = c + QPointF(30, 30);
        auto sendMouse = [native](QEvent::Type type, const QPointF& pos, Qt::MouseButton button,
                                  Qt::MouseButtons buttons) {
            QMouseEvent ev(type, pos, native->mapToGlobal(pos.toPoint()), button, buttons,
                           Qt::NoModifier);
            QCoreApplication::sendEvent(native, &ev);
            QCoreApplication::processEvents();
        };
        t.restart();
        sendMouse(QEvent::MouseButtonPress, p0, Qt::LeftButton, Qt::LeftButton);
        sendMouse(QEvent::MouseMove, c, Qt::NoButton, Qt::LeftButton);
        sendMouse(QEvent::MouseButtonRelease, p1, Qt::LeftButton, Qt::NoButton);
        QCoreApplication::processEvents();
        const qint64 selectMs = t.elapsed();
        const size_t selected = doc.selectedCount(id);

        // Scene panel/list updates trigger cheap selection accounting.
        t.restart();
        doc.invertSelection(id);
        QCoreApplication::processEvents();
        const qint64 invertMs = t.elapsed();
        doc.clearSelection(id);
        QCoreApplication::processEvents();

        const QImage shot = vp.captureImage(QSize(320, 200));
        qInfo().noquote()
            << QStringLiteral("PERF 5M: first_scene_sync=%1ms presets=%2ms rect_select=%3ms "
                              "(selected %4 / %5) invert=%6ms capture=%7")
                   .arg(firstSyncMs)
                   .arg(presetMs)
                   .arg(selectMs)
                   .arg(selected)
                   .arg(kPointCount)
                   .arg(invertMs)
                   .arg(shot.isNull() ? QStringLiteral("null(no GL)") : QStringLiteral("ok"));

        QVERIFY2(selected > 0 && selected < kPointCount, "center rectangle selection should hit a subset");
        vp.hide();
        QVERIFY2(selectMs < 20000, "5M rectangle selection exceeded 20s");
        QVERIFY2(firstSyncMs < 30000, "5M first viewport sync exceeded 30s");
        QVERIFY2(invertMs < 20000, "5M invert selection exceeded 20s");
    }
};

QTEST_MAIN(TestAcceptancePerformance)
#include "test_acceptance_performance.moc"
