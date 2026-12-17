// Independent acceptance tests for the frozen IO contract (A2).
#include "pcv/core/point_cloud.h"
#include "pcv/io/cloud_io.h"

#include <QDir>
#include <QFile>
#include <QTemporaryDir>
#include <QtTest>

#include <cmath>
#include <vector>

using namespace pcv;
using namespace pcv::io;

namespace {

QString fixtureDir()
{
    QString root = qEnvironmentVariable("PCV_SOURCE_DIR");
    if (root.isEmpty())
        root = QDir::currentPath();
    return QDir(root).filePath("tests/fixtures/files");
}

QString fixture(const QString& name)
{
    return QDir(fixtureDir()).filePath(name);
}

bool near(double a, double b, double eps = 1e-4)
{
    return std::abs(a - b) <= eps;
}

bool nearPoint(const Vec3d& p, double x, double y, double z, double eps = 1e-4)
{
    return near(p.x, x, eps) && near(p.y, y, eps) && near(p.z, z, eps);
}

const std::vector<Vec3d> kP4 = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
const std::vector<Color3u8> kC4 = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}, {255, 255, 0}};
const std::vector<float> kI4 = {0, 10, 20, 30};
const std::vector<qint32> kCls4 = {2, 5, 6, 6};

void verifyP4(const PointCloudData& data, bool expectColors, bool expectIntensity,
              bool expectClassification, bool expectNormals = false)
{
    QCOMPARE(data.size(), size_t(4));
    for (size_t i = 0; i < 4; ++i) {
        QVERIFY2(nearPoint(data.worldPoint(i), kP4[i].x, kP4[i].y, kP4[i].z),
                 qPrintable(QString("point %1 mismatch: %2 %3 %4")
                                .arg(i)
                                .arg(data.worldPoint(i).x, 0, 'f', 5)
                                .arg(data.worldPoint(i).y, 0, 'f', 5)
                                .arg(data.worldPoint(i).z, 0, 'f', 5)));
    }
    if (expectColors) {
        QVERIFY(data.hasColors());
        QCOMPARE(data.colors().size(), size_t(4));
        for (size_t i = 0; i < 4; ++i) {
            QCOMPARE(int(data.colors()[i].r), int(kC4[i].r));
            QCOMPARE(int(data.colors()[i].g), int(kC4[i].g));
            QCOMPARE(int(data.colors()[i].b), int(kC4[i].b));
        }
    }
    if (expectIntensity) {
        QVERIFY(data.hasScalar("intensity"));
        QCOMPARE(data.scalars("intensity").size(), size_t(4));
        for (size_t i = 0; i < 4; ++i)
            QVERIFY(near(data.scalars("intensity")[i], kI4[i], 1e-4));
    }
    if (expectClassification) {
        QVERIFY(data.hasLabels("classification"));
        QCOMPARE(data.labels("classification").size(), size_t(4));
        for (size_t i = 0; i < 4; ++i)
            QCOMPARE(data.labels("classification")[i], kCls4[i]);
    }
    if (expectNormals) {
        QVERIFY(data.hasNormals());
        QCOMPARE(data.normals().size(), size_t(4));
        for (size_t i = 0; i < 4; ++i) {
            QVERIFY(near(data.normals()[i].x, 0.0f, 1e-4));
            QVERIFY(near(data.normals()[i].y, 0.0f, 1e-4));
            QVERIFY(near(data.normals()[i].z, 1.0f, 1e-4));
        }
    }
}

} // namespace

class TestAcceptanceIo : public QObject {
    Q_OBJECT

private slots:
    void formatAndFilters()
    {
        QCOMPARE(formatFromPath("/a/b/Cloud.PCD"), FileFormat::Pcd);
        QCOMPARE(formatFromPath("cloud.ply"), FileFormat::Ply);
        QCOMPARE(formatFromPath("cloud.csv"), FileFormat::Csv);
        QCOMPARE(formatFromPath("cloud.xyz"), FileFormat::Xyz);
        QCOMPARE(formatFromPath("cloud.txt"), FileFormat::Xyz);
        QCOMPARE(formatFromPath("cloud.las"), FileFormat::Las);
        QCOMPARE(formatFromPath("cloud.LAZ"), FileFormat::Laz);
        QCOMPARE(formatFromPath("cloud.unknown"), FileFormat::Unknown);
        QVERIFY(!formatName(FileFormat::Laz).isEmpty());
        const QStringList imp = importNameFilters();
        QVERIFY(!imp.isEmpty());
        QVERIFY(imp.join(" ").contains("*.pcd"));
        QVERIFY(imp.join(" ").contains("*.laz"));
        const QStringList exp = exportNameFilters();
        QVERIFY(!exp.isEmpty());
        QVERIFY(exp.join(" ").contains("*.ply"));
    }

    void pcdFormats()
    {
        LoadResult r = CloudIO::load(fixture("pcd_ascii.pcd"));
        QVERIFY2(r.ok(), qPrintable(r.error));
        verifyP4(*r.data, false, true, false);

        r = CloudIO::load(fixture("pcd_binary.pcd"));
        QVERIFY2(r.ok(), qPrintable(r.error));
        verifyP4(*r.data, true, false, false);

        r = CloudIO::load(fixture("pcd_binary_compressed.pcd"));
        QVERIFY2(r.ok(), qPrintable(r.error));
        verifyP4(*r.data, false, true, false);
    }

    void pcdLargeCoordinates()
    {
        LoadResult r = CloudIO::load(fixture("pcd_large_coords.pcd"));
        QVERIFY2(r.ok(), qPrintable(r.error));
        QCOMPARE(r.data->size(), size_t(3));
        const double ox = 500000.125, oy = 4100000.25, oz = 120.5;
        QVERIFY2(nearPoint(r.data->worldPoint(0), ox, oy, oz, 5e-3),
                 qPrintable(QString("p0 %1 %2 %3")
                                .arg(r.data->worldPoint(0).x, 0, 'f', 4)
                                .arg(r.data->worldPoint(0).y, 0, 'f', 4)
                                .arg(r.data->worldPoint(0).z, 0, 'f', 4)));
        QVERIFY(nearPoint(r.data->worldPoint(1), ox + 1.0, oy + 2.0, oz + 0.5, 5e-3));
        QVERIFY(nearPoint(r.data->worldPoint(2), ox - 3.5, oy + 0.25, oz + 3.0, 5e-3));
        // Origin offset must be used (local coordinates should be small relative to world).
        QVERIFY(std::abs(r.data->origin().x) > 100000.0 || std::abs(r.data->origin().y) > 100000.0);
    }

    void plyFormats()
    {
        LoadResult r = CloudIO::load(fixture("ply_ascii.ply"));
        QVERIFY2(r.ok(), qPrintable(r.error));
        verifyP4(*r.data, true, true, true);
        QVERIFY(!r.data->hasScalar("confidence"));
        QVERIFY(!r.data->hasNormals());

        for (const QString& name : {QString("ply_binary_le.ply"), QString("ply_binary_be.ply")}) {
            r = CloudIO::load(fixture(name));
            QVERIFY2(r.ok(), qPrintable(name + ": " + r.error));
            verifyP4(*r.data, true, true, true, true);
            QVERIFY2(r.data->hasScalar("confidence"), qPrintable(name));
            const auto& conf = r.data->scalars("confidence");
            QCOMPARE(conf.size(), size_t(4));
            QVERIFY(near(conf[0], 0.5, 1e-6));
            QVERIFY(near(conf[3], 1.25, 1e-6));
        }
    }

    void csvPreviewAndLoad()
    {
        QString err;
        CsvPreview pv = CloudIO::previewCsv(fixture("points_header.csv"), &err);
        QVERIFY2(err.isEmpty(), qPrintable(err));
        QCOMPARE(pv.delimiter, QString(","));
        QVERIFY(pv.hasHeader);
        QCOMPARE(pv.columns,
                 QStringList({"x", "y", "z", "r", "g", "b", "intensity", "classification"}));
        QCOMPARE(pv.sampleRowCount, 4);

        LoadResult r = CloudIO::load(fixture("points_header.csv"));
        QVERIFY2(r.ok(), qPrintable(r.error));
        verifyP4(*r.data, true, true, true);

        // Explicit mapping (columns permuted and subset).
        QTemporaryDir tmp;
        QVERIFY(tmp.isValid());
        const QString path = tmp.filePath("mapped.csv");
        QFile f(path);
        QVERIFY(f.open(QIODevice::WriteOnly | QIODevice::Text));
        f.write("z,y,x,intensity\n1,2,3,9\n4,5,6,8\n");
        f.close();
        LoadOptions opts;
        opts.csv.delimiter = ",";
        opts.csv.hasHeader = true;
        opts.csv.xColumn = 2;
        opts.csv.yColumn = 1;
        opts.csv.zColumn = 0;
        opts.csv.intensityColumn = 3;
        r = CloudIO::load(path, opts);
        QVERIFY2(r.ok(), qPrintable(r.error));
        QCOMPARE(r.data->size(), size_t(2));
        QVERIFY(nearPoint(r.data->worldPoint(0), 3, 2, 1));
        QVERIFY(nearPoint(r.data->worldPoint(1), 6, 5, 4));
        QVERIFY(near(r.data->scalars("intensity")[1], 8.0f, 1e-6));
    }

    void csvSemicolonNoHeaderAndXyz()
    {
        QString err;
        CsvPreview pv = CloudIO::previewCsv(fixture("points_semicolon_noheader.csv"), &err);
        QVERIFY2(err.isEmpty(), qPrintable(err));
        QCOMPARE(pv.delimiter, QString(";"));
        QVERIFY(!pv.hasHeader);
        QCOMPARE(pv.columns.size(), 3);
        QCOMPARE(pv.sampleRowCount, 5);

        LoadResult r = CloudIO::load(fixture("points_semicolon_noheader.csv"));
        QVERIFY2(r.ok(), qPrintable(r.error));
        QCOMPARE(r.data->size(), size_t(5));
        QVERIFY(nearPoint(r.data->worldPoint(0), 0, 0, 0));
        QVERIFY(nearPoint(r.data->worldPoint(1), 2, 0, 0));
        QVERIFY(nearPoint(r.data->worldPoint(2), 2, 3, 0));
        QVERIFY(nearPoint(r.data->worldPoint(3), 0, 3, 0));
        QVERIFY(nearPoint(r.data->worldPoint(4), 0, 0, 4));

        // Tab-delimited TXT with header, mapping case-insensitive + intensity.
        pv = CloudIO::previewCsv(fixture("points_tab_header.txt"), &err);
        QVERIFY2(err.isEmpty(), qPrintable(err));
        QCOMPARE(pv.delimiter, QString("\t"));
        QVERIFY(pv.hasHeader);
        r = CloudIO::load(fixture("points_tab_header.txt"));
        QVERIFY2(r.ok(), qPrintable(r.error));
        QCOMPARE(r.data->size(), size_t(2));
        QVERIFY(nearPoint(r.data->worldPoint(0), 1.5, -2.5, 3.5));
        QVERIFY(nearPoint(r.data->worldPoint(1), -1.0, 0.0, 2.0));
        QVERIFY(r.data->hasScalar("intensity"));
        QVERIFY(near(r.data->scalars("intensity")[0], 42.0f, 1e-5));
        QVERIFY(near(r.data->scalars("intensity")[1], 7.0f, 1e-5));

        r = CloudIO::load(fixture("points.xyz"));
        QVERIFY2(r.ok(), qPrintable(r.error));
        QCOMPARE(r.data->size(), size_t(5));
        QVERIFY(nearPoint(r.data->worldPoint(0), 0, 0, 0));
        QVERIFY(nearPoint(r.data->worldPoint(4), 2, 2, 2));
    }

    void lasAndLaz()
    {
        for (const QString& name : {QString("points.las"), QString("points.laz")}) {
            LoadResult r = CloudIO::load(fixture(name));
            QVERIFY2(r.ok(), qPrintable(name + ": " + r.error));
            const auto& d = *r.data;
            QCOMPARE(d.size(), size_t(5));
            QVERIFY2(nearPoint(d.worldPoint(0), 1000.125, 2000.25, 50.5, 2e-3),
                     qPrintable(QString("%1 p0: %2 %3 %4")
                                    .arg(name)
                                    .arg(d.worldPoint(0).x, 0, 'f', 4)
                                    .arg(d.worldPoint(0).y, 0, 'f', 4)
                                    .arg(d.worldPoint(0).z, 0, 'f', 4)));
            QVERIFY(nearPoint(d.worldPoint(3), 1000.375, 2000.5, 52.0, 2e-3));
            QVERIFY(nearPoint(d.worldPoint(4), 1002.0, 2002.0, 49.0, 2e-3));
            QVERIFY(d.hasColors());
            QVERIFY(d.hasScalar("intensity"));
            QVERIFY(d.hasLabels("classification"));
            QVERIFY(d.scalars("intensity").size() == 5);
            QVERIFY(near(d.scalars("intensity")[0], 100.0f, 1e-3));
            QVERIFY(near(d.scalars("intensity")[4], 500.0f, 1e-3));
            const auto& cls = d.labels("classification");
            QCOMPARE(cls.size(), size_t(5));
            const std::vector<qint32> expectedCls = {2, 5, 6, 6, 2};
            for (size_t i = 0; i < 5; ++i)
                QCOMPARE(cls[i], expectedCls[i]);
            // Color check: fixture stores full-intensity channels as 65535,
            // which maps to 255 after 16->8 bit normalization.
            QCOMPARE(int(d.colors()[0].r), 255);
            QCOMPARE(int(d.colors()[0].g), 0);
            QCOMPARE(int(d.colors()[1].r), 255);
            QCOMPARE(int(d.colors()[1].g), 0);
            QCOMPARE(int(d.colors()[2].g), 255);
            QCOMPARE(int(d.colors()[3].b), 255);
            QCOMPARE(int(d.colors()[4].r), 255);
            QCOMPARE(int(d.colors()[4].g), 255);
            QCOMPARE(int(d.colors()[4].b), 255);
        }
    }

    void exportRoundTrips()
    {
        QTemporaryDir tmp;
        QVERIFY(tmp.isValid());

        // Rich cloud for PLY/PCD.
        PointCloudBuilder b;
        b.setWorldPoints({{10.25, -3.5, 7.75}, {11.0, -2.0, 8.5}, {12.5, 0.25, 9.125}}, true);
        b.setNormals({Vec3f{0, 0, 1}, Vec3f{0, 1, 0}, Vec3f{1, 0, 0}});
        b.setColors({Color3u8{10, 20, 30}, Color3u8{40, 50, 60}, Color3u8{70, 80, 90}});
        b.setScalar("intensity", {1.5f, 2.5f, 3.5f});
        b.setScalar("temperature", {20.0f, 21.5f, 22.0f});
        b.setLabels("classification", {2, 6, 5});
        QString err;
        auto rich = b.build(&err);
        QVERIFY2(rich != nullptr, qPrintable(err));

        // PLY round trip (points, normals, colors, scalars, labels).
        {
            const QString path = tmp.filePath("rich.ply");
            QVERIFY2(CloudIO::save(path, *rich, &err), qPrintable(err));
            LoadResult r = CloudIO::load(path);
            QVERIFY2(r.ok(), qPrintable(r.error));
            const auto& d = *r.data;
            QCOMPARE(d.size(), size_t(3));
            for (size_t i = 0; i < 3; ++i)
                QVERIFY(nearPoint(d.worldPoint(i), rich->worldPoint(i).x, rich->worldPoint(i).y,
                                  rich->worldPoint(i).z));
            QVERIFY(d.hasNormals());
            QVERIFY(d.hasColors());
            QVERIFY(d.hasScalar("intensity"));
            QVERIFY(d.hasScalar("temperature"));
            QVERIFY(d.hasLabels("classification"));
            QVERIFY(near(d.scalars("temperature")[1], 21.5f, 1e-5));
            QCOMPARE(d.labels("classification")[1], qint32(6));
            QCOMPARE(int(d.colors()[2].b), 90);
        }

        // PCD round trip (points, normals, colors, scalar fields; labels are not part of PCD).
        {
            const QString path = tmp.filePath("rich.pcd");
            QVERIFY2(CloudIO::save(path, *rich, &err), qPrintable(err));
            LoadResult r = CloudIO::load(path);
            QVERIFY2(r.ok(), qPrintable(r.error));
            const auto& d = *r.data;
            QCOMPARE(d.size(), size_t(3));
            QVERIFY(nearPoint(d.worldPoint(2), 12.5, 0.25, 9.125, 1e-4));
            QVERIFY(d.hasNormals());
            QVERIFY(d.hasColors());
            QVERIFY(d.hasScalar("intensity"));
            QVERIFY(near(d.scalars("intensity")[2], 3.5f, 1e-5));
            QCOMPARE(int(d.colors()[0].r), 10);
        }

        // CSV round trip for fields the CSV loader maps (colors/intensity/classification).
        PointCloudBuilder cb;
        cb.setWorldPoints({{1.0, 2.0, 3.0}, {4.5, 5.5, 6.5}});
        cb.setColors({Color3u8{1, 2, 3}, Color3u8{250, 128, 64}});
        cb.setScalar("intensity", {11.0f, 22.0f});
        cb.setLabels("classification", {2, 6});
        auto csvCloud = cb.build(&err);
        QVERIFY(csvCloud != nullptr);
        {
            const QString path = tmp.filePath("cloud.csv");
            QVERIFY2(CloudIO::save(path, *csvCloud, &err), qPrintable(err));
            LoadResult r = CloudIO::load(path);
            QVERIFY2(r.ok(), qPrintable(r.error));
            const auto& d = *r.data;
            QCOMPARE(d.size(), size_t(2));
            QVERIFY(nearPoint(d.worldPoint(1), 4.5, 5.5, 6.5));
            QVERIFY(d.hasColors());
            QCOMPARE(int(d.colors()[1].g), 128);
            QVERIFY(near(d.scalars("intensity")[0], 11.0f, 1e-5));
            QCOMPARE(d.labels("classification")[1], qint32(6));
            // Check exported header contains expected columns.
            QFile f(path);
            QVERIFY(f.open(QIODevice::ReadOnly | QIODevice::Text));
            const QString header = QString::fromUtf8(f.readLine()).trimmed();
            QVERIFY2(header.contains("x") && header.contains("y") && header.contains("z"),
                     qPrintable(header));
            QVERIFY2(header.contains("r") && header.contains("g") && header.contains("b"),
                     qPrintable(header));
            QVERIFY2(header.contains("intensity") && header.contains("classification"),
                     qPrintable(header));
        }

        // XYZ round trip.
        {
            const QString path = tmp.filePath("cloud.xyz");
            QVERIFY2(CloudIO::save(path, *csvCloud, &err), qPrintable(err));
            LoadResult r = CloudIO::load(path);
            QVERIFY2(r.ok(), qPrintable(r.error));
            QCOMPARE(r.data->size(), size_t(2));
            QVERIFY(nearPoint(r.data->worldPoint(1), 4.5, 5.5, 6.5));
        }

        // LAS / LAZ round trip incl. compression flag.
        PointCloudBuilder lb;
        lb.setWorldPoints({{1000.25, 2000.5, 50.0}, {1001.75, 2001.25, 51.5}, {1002.0, 2002.0, 49.25}});
        lb.setColors({Color3u8{255, 0, 0}, Color3u8{0, 255, 0}, Color3u8{0, 0, 255}});
        lb.setScalar("intensity", {100, 2000, 65535});
        lb.setLabels("classification", {2, 6, 5});
        auto lasCloud = lb.build(&err);
        QVERIFY(lasCloud != nullptr);
        for (const QString& name : {QString("out.las"), QString("out.laz")}) {
            const QString path = tmp.filePath(name);
            QVERIFY2(CloudIO::save(path, *lasCloud, &err), qPrintable(err));
            QFile f(path);
            QVERIFY(f.open(QIODevice::ReadOnly));
            const QByteArray raw = f.readAll();
            QVERIFY(raw.size() > 227);
            QCOMPARE(raw.left(4), QByteArray("LASF"));
            const quint8 fmt = static_cast<quint8>(raw.at(104));
            if (name.endsWith(".laz"))
                QVERIFY2((fmt & 0x80) != 0, "LAZ output is not marked compressed");
            else
                QVERIFY2((fmt & 0x80) == 0, "LAS output must not be compressed");
            LoadResult r = CloudIO::load(path);
            QVERIFY2(r.ok(), qPrintable(name + ": " + r.error));
            const auto& d = *r.data;
            QCOMPARE(d.size(), size_t(3));
            QVERIFY(nearPoint(d.worldPoint(0), 1000.25, 2000.5, 50.0, 1e-2));
            QVERIFY(nearPoint(d.worldPoint(2), 1002.0, 2002.0, 49.25, 1e-2));
            QVERIFY(d.hasColors());
            QCOMPARE(int(d.colors()[1].g), 255);
            QVERIFY(d.hasScalar("intensity"));
            QVERIFY(near(d.scalars("intensity")[1], 2000.0f, 2.0));
            QVERIFY(d.hasLabels("classification"));
            QCOMPARE(d.labels("classification")[1], qint32(6));
        }
    }

    void progressCancelAndErrors()
    {
        int progressCalls = 0;
        float last = -1.0f;
        bool monotonic = true;
        LoadResult r = CloudIO::load(
            fixture("points_header.csv"), {},
            [&](float f, const QString&) {
                ++progressCalls;
                if (f + 1e-6f < last)
                    monotonic = false;
                last = f;
            },
            {});
        QVERIFY2(r.ok(), qPrintable(r.error));
        QVERIFY(progressCalls > 0);
        QVERIFY(monotonic);

        r = CloudIO::load(fixture("pcd_ascii.pcd"), {}, {}, []() { return true; });
        QVERIFY(r.canceled);
        QVERIFY(r.data == nullptr);
        QVERIFY(!r.ok());

        QString err;
        LoadResult missing = CloudIO::load(fixture("does_not_exist.pcd"));
        QVERIFY(!missing.ok());
        QVERIFY(!missing.error.isEmpty());
        QVERIFY(missing.data == nullptr);

        QTemporaryDir tmp;
        QVERIFY(tmp.isValid());
        const QString unknown = tmp.filePath("file.foo");
        QFile uf(unknown);
        QVERIFY(uf.open(QIODevice::WriteOnly));
        uf.write("hello");
        uf.close();
        LoadResult unknownRes = CloudIO::load(unknown);
        QVERIFY(!unknownRes.ok());
        QVERIFY(!unknownRes.error.isEmpty());

        const QString broken = tmp.filePath("broken.pcd");
        QFile bf(broken);
        QVERIFY(bf.open(QIODevice::WriteOnly));
        bf.write("VERSION 0.7\nFIELDS x y z\nDATA binary\nbroken");
        bf.close();
        LoadResult brokenRes = CloudIO::load(broken);
        QVERIFY(!brokenRes.ok());
        QVERIFY(!brokenRes.error.isEmpty());

        PointCloudBuilder pb;
        pb.setPoints({Vec3f{0, 0, 0}});
        auto cloud = pb.build();
        QVERIFY(!CloudIO::save(tmp.filePath("out.foo"), *cloud, &err));
        QVERIFY(!err.isEmpty());

        // Save cancellation: if the implementation returns false, the error must be non-empty;
        // a successful fast completion on tiny data is also acceptable.
        err.clear();
        const bool saved = CloudIO::save(tmp.filePath("cancel.ply"), *cloud, &err, {},
                                         []() { return true; });
        if (!saved)
            QVERIFY(!err.isEmpty());

        err.clear();
        CsvPreview pv = CloudIO::previewCsv(fixture("does_not_exist.csv"), &err);
        QVERIFY(!err.isEmpty());
        QVERIFY(pv.columns.isEmpty());
    }
};

QTEST_GUILESS_MAIN(TestAcceptanceIo)
#include "test_acceptance_io.moc"
