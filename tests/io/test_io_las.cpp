#include <QtTest>

#include "pcv/core/point_cloud.h"
#include "pcv/io/cloud_io.h"

#include <QFile>
#include <QTemporaryDir>

#include <cmath>
#include <cstring>
#include <vector>

using namespace pcv;
using namespace pcv::io;

namespace {

bool writeFile(const QString& path, const QByteArray& data)
{
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly))
        return false;
    return f.write(data) == data.size();
}

QByteArray readAll(const QString& path)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly))
        return {};
    return f.readAll();
}

bool near(double a, double b, double eps)
{
    return std::fabs(a - b) <= eps;
}

PointCloudData::Ptr makeCloud(bool withColors)
{
    std::vector<Vec3d> wp = {{1000000.0, -2000000.0, 3000000.0},
                             {1000000.1234, -2000000.5678, 3000000.9012},
                             {1000005.5, -1999995.25, 3000010.75}};
    PointCloudBuilder b;
    b.setWorldPoints(wp, true);
    if (withColors)
        b.setColors({{255, 0, 0}, {128, 64, 32}, {1, 2, 3}});
    b.setNormals({{0, 0, 1}, {1, 0, 0}, {0, 1, 0}});
    b.setScalar(QStringLiteral("intensity"), {0.4f, 1234.6f, 70000.0f});
    b.setScalar(QStringLiteral("curvature"), {0.1f, 0.2f, 0.3f});
    b.setLabels(QStringLiteral("classification"), {2, 17, 40});
    b.setLabels(QStringLiteral("region"), {1, 2, 3});
    QString err;
    PointCloudData::Ptr cloud = b.build(&err);
    return cloud;
}

} // namespace

class TestIoLas : public QObject {
    Q_OBJECT
private slots:
    void saveAndLoadLas();
    void saveAndLoadLaz();
    void formatWithoutColors();
    void emptyCloud();
    void largeCoordinatePrecision();
    void errorPaths();
    void progressAndCancel();
};

void TestIoLas::saveAndLoadLas()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    PointCloudData::Ptr cloud = makeCloud(true);
    QVERIFY(cloud != nullptr);

    const QString path = dir.filePath(QStringLiteral("out.las"));
    QString err;
    QVector<float> fractions;
    QVERIFY2(CloudIO::save(path, *cloud, &err, [&](float f, const QString&) {
                 fractions.push_back(f);
             }),
             qPrintable(err));
    QVERIFY(err.isEmpty());

    const QByteArray bytes = readAll(path);
    QVERIFY(bytes.size() > 227);
    QVERIFY(bytes.startsWith("LASF"));
    QCOMPARE(static_cast<unsigned char>(bytes.at(24)), int(1));
    QCOMPARE(static_cast<unsigned char>(bytes.at(25)), int(2));
    QCOMPARE(static_cast<unsigned char>(bytes.at(104)), int(3));
    const int recordLength = static_cast<unsigned char>(bytes.at(105)) |
                             (static_cast<unsigned char>(bytes.at(106)) << 8);
    QCOMPARE(recordLength, 34);

    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(3));

    const double expected[3][3] = {{1000000.0, -2000000.0, 3000000.0},
                                   {1000000.1234, -2000000.5678, 3000000.9012},
                                   {1000005.5, -1999995.25, 3000010.75}};
    for (size_t i = 0; i < 3; ++i) {
        QVERIFY(near(res.data->worldPoint(i).x, expected[i][0], 0.0015));
        QVERIFY(near(res.data->worldPoint(i).y, expected[i][1], 0.0015));
        QVERIFY(near(res.data->worldPoint(i).z, expected[i][2], 0.0015));
    }

    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[0].r, quint8(255));
    QCOMPARE(res.data->colors()[0].g, quint8(0));
    QCOMPARE(res.data->colors()[0].b, quint8(0));
    QCOMPARE(res.data->colors()[1].r, quint8(128));
    QCOMPARE(res.data->colors()[1].g, quint8(64));
    QCOMPARE(res.data->colors()[1].b, quint8(32));
    QCOMPARE(res.data->colors()[2].r, quint8(1));
    QCOMPARE(res.data->colors()[2].g, quint8(2));
    QCOMPARE(res.data->colors()[2].b, quint8(3));

    QVERIFY(res.data->hasScalar(QStringLiteral("intensity")));
    QVERIFY(res.data->hasLabels(QStringLiteral("classification")));
    QCOMPARE(res.data->scalars(QStringLiteral("intensity")).size(), size_t(3));
    QCOMPARE(res.data->labels(QStringLiteral("classification")).size(), size_t(3));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[0], 0.0, 1e-6));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[1], 1235.0, 1e-6));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[2], 65535.0, 1e-6));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[0], qint32(2));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[1], qint32(17));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[2], qint32(31));

    // Fields that LAS cannot carry are dropped.
    QVERIFY(!res.data->hasNormals());
    QVERIFY(!res.data->hasScalar(QStringLiteral("curvature")));
    QVERIFY(!res.data->hasLabels(QStringLiteral("region")));
    QCOMPARE(res.data->labelFields(), QStringList() << QStringLiteral("classification"));
    QCOMPARE(res.data->scalarFields(), QStringList() << QStringLiteral("intensity"));

    QVERIFY(!fractions.isEmpty());
    QVERIFY(near(fractions.first(), 0.0, 1e-6));
    QVERIFY(near(fractions.last(), 1.0, 1e-6));
    for (int i = 1; i < fractions.size(); ++i)
        QVERIFY(fractions[i] >= fractions[i - 1]);
}

void TestIoLas::saveAndLoadLaz()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    PointCloudData::Ptr cloud = makeCloud(true);
    QVERIFY(cloud != nullptr);
    const QString path = dir.filePath(QStringLiteral("out.laz"));
    QString err;
    QVERIFY2(CloudIO::save(path, *cloud, &err), qPrintable(err));
    QVERIFY(err.isEmpty());
    const QByteArray bytes = readAll(path);
    QVERIFY(bytes.size() > 227);
    QVERIFY(bytes.startsWith("LASF"));

    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(3));
    QVERIFY(near(res.data->worldPoint(1).x, 1000000.1234, 0.0015));
    QVERIFY(near(res.data->worldPoint(1).y, -2000000.5678, 0.0015));
    QVERIFY(near(res.data->worldPoint(2).z, 3000010.75, 0.0015));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[1].r, quint8(128));
    QCOMPARE(res.data->colors()[2].b, quint8(3));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[1], 1235.0, 1e-6));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[2], qint32(31));
}

void TestIoLas::formatWithoutColors()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    PointCloudData::Ptr cloud = makeCloud(false);
    QVERIFY(cloud != nullptr);
    const QString path = dir.filePath(QStringLiteral("out1.las"));
    QString err;
    QVERIFY2(CloudIO::save(path, *cloud, &err), qPrintable(err));
    const QByteArray bytes = readAll(path);
    QCOMPARE(static_cast<unsigned char>(bytes.at(104)), int(1));
    const int recordLength = static_cast<unsigned char>(bytes.at(105)) |
                             (static_cast<unsigned char>(bytes.at(106)) << 8);
    QCOMPARE(recordLength, 28);
    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(3));
    QVERIFY(!res.data->hasColors());
    QVERIFY(res.data->hasScalar(QStringLiteral("intensity")));
    QVERIFY(res.data->hasLabels(QStringLiteral("classification")));
}

void TestIoLas::emptyCloud()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    PointCloudBuilder eb;
    QString err;
    PointCloudData::Ptr empty = eb.build(&err);
    QVERIFY2(empty != nullptr, qPrintable(err));

    for (const QString& name : {QStringLiteral("empty.las"), QStringLiteral("empty.laz")}) {
        const QString path = dir.filePath(name);
        QVERIFY2(CloudIO::save(path, *empty, &err), qPrintable(err));
        const LoadResult res = CloudIO::load(path);
        QVERIFY2(res.ok(), qPrintable(res.error));
        QVERIFY(res.data != nullptr);
        QCOMPARE(res.data->size(), size_t(0));
    }
}

void TestIoLas::largeCoordinatePrecision()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    std::vector<Vec3d> wp;
    for (int i = 0; i < 50; ++i) {
        wp.push_back({1.0e6 + i * 0.123, -2.0e6 - i * 0.456, 3.0e6 + i * 0.789});
    }
    PointCloudBuilder b;
    b.setWorldPoints(wp, true);
    QString err;
    PointCloudData::Ptr cloud = b.build(&err);
    QVERIFY2(cloud != nullptr, qPrintable(err));
    const QString path = dir.filePath(QStringLiteral("precision.las"));
    QVERIFY2(CloudIO::save(path, *cloud, &err), qPrintable(err));
    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(50));
    for (size_t i = 0; i < 50; ++i) {
        QVERIFY(near(res.data->worldPoint(i).x, wp[i].x, 0.0015));
        QVERIFY(near(res.data->worldPoint(i).y, wp[i].y, 0.0015));
        QVERIFY(near(res.data->worldPoint(i).z, wp[i].z, 0.0015));
    }
}

void TestIoLas::errorPaths()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());

    {
        const LoadResult res = CloudIO::load(dir.filePath(QStringLiteral("missing.las")));
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("不存在")));
    }
    {
        const QString p = dir.filePath(QStringLiteral("garbage.las"));
        QVERIFY(writeFile(p, QByteArray(300, '\x42')));
        const LoadResult res = CloudIO::load(p);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("LAS")));
    }
    {
        const QString p = dir.filePath(QStringLiteral("small.laz"));
        QVERIFY(writeFile(p, "LASF"));
        const LoadResult res = CloudIO::load(p);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("头部")));
    }

    PointCloudBuilder b;
    b.setWorldPoints({{1, 2, 3}, {4, 5, 6}}, true);
    QString err;
    PointCloudData::Ptr cloud = b.build(&err);
    QVERIFY(cloud != nullptr);
    const QString basePath = dir.filePath(QStringLiteral("base.las"));
    QVERIFY2(CloudIO::save(basePath, *cloud, &err), qPrintable(err));
    const QByteArray good = readAll(basePath);
    QVERIFY(good.size() > 227);

    // Unsupported point format (6).
    {
        QByteArray bad = good;
        bad[104] = char(6);
        const QString p = dir.filePath(QStringLiteral("fmt6.las"));
        QVERIFY(writeFile(p, bad));
        const LoadResult res = CloudIO::load(p);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("不支持的点格式")));
        QVERIFY(res.error.contains(QStringLiteral("0–3")));
    }
    // Unsupported version (2.0).
    {
        QByteArray bad = good;
        bad[24] = char(2);
        const QString p = dir.filePath(QStringLiteral("ver2.las"));
        QVERIFY(writeFile(p, bad));
        const LoadResult res = CloudIO::load(p);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("不支持的 LAS 版本")));
    }
    // Truncated point data.
    {
        QByteArray bad = good.left(250);
        const QString p = dir.filePath(QStringLiteral("trunc.las"));
        QVERIFY(writeFile(p, bad));
        const LoadResult res = CloudIO::load(p);
        QVERIFY(!res.ok());
        QVERIFY(!res.error.isEmpty());
    }
    // Coordinate overflow on save (distance from first point > ~2.1e6 m).
    {
        PointCloudBuilder ob;
        ob.setWorldPoints({{0.0, 0.0, 0.0}, {1.0e9, 0.0, 0.0}}, true);
        PointCloudData::Ptr over = ob.build(&err);
        QVERIFY(over != nullptr);
        QVERIFY(!CloudIO::save(dir.filePath(QStringLiteral("overflow.las")), *over, &err));
        QVERIFY(err.contains(QStringLiteral("超出")));
    }
    // Missing output directory.
    {
        QVERIFY(!CloudIO::save(dir.filePath(QStringLiteral("no_such_dir/out.las")), *cloud,
                               &err));
        QVERIFY(!err.isEmpty());
    }
}

void TestIoLas::progressAndCancel()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    PointCloudData::Ptr cloud = makeCloud(true);
    QVERIFY(cloud != nullptr);
    const QString path = dir.filePath(QStringLiteral("cancel.las"));
    QString err;
    QVERIFY(CloudIO::save(path, *cloud, &err));
    QVector<float> fractions;
    QStringList stages;
    const LoadResult res =
        CloudIO::load(path, {},
                      [&](float f, const QString& s) {
                          fractions.push_back(f);
                          stages << s;
                      },
                      []() { return false; });
    QVERIFY2(res.ok(), qPrintable(res.error));
    QVERIFY(!fractions.isEmpty());
    QVERIFY(near(fractions.first(), 0.0, 1e-6));
    QVERIFY(near(fractions.last(), 1.0, 1e-6));
    for (int i = 1; i < fractions.size(); ++i)
        QVERIFY(fractions[i] >= fractions[i - 1]);
    QVERIFY(!stages.isEmpty());

    bool cancelNow = false;
    const LoadResult res2 = CloudIO::load(
        path, {},
        [&](float, const QString&) { cancelNow = true; },
        [&]() { return cancelNow; });
    QVERIFY(res2.canceled);
    QVERIFY(res2.data == nullptr);
    QVERIFY(res2.error.isEmpty());

    const LoadResult res3 = CloudIO::load(path, {}, {}, []() { return true; });
    QVERIFY(res3.canceled);
    QVERIFY(res3.data == nullptr);
    QVERIFY(res3.error.isEmpty());

    QVERIFY(!CloudIO::save(dir.filePath(QStringLiteral("out_cancel.las")), *cloud, &err, {},
                           []() { return true; }));
    QVERIFY(err.contains(QStringLiteral("已取消")));
}

QTEST_GUILESS_MAIN(TestIoLas)
#include "test_io_las.moc"
