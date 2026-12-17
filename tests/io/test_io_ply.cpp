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

void appendNumber(QByteArray& out, quint64 value, int size, bool bigEndian)
{
    if (bigEndian) {
        for (int i = size - 1; i >= 0; --i)
            out.append(static_cast<char>((value >> (8 * i)) & 0xFFu));
    } else {
        for (int i = 0; i < size; ++i)
            out.append(static_cast<char>((value >> (8 * i)) & 0xFFu));
    }
}

void appendDouble(QByteArray& out, double d, bool bigEndian)
{
    quint64 bits = 0;
    std::memcpy(&bits, &d, 8);
    appendNumber(out, bits, 8, bigEndian);
}

void appendFloat(QByteArray& out, float f, bool bigEndian)
{
    quint32 bits = 0;
    std::memcpy(&bits, &f, 4);
    appendNumber(out, bits, 4, bigEndian);
}

bool near(double a, double b, double eps)
{
    return std::fabs(a - b) <= eps;
}

} // namespace

class TestIoPly : public QObject {
    Q_OBJECT
private slots:
    void asciiLoadWithFaceElement();
    void asciiTypeAliases();
    void binaryLoad();
    void skipElementBeforeVertex();
    void saveRoundTrip();
    void saveEmptyCloud();
    void errorPaths();
    void progressAndCancel();
};

void TestIoPly::asciiLoadWithFaceElement()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("cloud.ply"));
    const QByteArray content =
        "ply\n"
        "format ascii 1.0\n"
        "comment test file\n"
        "element vertex 2\n"
        "property double x\n"
        "property double y\n"
        "property double z\n"
        "property float nx\n"
        "property float ny\n"
        "property float nz\n"
        "property uchar red\n"
        "property uchar green\n"
        "property uchar blue\n"
        "property float intensity\n"
        "property int classification\n"
        "element face 1\n"
        "property list uchar int vertex_indices\n"
        "end_header\n"
        "1000000.5 2000000.25 3000000.125 0 0 1 10 20 30 42.5 6\n"
        "1000001.75 2000003.5 3000005.0 0 1 0 200 150 100 7.25 17\n"
        "3 0 1 0\n";
    QVERIFY(writeFile(path, content));

    QVector<float> fractions;
    const LoadResult res =
        CloudIO::load(path, {}, [&](float f, const QString&) { fractions.push_back(f); });
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(2));
    QVERIFY(near(res.data->worldPoint(0).x, 1000000.5, 1e-9));
    QVERIFY(near(res.data->worldPoint(0).y, 2000000.25, 1e-9));
    QVERIFY(near(res.data->worldPoint(0).z, 3000000.125, 1e-9));
    QVERIFY(near(res.data->worldPoint(1).x, 1000001.75, 1e-9));
    QVERIFY(near(res.data->worldPoint(1).y, 2000003.5, 1e-9));
    QVERIFY(near(res.data->worldPoint(1).z, 3000005.0, 1e-9));
    QVERIFY(res.data->hasNormals());
    QVERIFY(near(res.data->normals()[0].z, 1.0, 1e-6));
    QVERIFY(near(res.data->normals()[1].y, 1.0, 1e-6));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[0].r, quint8(10));
    QCOMPARE(res.data->colors()[0].g, quint8(20));
    QCOMPARE(res.data->colors()[0].b, quint8(30));
    QCOMPARE(res.data->colors()[1].r, quint8(200));
    QCOMPARE(res.data->colors()[1].g, quint8(150));
    QCOMPARE(res.data->colors()[1].b, quint8(100));
    QVERIFY(res.data->hasScalar(QStringLiteral("intensity")));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[0], 42.5, 1e-5));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[1], 7.25, 1e-5));
    QVERIFY(res.data->hasLabels(QStringLiteral("classification")));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[0], qint32(6));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[1], qint32(17));
    QVERIFY(res.data->labelNames(QStringLiteral("classification")).isEmpty());
    QCOMPARE(res.data->scalarFields(), QStringList() << QStringLiteral("intensity"));
    QCOMPARE(res.data->labelFields(), QStringList() << QStringLiteral("classification"));

    QVERIFY(!fractions.isEmpty());
    QVERIFY(near(fractions.first(), 0.0, 1e-6));
    QVERIFY(near(fractions.last(), 1.0, 1e-6));
    for (int i = 1; i < fractions.size(); ++i)
        QVERIFY(fractions[i] >= fractions[i - 1]);
}

void TestIoPly::asciiTypeAliases()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("aliases.ply"));
    const QByteArray content =
        "ply\n"
        "format ascii 1.0\n"
        "element vertex 1\n"
        "property float32 x\n"
        "property float64 y\n"
        "property int16 z\n"
        "property uint8 red\n"
        "property uint16 green\n"
        "property uint blue\n"
        "property float64 temp\n"
        "property uint16 class_id\n"
        "element edge 1\n"
        "property int vertex1\n"
        "property int vertex2\n"
        "end_header\n"
        "1.5 2.5 3 255 128 200 9.75 300\n"
        "0 1\n";
    QVERIFY(writeFile(path, content));
    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(1));
    QVERIFY(near(res.data->worldPoint(0).x, 1.5, 1e-6));
    QVERIFY(near(res.data->worldPoint(0).y, 2.5, 1e-9));
    QVERIFY(near(res.data->worldPoint(0).z, 3.0, 1e-9));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[0].r, quint8(255));
    QCOMPARE(res.data->colors()[0].g, quint8(128));
    QCOMPARE(res.data->colors()[0].b, quint8(200));
    QVERIFY(res.data->hasScalar(QStringLiteral("temp")));
    QVERIFY(near(res.data->scalars(QStringLiteral("temp"))[0], 9.75, 1e-6));
    QVERIFY(res.data->hasLabels(QStringLiteral("class_id")));
    QCOMPARE(res.data->labels(QStringLiteral("class_id"))[0], qint32(300));
}

void TestIoPly::binaryLoad()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());

    for (bool bigEndian : {false, true}) {
        const QString path =
            dir.filePath(bigEndian ? QStringLiteral("be.ply") : QStringLiteral("le.ply"));
        QByteArray bytes;
        bytes += "ply\n";
        bytes += bigEndian ? "format binary_big_endian 1.0\n" : "format binary_little_endian 1.0\n";
        bytes += "element vertex 2\n"
                 "property double x\n"
                 "property double y\n"
                 "property double z\n"
                 "property uchar red\n"
                 "property uchar green\n"
                 "property uchar blue\n"
                 "property float scalar\n"
                 "property int label\n"
                 "element face 1\n"
                 "property list uchar int vertex_indices\n"
                 "end_header\n";
        const double pts[2][3] = {{1000000.125, -2000000.5, 3000000.75}, {1.5, 2.5, 3.5}};
        const quint8 cols[2][3] = {{10, 20, 30}, {250, 128, 1}};
        const float scalars[2] = {1.25f, -4.5f};
        const qint32 labels[2] = {-5, 42};
        for (int i = 0; i < 2; ++i) {
            appendDouble(bytes, pts[i][0], bigEndian);
            appendDouble(bytes, pts[i][1], bigEndian);
            appendDouble(bytes, pts[i][2], bigEndian);
            appendNumber(bytes, cols[i][0], 1, bigEndian);
            appendNumber(bytes, cols[i][1], 1, bigEndian);
            appendNumber(bytes, cols[i][2], 1, bigEndian);
            appendFloat(bytes, scalars[i], bigEndian);
            appendNumber(bytes, static_cast<quint32>(labels[i]), 4, bigEndian);
        }
        // face element: count=3, indices 0,1,0
        appendNumber(bytes, 3, 1, bigEndian);
        appendNumber(bytes, 0, 4, bigEndian);
        appendNumber(bytes, 1, 4, bigEndian);
        appendNumber(bytes, 0, 4, bigEndian);
        QVERIFY(writeFile(path, bytes));

        const LoadResult res = CloudIO::load(path);
        QVERIFY2(res.ok(), qPrintable(res.error));
        QCOMPARE(res.data->size(), size_t(2));
        QVERIFY(near(res.data->worldPoint(0).x, pts[0][0], 1e-9));
        QVERIFY(near(res.data->worldPoint(0).y, pts[0][1], 1e-9));
        QVERIFY(near(res.data->worldPoint(0).z, pts[0][2], 1e-9));
        QVERIFY(near(res.data->worldPoint(1).x, pts[1][0], 1e-9));
        QVERIFY(near(res.data->worldPoint(1).y, pts[1][1], 1e-9));
        QVERIFY(near(res.data->worldPoint(1).z, pts[1][2], 1e-9));
        QVERIFY(res.data->hasColors());
        QCOMPARE(res.data->colors()[0].r, quint8(10));
        QCOMPARE(res.data->colors()[0].g, quint8(20));
        QCOMPARE(res.data->colors()[0].b, quint8(30));
        QCOMPARE(res.data->colors()[1].r, quint8(250));
        QCOMPARE(res.data->colors()[1].g, quint8(128));
        QCOMPARE(res.data->colors()[1].b, quint8(1));
        QVERIFY(near(res.data->scalars(QStringLiteral("scalar"))[0], 1.25, 1e-6));
        QVERIFY(near(res.data->scalars(QStringLiteral("scalar"))[1], -4.5, 1e-6));
        QCOMPARE(res.data->labels(QStringLiteral("label"))[0], qint32(-5));
        QCOMPARE(res.data->labels(QStringLiteral("label"))[1], qint32(42));
    }
}

void TestIoPly::skipElementBeforeVertex()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("before.ply"));
    QByteArray bytes;
    bytes += "ply\n"
             "format binary_little_endian 1.0\n"
             "element junk 1\n"
             "property float a\n"
             "element face 1\n"
             "property list uchar int idx\n"
             "element vertex 1\n"
             "property float x\n"
             "property float y\n"
             "property float z\n"
             "end_header\n";
    appendFloat(bytes, 3.5f, false); // junk
    appendNumber(bytes, 2, 1, false); // face list count
    appendNumber(bytes, 7, 4, false);
    appendNumber(bytes, 8, 4, false);
    appendFloat(bytes, 1.0f, false);
    appendFloat(bytes, 2.0f, false);
    appendFloat(bytes, 3.0f, false);
    QVERIFY(writeFile(path, bytes));

    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(1));
    QVERIFY(near(res.data->worldPoint(0).x, 1.0, 1e-6));
    QVERIFY(near(res.data->worldPoint(0).y, 2.0, 1e-6));
    QVERIFY(near(res.data->worldPoint(0).z, 3.0, 1e-6));
}

void TestIoPly::saveRoundTrip()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());

    std::vector<Vec3d> wp = {{1000000.123456, 2000000.5, 3000000.25},
                             {1000001.5, 2000002.75, 3000003.0},
                             {1000010.125, 2000020.5, 3000030.875}};
    PointCloudBuilder b;
    b.setWorldPoints(wp, true);
    b.setNormals({{0, 0, 1}, {1, 0, 0}, {0, 1, 0}});
    b.setColors({{255, 0, 0}, {0, 255, 0}, {0, 0, 255}});
    b.setScalar(QStringLiteral("intensity"), {1.5f, 2.5f, 3.5f});
    b.setScalar(QStringLiteral("curvature"), {0.1f, 0.2f, 0.3f});
    b.setLabels(QStringLiteral("classification"), {2, 5, 17},
                {{2, QStringLiteral("地面")}, {5, QStringLiteral("高植被")}});
    b.setLabels(QStringLiteral("region"), {10, 20, 30});
    QString err;
    PointCloudData::Ptr cloud = b.build(&err);
    QVERIFY2(cloud != nullptr, qPrintable(err));

    const QString path = dir.filePath(QStringLiteral("out.ply"));
    QVERIFY2(CloudIO::save(path, *cloud, &err), qPrintable(err));
    QVERIFY(err.isEmpty());

    QFile f(path);
    QVERIFY(f.open(QIODevice::ReadOnly));
    const QByteArray header = f.read(1024);
    QVERIFY(header.startsWith("ply\nformat binary_little_endian 1.0\n"));
    QVERIFY(header.contains("element vertex 3\n"));
    QVERIFY(header.contains("property double x\nproperty double y\nproperty double z\n"));
    QVERIFY(header.contains(
        "property double nx\nproperty double ny\nproperty double nz\n"));
    QVERIFY(header.contains(
        "property uchar red\nproperty uchar green\nproperty uchar blue\n"));
    QVERIFY(header.contains("property float intensity\nproperty float curvature\n"));
    QVERIFY(header.contains("property int classification\nproperty int region\n"));
    QVERIFY(header.contains("end_header\n"));
    QVERIFY(!header.contains("地面"));

    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(3));
    for (size_t i = 0; i < 3; ++i) {
        QVERIFY(near(res.data->worldPoint(i).x, wp[i].x, 1e-5));
        QVERIFY(near(res.data->worldPoint(i).y, wp[i].y, 1e-5));
        QVERIFY(near(res.data->worldPoint(i).z, wp[i].z, 1e-5));
    }
    QVERIFY(res.data->hasNormals());
    QVERIFY(near(res.data->normals()[1].x, 1.0, 1e-7));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[2].b, quint8(255));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[2], 3.5, 1e-6));
    QVERIFY(near(res.data->scalars(QStringLiteral("curvature"))[0], 0.1, 1e-6));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[2], qint32(17));
    QCOMPARE(res.data->labels(QStringLiteral("region"))[1], qint32(20));
    QVERIFY(res.data->labelNames(QStringLiteral("classification")).isEmpty());
}

void TestIoPly::saveEmptyCloud()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    PointCloudBuilder eb;
    QString err;
    PointCloudData::Ptr empty = eb.build(&err);
    QVERIFY2(empty != nullptr, qPrintable(err));
    const QString path = dir.filePath(QStringLiteral("empty.ply"));
    QVERIFY2(CloudIO::save(path, *empty, &err), qPrintable(err));
    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QVERIFY(res.data != nullptr);
    QCOMPARE(res.data->size(), size_t(0));
}

void TestIoPly::errorPaths()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());

    {
        const LoadResult res = CloudIO::load(dir.filePath(QStringLiteral("missing.ply")));
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("不存在")));
    }
    {
        const QString path = dir.filePath(QStringLiteral("notply.ply"));
        QVERIFY(writeFile(path, "hello\n"));
        const LoadResult res = CloudIO::load(path);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("PLY")));
    }
    {
        const QString path = dir.filePath(QStringLiteral("badformat.ply"));
        QVERIFY(writeFile(path, "ply\nformat weird 1.0\nelement vertex 0\nend_header\n"));
        const LoadResult res = CloudIO::load(path);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("不支持的 PLY 格式")));
    }
    {
        const QString path = dir.filePath(QStringLiteral("nox.ply"));
        QVERIFY(writeFile(path,
                          "ply\nformat ascii 1.0\nelement vertex 1\nproperty float a\n"
                          "property float b\nproperty float c\nend_header\n1 2 3\n"));
        const LoadResult res = CloudIO::load(path);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("x/y/z")));
    }
    {
        const QString path = dir.filePath(QStringLiteral("badtoken.ply"));
        QVERIFY(writeFile(path,
                          "ply\nformat ascii 1.0\nelement vertex 1\n"
                          "property float x\nproperty float y\nproperty float z\n"
                          "end_header\n1 bad 3\n"));
        const LoadResult res = CloudIO::load(path);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("第 8 行")));
        QVERIFY(res.error.contains(QStringLiteral("y")));
    }
    {
        const QString path = dir.filePath(QStringLiteral("trunc.ply"));
        QByteArray bytes =
            "ply\nformat binary_little_endian 1.0\nelement vertex 2\n"
            "property float x\nproperty float y\nproperty float z\nend_header\n";
        appendFloat(bytes, 1.0f, false);
        appendFloat(bytes, 2.0f, false);
        QVERIFY(writeFile(path, bytes));
        const LoadResult res = CloudIO::load(path);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("不完整")));
    }
}

void TestIoPly::progressAndCancel()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("cancel.ply"));
    QVERIFY(writeFile(path,
                      "ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\n"
                      "property float y\nproperty float z\nend_header\n1 2 3\n"));
    bool called = false;
    const LoadResult res = CloudIO::load(
        path, {}, [&](float, const QString&) { called = true; }, []() { return true; });
    QVERIFY(res.canceled);
    QVERIFY(res.data == nullptr);
    QVERIFY(res.error.isEmpty());
    QVERIFY(!called);

    bool flag = false;
    const LoadResult res2 = CloudIO::load(
        path, {},
        [&](float, const QString&) { flag = true; },
        [&]() { return flag; });
    QVERIFY(res2.canceled);
    QVERIFY(res2.data == nullptr);
    QVERIFY(res2.error.isEmpty());

    // Save cancel
    PointCloudBuilder b;
    b.setWorldPoints({{1, 2, 3}}, true);
    QString err;
    PointCloudData::Ptr cloud = b.build(&err);
    QVERIFY(cloud != nullptr);
    QVERIFY(!CloudIO::save(dir.filePath(QStringLiteral("cancel_out.ply")), *cloud, &err, {},
                           []() { return true; }));
    QVERIFY(err.contains(QStringLiteral("已取消")));
}

QTEST_GUILESS_MAIN(TestIoPly)
#include "test_io_ply.moc"
