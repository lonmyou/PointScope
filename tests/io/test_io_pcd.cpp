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

void appendU32(QByteArray& out, quint32 v)
{
    char b[4] = {static_cast<char>(v & 0xFFu), static_cast<char>((v >> 8) & 0xFFu),
                 static_cast<char>((v >> 16) & 0xFFu), static_cast<char>((v >> 24) & 0xFFu)};
    out.append(b, 4);
}

void appendF32(QByteArray& out, float f)
{
    quint32 bits = 0;
    std::memcpy(&bits, &f, 4);
    appendU32(out, bits);
}

void appendF64(QByteArray& out, double d)
{
    quint64 bits = 0;
    std::memcpy(&bits, &d, 8);
    for (int i = 0; i < 8; ++i)
        out.append(static_cast<char>((bits >> (8 * i)) & 0xFFu));
}

quint64 doubleBits(double d)
{
    quint64 bits = 0;
    std::memcpy(&bits, &d, 8);
    return bits;
}

QByteArray lzfLiteral(const QByteArray& raw)
{
    QByteArray out;
    int pos = 0;
    while (pos < raw.size()) {
        const int n = std::min<int>(32, int(raw.size() - pos));
        out.append(static_cast<char>(n - 1));
        out.append(raw.constData() + pos, n);
        pos += n;
    }
    return out;
}

bool near(double a, double b, double eps)
{
    return std::fabs(a - b) <= eps;
}

} // namespace

class TestIoPcd : public QObject {
    Q_OBJECT
private slots:
    void asciiLoadWithCommentsAndAliases();
    void asciiPackedRgbAndRgba();
    void asciiDuplicateFieldsKeepFirst();
    void binaryLoad();
    void binaryCompressedLoad();
    void binaryCompressedBackReference();
    void saveRoundTripAndDropsLabels();
    void saveCancelAndEmptyCloud();
    void errorPaths();
    void progressAndCancel();
};

void TestIoPcd::asciiLoadWithCommentsAndAliases()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("cloud.pcd"));
    const QByteArray content =
        "# PCD test\n"
        "VERSION 0.7\n"
        "FIELD x y z normal_x normal_y normal_z r g b intensity curvature\n"
        "SIZE 4 4 4 4 4 4 1 1 1 4 4\n"
        "TYPE F F F F F F U U U F F\n"
        "COUNT 1 1 1 1 1 1 1 1 1 1 1\n"
        "WIDTH 2\n"
        "HEIGHT 1\n"
        "POINTS 2\n"
        "DATA ascii\n"
        "# point comment\n"
        "1.5 -2.25 3.5 0 0 1 255 128 0 42.5 0.25\n"
        "1000001.25 2000002.5 3000003.75 0 1 0 10 20 30 7 0.5\n";
    QVERIFY(writeFile(path, content));

    QVector<float> fractions;
    QStringList stages;
    const LoadResult res = CloudIO::load(
        path, {}, [&](float f, const QString& s) { fractions.push_back(f); stages << s; });
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(2));
    QVERIFY(near(res.data->worldPoint(0).x, 1.5, 1e-9));
    QVERIFY(near(res.data->worldPoint(0).y, -2.25, 1e-9));
    QVERIFY(near(res.data->worldPoint(0).z, 3.5, 1e-9));
    // Double precision world coords must be preserved through origin + local.
    QVERIFY(near(res.data->worldPoint(1).x, 1000001.25, 1e-6));
    QVERIFY(near(res.data->worldPoint(1).y, 2000002.5, 1e-6));
    QVERIFY(near(res.data->worldPoint(1).z, 3000003.75, 1e-6));
    QVERIFY(near(res.data->origin().x, 1.5, 1e-12));
    QVERIFY(res.data->hasNormals());
    QCOMPARE(res.data->normals().size(), size_t(2));
    QVERIFY(near(res.data->normals()[1].y, 1.0, 1e-6));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[0].r, quint8(255));
    QCOMPARE(res.data->colors()[0].g, quint8(128));
    QCOMPARE(res.data->colors()[0].b, quint8(0));
    QCOMPARE(res.data->colors()[1].r, quint8(10));
    QCOMPARE(res.data->colors()[1].g, quint8(20));
    QCOMPARE(res.data->colors()[1].b, quint8(30));
    QVERIFY(res.data->hasScalar(QStringLiteral("intensity")));
    QVERIFY(res.data->hasScalar(QStringLiteral("curvature")));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[0], 42.5, 1e-5));
    QVERIFY(near(res.data->scalars(QStringLiteral("curvature"))[1], 0.5, 1e-5));
    QVERIFY(res.data->labelFields().isEmpty());

    QVERIFY(!fractions.isEmpty());
    QVERIFY(near(fractions.first(), 0.0, 1e-6));
    QVERIFY(near(fractions.last(), 1.0, 1e-6));
    for (int i = 1; i < fractions.size(); ++i)
        QVERIFY(fractions[i] >= fractions[i - 1]);
    for (float f : fractions)
        QVERIFY(f >= 0.0f && f <= 1.0f);
    QVERIFY(!stages.isEmpty());
}

void TestIoPcd::asciiPackedRgbAndRgba()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("rgb.pcd"));
    // PCL writes float rgb fields in ASCII as decimal uint32 bit patterns.
    const QByteArray content =
        "VERSION 0.7\n"
        "FIELDS x y z rgb\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        "WIDTH 2\n"
        "HEIGHT 1\n"
        "POINTS 2\n"
        "DATA ascii\n"
        "0 0 0 1193046\n"
        "1 1 1 4294967295\n";
    QVERIFY(writeFile(path, content));
    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(2));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[0].r, quint8(0x12));
    QCOMPARE(res.data->colors()[0].g, quint8(0x34));
    QCOMPARE(res.data->colors()[0].b, quint8(0x56));
    QCOMPARE(res.data->colors()[1].r, quint8(255));
    QCOMPARE(res.data->colors()[1].g, quint8(255));
    QCOMPARE(res.data->colors()[1].b, quint8(255));

    const QString path2 = dir.filePath(QStringLiteral("rgba.pcd"));
    const QByteArray content2 =
        "VERSION 0.7\n"
        "FIELDS x y z rgba\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F U\n"
        "COUNT 1 1 1 1\n"
        "WIDTH 1\n"
        "HEIGHT 1\n"
        "POINTS 1\n"
        "DATA ascii\n"
        "2 3 4 4279312947\n"; // 0xFF112233
    QVERIFY(writeFile(path2, content2));
    const LoadResult res2 = CloudIO::load(path2);
    QVERIFY2(res2.ok(), qPrintable(res2.error));
    QCOMPARE(res2.data->colors()[0].r, quint8(0x11));
    QCOMPARE(res2.data->colors()[0].g, quint8(0x22));
    QCOMPARE(res2.data->colors()[0].b, quint8(0x33));
}

void TestIoPcd::asciiDuplicateFieldsKeepFirst()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("dup.pcd"));
    const QByteArray content =
        "VERSION 0.7\n"
        "FIELDS x y z foo foo\n"
        "SIZE 4 4 4 4 4\n"
        "TYPE F F F F F\n"
        "COUNT 1 1 1 1 1\n"
        "WIDTH 1\n"
        "HEIGHT 1\n"
        "POINTS 1\n"
        "DATA ascii\n"
        "1 2 3 10 99\n";
    QVERIFY(writeFile(path, content));
    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->scalarFields(), QStringList() << QStringLiteral("foo"));
    QVERIFY(near(res.data->scalars(QStringLiteral("foo"))[0], 10.0, 1e-6));
}

void TestIoPcd::binaryLoad()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("bin.pcd"));
    QByteArray bytes;
    bytes += "VERSION 0.7\n"
             "FIELDS x y z normal_x normal_y normal_z rgb scalar1\n"
             "SIZE 4 4 4 4 4 4 4 4\n"
             "TYPE F F F F F F F F\n"
             "COUNT 1 1 1 1 1 1 1 1\n"
             "WIDTH 2\n"
             "HEIGHT 1\n"
             "POINTS 2\n"
             "DATA binary\n";
    // point 0
    appendF32(bytes, 1.25f);
    appendF32(bytes, -2.5f);
    appendF32(bytes, 3.75f);
    appendF32(bytes, 0.0f);
    appendF32(bytes, 0.0f);
    appendF32(bytes, 1.0f);
    appendU32(bytes, 0x00A1B2C3u);
    appendF32(bytes, 9.5f);
    // point 1
    appendF32(bytes, 10.0f);
    appendF32(bytes, 20.0f);
    appendF32(bytes, 30.0f);
    appendF32(bytes, 1.0f);
    appendF32(bytes, 0.0f);
    appendF32(bytes, 0.0f);
    appendU32(bytes, 0xFF102030u);
    appendF32(bytes, -1.5f);
    QVERIFY(writeFile(path, bytes));

    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(2));
    QVERIFY(near(res.data->worldPoint(1).x, 10.0, 1e-6));
    QVERIFY(near(res.data->worldPoint(1).y, 20.0, 1e-6));
    QVERIFY(near(res.data->worldPoint(1).z, 30.0, 1e-6));
    QVERIFY(res.data->hasNormals());
    QVERIFY(near(res.data->normals()[0].z, 1.0, 1e-6));
    QVERIFY(near(res.data->normals()[1].x, 1.0, 1e-6));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[0].r, quint8(0xA1));
    QCOMPARE(res.data->colors()[0].g, quint8(0xB2));
    QCOMPARE(res.data->colors()[0].b, quint8(0xC3));
    QCOMPARE(res.data->colors()[1].r, quint8(0x10));
    QCOMPARE(res.data->colors()[1].g, quint8(0x20));
    QCOMPARE(res.data->colors()[1].b, quint8(0x30));
    QVERIFY(near(res.data->scalars(QStringLiteral("scalar1"))[0], 9.5, 1e-5));
    QVERIFY(near(res.data->scalars(QStringLiteral("scalar1"))[1], -1.5, 1e-5));
}

void TestIoPcd::binaryCompressedLoad()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("comp.pcd"));
    // 2 points, fields x y z rgb scalar (5 floats = 20 bytes per point, 40 bytes total)
    const float xs[2] = {1.0f, 2.0f};
    const float ys[2] = {3.0f, 4.0f};
    const float zs[2] = {5.0f, 6.0f};
    const quint32 rgbs[2] = {0x00112233u, 0x00AABBCCu};
    const float scalars[2] = {7.5f, -8.25f};

    QByteArray soa;
    auto appendF = [&](float f) {
        quint32 bits = 0;
        std::memcpy(&bits, &f, 4);
        appendU32(soa, bits);
    };
    for (float v : xs)
        appendF(v);
    for (float v : ys)
        appendF(v);
    for (float v : zs)
        appendF(v);
    for (quint32 v : rgbs)
        appendU32(soa, v);
    for (float v : scalars)
        appendF(v);
    QCOMPARE(soa.size(), 40);

    const QByteArray compressed = lzfLiteral(soa);
    QByteArray bytes;
    bytes += "VERSION 0.7\n"
             "FIELDS x y z rgb scalar\n"
             "SIZE 4 4 4 4 4\n"
             "TYPE F F F F F\n"
             "COUNT 1 1 1 1 1\n"
             "WIDTH 2\n"
             "HEIGHT 1\n"
             "POINTS 2\n"
             "DATA binary_compressed\n";
    appendU32(bytes, static_cast<quint32>(compressed.size()));
    appendU32(bytes, static_cast<quint32>(soa.size()));
    bytes += compressed;
    QVERIFY(writeFile(path, bytes));

    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(2));
    QVERIFY(near(res.data->worldPoint(0).x, 1.0, 1e-6));
    QVERIFY(near(res.data->worldPoint(0).y, 3.0, 1e-6));
    QVERIFY(near(res.data->worldPoint(0).z, 5.0, 1e-6));
    QVERIFY(near(res.data->worldPoint(1).x, 2.0, 1e-6));
    QVERIFY(near(res.data->worldPoint(1).y, 4.0, 1e-6));
    QVERIFY(near(res.data->worldPoint(1).z, 6.0, 1e-6));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[0].r, quint8(0x11));
    QCOMPARE(res.data->colors()[0].g, quint8(0x22));
    QCOMPARE(res.data->colors()[0].b, quint8(0x33));
    QCOMPARE(res.data->colors()[1].r, quint8(0xAA));
    QCOMPARE(res.data->colors()[1].g, quint8(0xBB));
    QCOMPARE(res.data->colors()[1].b, quint8(0xCC));
    QVERIFY(near(res.data->scalars(QStringLiteral("scalar"))[0], 7.5, 1e-5));
    QVERIFY(near(res.data->scalars(QStringLiteral("scalar"))[1], -8.25, 1e-5));
}

void TestIoPcd::binaryCompressedBackReference()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("backref.pcd"));
    // One point with x=y=z=0 -> 12 zero bytes. Encode 2 literal zeros then
    // a back-reference of length 10 at offset 1.
    QByteArray compressed;
    compressed.append(char(1));      // literal run of 2 bytes
    compressed.append(char(0));
    compressed.append(char(0));
    compressed.append(char(0xE0));   // len=7 (extended), offset high bits 0
    compressed.append(char(1));      // extra length: len = 7+1+2 = 10
    compressed.append(char(0));      // offset low byte: offset = 0+1 = 1
    QByteArray bytes;
    bytes += "VERSION 0.7\n"
             "FIELDS x y z\n"
             "SIZE 4 4 4\n"
             "TYPE F F F\n"
             "COUNT 1 1 1\n"
             "WIDTH 1\n"
             "HEIGHT 1\n"
             "POINTS 1\n"
             "DATA binary_compressed\n";
    appendU32(bytes, static_cast<quint32>(compressed.size()));
    appendU32(bytes, 12);
    bytes += compressed;
    QVERIFY(writeFile(path, bytes));

    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(1));
    QVERIFY(near(res.data->worldPoint(0).x, 0.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(0).y, 0.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(0).z, 0.0, 1e-9));
}

void TestIoPcd::saveRoundTripAndDropsLabels()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());

    std::vector<Vec3d> wp = {{1000000.0, 2000000.0, 3000000.0},
                             {1000001.25, 2000002.5, 3000003.75},
                             {1000005.5, 2000010.0, 3000020.25}};
    PointCloudBuilder b;
    b.setWorldPoints(wp, true);
    b.setNormals({{0, 0, 1}, {1, 0, 0}, {0, 1, 0}});
    b.setColors({{255, 0, 0}, {0, 255, 0}, {0, 0, 255}});
    b.setScalar(QStringLiteral("intensity"), {1.5f, 2.5f, 3.5f});
    b.setScalar(QStringLiteral("curvature"), {0.1f, 0.2f, 0.3f});
    b.setLabels(QStringLiteral("classification"), {2, 5, 17});
    b.setLabels(QStringLiteral("extra_label"), {1, 2, 3});
    QString err;
    PointCloudData::Ptr cloud = b.build(&err);
    QVERIFY2(cloud != nullptr, qPrintable(err));

    const QString path = dir.filePath(QStringLiteral("out.pcd"));
    QVERIFY2(CloudIO::save(path, *cloud, &err), qPrintable(err));
    QVERIFY(err.isEmpty());

    QFile f(path);
    QVERIFY(f.open(QIODevice::ReadOnly));
    const QByteArray header = f.read(1024);
    QVERIFY(header.contains("FIELDS x y z normal_x normal_y normal_z rgb "));
    QVERIFY(header.contains("intensity"));
    QVERIFY(header.contains("curvature"));
    QVERIFY(!header.contains("classification"));
    QVERIFY(!header.contains("extra_label"));
    QVERIFY(header.contains("POINTS 3"));
    QVERIFY(header.contains("WIDTH 3"));
    QVERIFY(header.contains("HEIGHT 1"));
    QVERIFY(header.contains("DATA binary"));

    QVector<float> fractions;
    const LoadResult res = CloudIO::load(
        path, {}, [&](float frac, const QString&) { fractions.push_back(frac); });
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(3));
    for (size_t i = 0; i < 3; ++i) {
        // World coordinates are written as float32; at 1e6 the precision is ~0.0625.
        QVERIFY(std::fabs(res.data->worldPoint(i).x - wp[i].x) <= 0.1);
        QVERIFY(std::fabs(res.data->worldPoint(i).y - wp[i].y) <= 0.1);
        QVERIFY(std::fabs(res.data->worldPoint(i).z - wp[i].z) <= 0.1);
    }
    QVERIFY(res.data->hasNormals());
    QVERIFY(near(res.data->normals()[1].x, 1.0, 1e-6));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[1].g, quint8(255));
    QVERIFY(res.data->hasScalar(QStringLiteral("intensity")));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[2], 3.5, 1e-5));
    QVERIFY(near(res.data->scalars(QStringLiteral("curvature"))[1], 0.2, 1e-5));
    QVERIFY(res.data->labelFields().isEmpty());
    QVERIFY(!fractions.isEmpty());
    QVERIFY(near(fractions.first(), 0.0, 1e-6));
    QVERIFY(near(fractions.last(), 1.0, 1e-6));
}

void TestIoPcd::saveCancelAndEmptyCloud()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    PointCloudBuilder b;
    b.setWorldPoints({{1, 2, 3}, {4, 5, 6}}, true);
    QString err;
    PointCloudData::Ptr cloud = b.build(&err);
    QVERIFY2(cloud != nullptr, qPrintable(err));

    const QString cancelPath = dir.filePath(QStringLiteral("cancel.pcd"));
    QVERIFY(!CloudIO::save(cancelPath, *cloud, &err, {}, []() { return true; }));
    QVERIFY(err.contains(QStringLiteral("已取消")));

    PointCloudBuilder eb;
    PointCloudData::Ptr empty = eb.build(&err);
    QVERIFY2(empty != nullptr, qPrintable(err));
    QCOMPARE(empty->size(), size_t(0));

    const QString emptyPath = dir.filePath(QStringLiteral("empty.pcd"));
    QVERIFY2(CloudIO::save(emptyPath, *empty, &err), qPrintable(err));
    QFile ef(emptyPath);
    QVERIFY(ef.open(QIODevice::ReadOnly));
    const QByteArray all = ef.readAll();
    QVERIFY(all.contains("POINTS 0"));
    QVERIFY(all.contains("WIDTH 0"));
    QVERIFY(all.contains("HEIGHT 1"));

    const LoadResult res = CloudIO::load(emptyPath);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QVERIFY(res.data != nullptr);
    QCOMPARE(res.data->size(), size_t(0));
}

void TestIoPcd::errorPaths()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());

    // Nonexistent file
    {
        const LoadResult res = CloudIO::load(dir.filePath(QStringLiteral("missing.pcd")));
        QVERIFY(!res.ok());
        QVERIFY(!res.canceled);
        QVERIFY(res.error.contains(QStringLiteral("不存在")));
    }

    // Too many points declared
    {
        const QString path = dir.filePath(QStringLiteral("huge.pcd"));
        QVERIFY(writeFile(path,
                          "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
                          "COUNT 1 1 1\nWIDTH 200000001\nHEIGHT 1\nPOINTS 200000001\n"
                          "DATA ascii\n"));
        const LoadResult res = CloudIO::load(path);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("上限")));
    }

    // Truncated binary
    {
        const QString path = dir.filePath(QStringLiteral("trunc.pcd"));
        QByteArray bytes;
        bytes += "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                 "WIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary\n";
        appendF32(bytes, 1.0f);
        QVERIFY(writeFile(path, bytes));
        const LoadResult res = CloudIO::load(path);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("不完整")));
    }

    // Bad compressed header size
    {
        const QString path = dir.filePath(QStringLiteral("badcomp.pcd"));
        QByteArray bytes;
        bytes += "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                 "WIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary_compressed\n";
        appendU32(bytes, 6);
        appendU32(bytes, 99);
        bytes += QByteArray(6, '\0');
        QVERIFY(writeFile(path, bytes));
        const LoadResult res = CloudIO::load(path);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("大小不匹配")));
    }

    // Malformed LZF stream
    {
        const QString path = dir.filePath(QStringLiteral("badlzf.pcd"));
        QByteArray bytes;
        bytes += "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                 "WIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary_compressed\n";
        appendU32(bytes, 1);
        appendU32(bytes, 12);
        bytes += char(5); // claims 6 literal bytes but only 0 follow
        QVERIFY(writeFile(path, bytes));
        const LoadResult res = CloudIO::load(path);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("LZF")));
    }

    // ASCII parse error contains line number and field
    {
        const QString path = dir.filePath(QStringLiteral("badascii.pcd"));
        QVERIFY(writeFile(path,
                          "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
                          "COUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n"
                          "1 abc 3\n"));
        const LoadResult res = CloudIO::load(path);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("第 10 行")));
        QVERIFY(res.error.contains(QStringLiteral("y")));
    }

    // Unsupported DATA type
    {
        const QString path = dir.filePath(QStringLiteral("baddata.pcd"));
        QVERIFY(writeFile(path,
                          "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
                          "COUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA strange\n"));
        const LoadResult res = CloudIO::load(path);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("DATA")));
    }
}

void TestIoPcd::progressAndCancel()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("cancel.pcd"));
    QByteArray bytes;
    bytes += "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
             "WIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n1 2 3\n";
    QVERIFY(writeFile(path, bytes));

    bool flag = false;
    const LoadResult res = CloudIO::load(
        path, {}, [&](float, const QString&) { flag = true; }, []() { return true; });
    QVERIFY(res.canceled);
    QVERIFY(res.data == nullptr);
    QVERIFY(res.error.isEmpty());
    QVERIFY(!flag);

    // Cancel triggered from inside progress callback.
    bool cancelNow = false;
    const LoadResult res2 = CloudIO::load(
        path, {},
        [&](float f, const QString&) {
            if (f >= 0.0f)
                cancelNow = true;
        },
        [&]() { return cancelNow; });
    QVERIFY(res2.canceled);
    QVERIFY(res2.data == nullptr);
    QVERIFY(res2.error.isEmpty());
}

QTEST_GUILESS_MAIN(TestIoPcd)
#include "test_io_pcd.moc"
