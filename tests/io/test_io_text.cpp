#include <QtTest>

#include "pcv/core/point_cloud.h"
#include "pcv/io/cloud_io.h"

#include <QFile>
#include <QTemporaryDir>

#include <cmath>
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

bool near(double a, double b, double eps)
{
    return std::fabs(a - b) <= eps;
}

QStringList readLines(const QString& path)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly))
        return {};
    QStringList lines;
    while (!f.atEnd()) {
        QString line = QString::fromUtf8(f.readLine());
        line.remove(QLatin1Char('\r'));
        line.remove(QLatin1Char('\n'));
        lines << line;
    }
    return lines;
}

} // namespace

class TestIoText : public QObject {
    Q_OBJECT
private slots:
    void previewDetection();
    void previewErrorsAndEmpty();
    void loadCsvAutoHeader();
    void loadCsvNumericFallback();
    void loadCsvCaseInsensitiveAndSemicolon();
    void loadNoHeaderWhitespace();
    void loadExplicitMapping();
    void loadSkipsBadRowsAndNonFinite();
    void loadErrors();
    void exportCsvAndRoundTrip();
    void exportXyzAndTxt();
    void cancelCallbacks();
};

void TestIoText::previewDetection()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());

    {
        const QString p = dir.filePath(QStringLiteral("tab.csv"));
        QVERIFY(writeFile(p, "x\ty\tz\n1\t2\t3\n4\t5\t6\n"));
        QString err = QStringLiteral("old");
        const CsvPreview pv = CloudIO::previewCsv(p, &err);
        QVERIFY2(err.isEmpty(), qPrintable(err));
        QCOMPARE(pv.delimiter, QStringLiteral("\t"));
        QVERIFY(pv.hasHeader);
        QCOMPARE(pv.columns, QStringList({"x", "y", "z"}));
        QCOMPARE(pv.sampleRowCount, 2);
    }
    {
        const QString p = dir.filePath(QStringLiteral("comma.csv"));
        QVERIFY(writeFile(p, "1,2,3\n4,5,6\n"));
        const CsvPreview pv = CloudIO::previewCsv(p);
        QCOMPARE(pv.delimiter, QStringLiteral(","));
        QVERIFY(!pv.hasHeader);
        QCOMPARE(pv.columns, QStringList({"列 1", "列 2", "列 3"}));
        QCOMPARE(pv.sampleRowCount, 2);
    }
    {
        const QString p = dir.filePath(QStringLiteral("semi.csv"));
        QVERIFY(writeFile(p, "# comment\na;b;c\n1;2;3\n"));
        const CsvPreview pv = CloudIO::previewCsv(p);
        QCOMPARE(pv.delimiter, QStringLiteral(";"));
        QVERIFY(pv.hasHeader);
        QCOMPARE(pv.columns, QStringList({"a", "b", "c"}));
        QCOMPARE(pv.sampleRowCount, 1);
    }
    {
        const QString p = dir.filePath(QStringLiteral("space.xyz"));
        QVERIFY(writeFile(p, "x y z\n1 2 3\n"));
        const CsvPreview pv = CloudIO::previewCsv(p);
        QCOMPARE(pv.delimiter, QStringLiteral(" "));
        QVERIFY(pv.hasHeader);
        QCOMPARE(pv.columns, QStringList({"x", "y", "z"}));
        QCOMPARE(pv.sampleRowCount, 1);
    }
    {
        // NaN counts as numeric when detecting a header.
        const QString p = dir.filePath(QStringLiteral("nan.csv"));
        QVERIFY(writeFile(p, "1e3, -2.5, NaN\n4,5,6\n"));
        const CsvPreview pv = CloudIO::previewCsv(p);
        QVERIFY(!pv.hasHeader);
        QCOMPARE(pv.columns.size(), 3);
        QCOMPARE(pv.sampleRowCount, 2);
    }
    {
        // Sample row count is capped at 10.
        const QString p = dir.filePath(QStringLiteral("many.csv"));
        QByteArray data = "x,y,z\n";
        for (int i = 0; i < 15; ++i)
            data += QByteArray::number(i) + ",1,2\n";
        QVERIFY(writeFile(p, data));
        const CsvPreview pv = CloudIO::previewCsv(p);
        QVERIFY(pv.hasHeader);
        QCOMPARE(pv.sampleRowCount, 10);
    }
    {
        // Empty header column names get fallback display names.
        const QString p = dir.filePath(QStringLiteral("emptycol.csv"));
        QVERIFY(writeFile(p, "x,,z\n1,2,3\n"));
        const CsvPreview pv = CloudIO::previewCsv(p);
        QVERIFY(pv.hasHeader);
        QCOMPARE(pv.columns, QStringList({"x", "列 2", "z"}));
    }
}

void TestIoText::previewErrorsAndEmpty()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    {
        QString err;
        const CsvPreview pv =
            CloudIO::previewCsv(dir.filePath(QStringLiteral("missing.csv")), &err);
        QVERIFY(!err.isEmpty());
        QVERIFY(err.contains(QStringLiteral("无法打开")));
        QVERIFY(pv.columns.isEmpty());
    }
    {
        const QString p = dir.filePath(QStringLiteral("empty.csv"));
        QVERIFY(writeFile(p, ""));
        QString err = QStringLiteral("old");
        const CsvPreview pv = CloudIO::previewCsv(p, &err);
        QVERIFY(err.isEmpty());
        QVERIFY(!pv.hasHeader);
        QVERIFY(pv.columns.isEmpty());
        QCOMPARE(pv.sampleRowCount, 0);
    }
}

void TestIoText::loadCsvAutoHeader()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("cloud.csv"));
    const QByteArray content =
        "x,y,z,nx,ny,nz,r,g,b,intensity,classification\n"
        "1,2,3,0,0,1,300,128.4,-5,10.5,2.4\n"
        "# comment\n"
        "4,5,6,0,1,0,10,20,30,-2.5,7.6\n"
        "bad,row,here,0,0,0,1,2,3,4,5\n"
        "5,NaN,7,0,0,1,1,2,3,4,5\n"
        "8,9,10,0,0,1,1,2,3,4,5\n";
    QVERIFY(writeFile(path, content));

    QVector<float> fractions;
    QStringList stages;
    const LoadResult res = CloudIO::load(path, {},
                                         [&](float f, const QString& s) {
                                             fractions.push_back(f);
                                             stages << s;
                                         });
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(3));
    QVERIFY(near(res.data->worldPoint(0).x, 1.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(0).y, 2.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(0).z, 3.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(1).x, 4.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(2).x, 8.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(2).y, 9.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(2).z, 10.0, 1e-9));

    QVERIFY(res.data->hasNormals());
    QVERIFY(near(res.data->normals()[0].z, 1.0, 1e-6));
    QVERIFY(near(res.data->normals()[1].y, 1.0, 1e-6));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[0].r, quint8(255)); // 300 clamped
    QCOMPARE(res.data->colors()[0].g, quint8(128)); // 128.4 rounded
    QCOMPARE(res.data->colors()[0].b, quint8(0));   // -5 clamped
    QCOMPARE(res.data->colors()[1].r, quint8(10));
    QCOMPARE(res.data->colors()[1].g, quint8(20));
    QCOMPARE(res.data->colors()[1].b, quint8(30));
    QVERIFY(res.data->hasScalar(QStringLiteral("intensity")));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[0], 10.5, 1e-5));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[1], -2.5, 1e-5));
    QVERIFY(res.data->hasLabels(QStringLiteral("classification")));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[0], qint32(2));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[1], qint32(8));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[2], qint32(5));

    QVERIFY(!fractions.isEmpty());
    QVERIFY(near(fractions.first(), 0.0, 1e-6));
    QVERIFY(near(fractions.last(), 1.0, 1e-6));
    for (int i = 1; i < fractions.size(); ++i)
        QVERIFY(fractions[i] >= fractions[i - 1]);
    QVERIFY(!stages.isEmpty());
}

void TestIoText::loadCsvNumericFallback()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("fallback.csv"));
    QVERIFY(writeFile(path, "alpha,beta,gamma,delta\n10,20,30,40\n11,21,31,41\n"));
    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(2));
    QVERIFY(near(res.data->worldPoint(0).x, 10.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(0).y, 20.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(0).z, 30.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(1).x, 11.0, 1e-9));
}

void TestIoText::loadCsvCaseInsensitiveAndSemicolon()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("upper.csv"));
    QVERIFY(writeFile(path,
                      "X;Y;Z;Red;Green;Blue;Intensity;Class\n"
                      "1;2;3;100;150;200;12.5;3\n"));
    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(1));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[0].r, quint8(100));
    QCOMPARE(res.data->colors()[0].g, quint8(150));
    QCOMPARE(res.data->colors()[0].b, quint8(200));
    QVERIFY(res.data->hasScalar(QStringLiteral("intensity")));
    QVERIFY(res.data->hasLabels(QStringLiteral("classification")));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[0], qint32(3));
}

void TestIoText::loadNoHeaderWhitespace()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("cloud.xyz"));
    QVERIFY(writeFile(path, "1 2 3\n4 5 6\n"));
    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(2));
    QVERIFY(near(res.data->worldPoint(0).x, 1.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(1).z, 6.0, 1e-9));
    QVERIFY(!res.data->hasNormals());
    QVERIFY(!res.data->hasColors());
    QVERIFY(res.data->scalarFields().isEmpty());
    QVERIFY(res.data->labelFields().isEmpty());
}

void TestIoText::loadExplicitMapping()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("mapped.csv"));
    const QByteArray content =
        "# metadata\n"
        "1;2;3;100;150;200;12.5;3\n"
        "7;8;9;10;20;30;15.5;4\n";
    QVERIFY(writeFile(path, content));

    LoadOptions opt;
    opt.csv.delimiter = QStringLiteral(";");
    opt.csv.hasHeader = false;
    opt.csv.xColumn = 0;
    opt.csv.yColumn = 1;
    opt.csv.zColumn = 2;
    opt.csv.redColumn = 3;
    opt.csv.greenColumn = 4;
    opt.csv.blueColumn = 5;
    opt.csv.intensityColumn = 6;
    opt.csv.classificationColumn = 7;
    const LoadResult res = CloudIO::load(path, opt);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(2));
    QVERIFY(near(res.data->worldPoint(0).x, 1.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(1).z, 9.0, 1e-9));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[0].r, quint8(100));
    QCOMPARE(res.data->colors()[0].g, quint8(150));
    QCOMPARE(res.data->colors()[0].b, quint8(200));
    QCOMPARE(res.data->colors()[1].r, quint8(10));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[1], 15.5, 1e-5));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[1], qint32(4));

    // hasHeader = true skips the first content line.
    const QString path2 = dir.filePath(QStringLiteral("mapped_header.csv"));
    QVERIFY(writeFile(path2, "skip;me;too\n1;2;3;4;5;6;7;8\n9;10;11;12;13;14;15;16\n"));
    opt.csv.hasHeader = true;
    const LoadResult res2 = CloudIO::load(path2, opt);
    QVERIFY2(res2.ok(), qPrintable(res2.error));
    QCOMPARE(res2.data->size(), size_t(2));
    QVERIFY(near(res2.data->worldPoint(0).x, 1.0, 1e-9));
    QVERIFY(near(res2.data->worldPoint(1).x, 9.0, 1e-9));

    // Empty delimiter defaults to comma.
    const QString path3 = dir.filePath(QStringLiteral("comma_mapped.csv"));
    QVERIFY(writeFile(path3, "1,2,3\n4,5,6\n"));
    LoadOptions opt3;
    opt3.csv.delimiter = QString();
    opt3.csv.hasHeader = false;
    opt3.csv.xColumn = 0;
    opt3.csv.yColumn = 1;
    opt3.csv.zColumn = 2;
    const LoadResult res3 = CloudIO::load(path3, opt3);
    QVERIFY2(res3.ok(), qPrintable(res3.error));
    QCOMPARE(res3.data->size(), size_t(2));
}

void TestIoText::loadSkipsBadRowsAndNonFinite()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("badrows.csv"));
    QVERIFY(writeFile(path,
                      "x,y,z\n"
                      "1,2,3\n"
                      "1,2\n"
                      "x,2,3\n"
                      "nan,2,3\n"
                      "1,inf,3\n"
                      "4,5,6\n"));
    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(2));
    QVERIFY(near(res.data->worldPoint(0).x, 1.0, 1e-9));
    QVERIFY(near(res.data->worldPoint(1).x, 4.0, 1e-9));
}

void TestIoText::loadErrors()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    {
        const LoadResult res = CloudIO::load(dir.filePath(QStringLiteral("missing.csv")));
        QVERIFY(!res.ok());
        QVERIFY(!res.canceled);
        QVERIFY(res.error.contains(QStringLiteral("不存在")));
    }
    {
        const QString p = dir.filePath(QStringLiteral("two.csv"));
        QVERIFY(writeFile(p, "1 2\n3 4\n"));
        const LoadResult res = CloudIO::load(p);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("3 列")));
        QVERIFY(res.error.contains(QStringLiteral("第 1 行")));
    }
    {
        const QString p = dir.filePath(QStringLiteral("headeronly.csv"));
        QVERIFY(writeFile(p, "x,y,z\n"));
        const LoadResult res = CloudIO::load(p);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("未找到有效的点数据")));
    }
    {
        const QString p = dir.filePath(QStringLiteral("allbad.csv"));
        QVERIFY(writeFile(p, "x,y,z\nbad,2,3\n"));
        const LoadResult res = CloudIO::load(p);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("第 2 行")));
    }
    {
        const QString p = dir.filePath(QStringLiteral("incomplete_mapping.csv"));
        QVERIFY(writeFile(p, "1,2,3\n"));
        LoadOptions opt;
        opt.csv.xColumn = 0;
        opt.csv.yColumn = -1;
        opt.csv.zColumn = 2;
        const LoadResult res = CloudIO::load(p, opt);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("列映射")));
    }
    {
        const QString p = dir.filePath(QStringLiteral("empty.csv"));
        QVERIFY(writeFile(p, ""));
        const LoadResult res = CloudIO::load(p);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("未找到有效的点数据")));
    }
}

void TestIoText::exportCsvAndRoundTrip()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());

    std::vector<Vec3d> wp = {{1000.123456, 2000.5, 3000.25}, {1000.5, 2001.75, 3002.0}};
    PointCloudBuilder b;
    b.setWorldPoints(wp, true);
    b.setNormals({{0, 0, 1}, {0, 1, 0}});
    b.setColors({{10, 20, 30}, {200, 100, 50}});
    b.setScalar(QStringLiteral("intensity"), {12.5f, 7.25f});
    b.setScalar(QStringLiteral("curvature"), {0.25f, 0.5f});
    b.setLabels(QStringLiteral("classification"), {2, 5});
    b.setLabels(QStringLiteral("region"), {1, 2});
    QString err;
    PointCloudData::Ptr cloud = b.build(&err);
    QVERIFY2(cloud != nullptr, qPrintable(err));

    const QString path = dir.filePath(QStringLiteral("out.csv"));
    QVector<float> fractions;
    QVERIFY2(CloudIO::save(path, *cloud, &err, [&](float f, const QString&) {
                 fractions.push_back(f);
             }),
             qPrintable(err));
    QVERIFY(err.isEmpty());

    const QStringList lines = readLines(path);
    QCOMPARE(lines.size(), 3);
    QCOMPARE(lines.at(0), QStringLiteral(
                            "x,y,z,nx,ny,nz,r,g,b,intensity,curvature,classification,region"));
    QVERIFY(lines.at(1).startsWith(QStringLiteral("1000.123456,2000.500000,3000.250000,")));
    QVERIFY(lines.at(1).contains(QStringLiteral(",10,20,30,12.500000,0.250000,2,1")));
    QVERIFY(lines.at(2).contains(QStringLiteral(",200,100,50,7.250000,0.500000,5,2")));

    const LoadResult res = CloudIO::load(path);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(2));
    QVERIFY(near(res.data->worldPoint(0).x, 1000.123456, 1e-6));
    QVERIFY(near(res.data->worldPoint(0).y, 2000.5, 1e-6));
    QVERIFY(near(res.data->worldPoint(0).z, 3000.25, 1e-6));
    QVERIFY(near(res.data->worldPoint(1).x, 1000.5, 1e-4));
    QVERIFY(res.data->hasNormals());
    QVERIFY(near(res.data->normals()[1].y, 1.0, 1e-6));
    QVERIFY(res.data->hasColors());
    QCOMPARE(res.data->colors()[0].r, quint8(10));
    QCOMPARE(res.data->colors()[1].b, quint8(50));
    QVERIFY(res.data->hasScalar(QStringLiteral("intensity")));
    QVERIFY(near(res.data->scalars(QStringLiteral("intensity"))[0], 12.5, 1e-5));
    QVERIFY(res.data->hasLabels(QStringLiteral("classification")));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[0], qint32(2));
    QCOMPARE(res.data->labels(QStringLiteral("classification"))[1], qint32(5));
    QVERIFY(!fractions.isEmpty());
    QVERIFY(near(fractions.first(), 0.0, 1e-6));
    QVERIFY(near(fractions.last(), 1.0, 1e-6));

    // Empty cloud CSV writes header only.
    PointCloudBuilder eb;
    PointCloudData::Ptr empty = eb.build(&err);
    QVERIFY(empty != nullptr);
    const QString emptyPath = dir.filePath(QStringLiteral("empty_out.csv"));
    QVERIFY2(CloudIO::save(emptyPath, *empty, &err), qPrintable(err));
    const QStringList emptyLines = readLines(emptyPath);
    QCOMPARE(emptyLines.size(), 1);
    QCOMPARE(emptyLines.at(0), QStringLiteral("x,y,z"));
}

void TestIoText::exportXyzAndTxt()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    std::vector<Vec3d> wp = {{1000.123456, 2000.5, 3000.25}, {1000.5, 2001.75, 3002.0}};
    PointCloudBuilder b;
    b.setWorldPoints(wp, true);
    b.setColors({{1, 2, 3}, {4, 5, 6}});
    b.setScalar(QStringLiteral("intensity"), {1.0f, 2.0f});
    QString err;
    PointCloudData::Ptr cloud = b.build(&err);
    QVERIFY(cloud != nullptr);

    const QString xyzPath = dir.filePath(QStringLiteral("out.xyz"));
    QVERIFY2(CloudIO::save(xyzPath, *cloud, &err), qPrintable(err));
    const QStringList lines = readLines(xyzPath);
    QCOMPARE(lines.size(), 2);
    QCOMPARE(lines.at(0), QStringLiteral("1000.123456 2000.500000 3000.250000"));
    QVERIFY(lines.at(1).startsWith(QStringLiteral("1000.5")));
    QVERIFY(!lines.at(0).contains(QLatin1Char(',')));

    const LoadResult res = CloudIO::load(xyzPath);
    QVERIFY2(res.ok(), qPrintable(res.error));
    QCOMPARE(res.data->size(), size_t(2));
    QVERIFY(near(res.data->worldPoint(0).x, 1000.123456, 1e-6));
    QVERIFY(near(res.data->worldPoint(1).z, 3002.0, 1e-4));

    const QString txtPath = dir.filePath(QStringLiteral("out.txt"));
    QVERIFY2(CloudIO::save(txtPath, *cloud, &err), qPrintable(err));
    const QStringList txtLines = readLines(txtPath);
    QCOMPARE(txtLines.size(), 2);
    QCOMPARE(txtLines.at(0), QStringLiteral("1000.123456 2000.500000 3000.250000"));
    const LoadResult resTxt = CloudIO::load(txtPath);
    QVERIFY2(resTxt.ok(), qPrintable(resTxt.error));
    QCOMPARE(resTxt.data->size(), size_t(2));
}

void TestIoText::cancelCallbacks()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("valid.csv"));
    QByteArray data = "x,y,z\n";
    for (int i = 0; i < 200; ++i)
        data += QByteArray::number(i) + ",1,2\n";
    QVERIFY(writeFile(path, data));

    const LoadResult r0 =
        CloudIO::load(path, {}, {}, []() { return true; });
    QVERIFY(r0.canceled);
    QVERIFY(r0.data == nullptr);
    QVERIFY(r0.error.isEmpty());

    bool cancelNow = false;
    const LoadResult r1 = CloudIO::load(
        path, {},
        [&](float, const QString&) { cancelNow = true; },
        [&]() { return cancelNow; });
    QVERIFY(r1.canceled);
    QVERIFY(r1.data == nullptr);
    QVERIFY(r1.error.isEmpty());

    PointCloudBuilder b;
    b.setWorldPoints({{1, 2, 3}}, true);
    QString err;
    PointCloudData::Ptr cloud = b.build(&err);
    QVERIFY(cloud != nullptr);
    QVERIFY(!CloudIO::save(dir.filePath(QStringLiteral("cancel.csv")), *cloud, &err, {},
                           []() { return true; }));
    QVERIFY(err.contains(QStringLiteral("已取消")));
    QVERIFY(!CloudIO::save(dir.filePath(QStringLiteral("cancel.xyz")), *cloud, &err, {},
                           []() { return true; }));
    QVERIFY(err.contains(QStringLiteral("已取消")));
}

QTEST_GUILESS_MAIN(TestIoText)
#include "test_io_text.moc"
