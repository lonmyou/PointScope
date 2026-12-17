#include <QtTest>

#include "pcv/core/point_cloud.h"
#include "pcv/io/cloud_io.h"

#include <QFile>
#include <QTemporaryDir>

using namespace pcv;
using namespace pcv::io;

class TestIoDispatch : public QObject {
    Q_OBJECT
private slots:
    void formatDetection();
    void filtersAndNames();
    void loadDispatchErrors();
    void saveDispatchErrors();
};

void TestIoDispatch::formatDetection()
{
    QCOMPARE(formatFromPath(QStringLiteral("a.pcd")), FileFormat::Pcd);
    QCOMPARE(formatFromPath(QStringLiteral("A.PCD")), FileFormat::Pcd);
    QCOMPARE(formatFromPath(QStringLiteral("/tmp/x.PLY")), FileFormat::Ply);
    QCOMPARE(formatFromPath(QStringLiteral("x.CSV")), FileFormat::Csv);
    QCOMPARE(formatFromPath(QStringLiteral("x.xyz")), FileFormat::Xyz);
    QCOMPARE(formatFromPath(QStringLiteral("x.TXT")), FileFormat::Xyz);
    QCOMPARE(formatFromPath(QStringLiteral("x.las")), FileFormat::Las);
    QCOMPARE(formatFromPath(QStringLiteral("x.LAZ")), FileFormat::Laz);
    QCOMPARE(formatFromPath(QStringLiteral("x.pcd.bak")), FileFormat::Unknown);
    QCOMPARE(formatFromPath(QStringLiteral("noext")), FileFormat::Unknown);
    QCOMPARE(formatFromPath(QString()), FileFormat::Unknown);

    for (FileFormat f : {FileFormat::Pcd, FileFormat::Ply, FileFormat::Xyz, FileFormat::Csv,
                         FileFormat::Las, FileFormat::Laz, FileFormat::Unknown}) {
        QVERIFY(!formatName(f).isEmpty());
    }
    QCOMPARE(formatName(FileFormat::Pcd), QStringLiteral("PCD"));
    QCOMPARE(formatName(FileFormat::Laz), QStringLiteral("LAZ"));
    QCOMPARE(formatName(FileFormat::Unknown), QStringLiteral("未知格式"));
}

void TestIoDispatch::filtersAndNames()
{
    const QStringList imp = importNameFilters();
    QVERIFY(!imp.isEmpty());
    const QString joinedImp = imp.join(QLatin1Char(' '));
    QVERIFY(joinedImp.contains(QStringLiteral("*.pcd")));
    QVERIFY(joinedImp.contains(QStringLiteral("*.ply")));
    QVERIFY(joinedImp.contains(QStringLiteral("*.csv")));
    QVERIFY(joinedImp.contains(QStringLiteral("*.xyz")));
    QVERIFY(joinedImp.contains(QStringLiteral("*.txt")));
    QVERIFY(joinedImp.contains(QStringLiteral("*.las")));
    QVERIFY(joinedImp.contains(QStringLiteral("*.laz")));
    QVERIFY(joinedImp.contains(QStringLiteral("所有文件")));

    const QStringList exp = exportNameFilters();
    QVERIFY(!exp.isEmpty());
    const QString joinedExp = exp.join(QLatin1Char(' '));
    for (const char* ext : {"*.pcd", "*.ply", "*.csv", "*.xyz", "*.las", "*.laz"})
        QVERIFY2(joinedExp.contains(QString::fromLatin1(ext)), ext);
}

void TestIoDispatch::loadDispatchErrors()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());

    {
        const LoadResult res = CloudIO::load(QString());
        QVERIFY(!res.ok());
        QVERIFY(!res.error.isEmpty());
    }
    {
        const LoadResult res = CloudIO::load(dir.filePath(QStringLiteral("missing.pcd")));
        QVERIFY(!res.ok());
        QVERIFY(!res.canceled);
        QVERIFY(res.error.contains(QStringLiteral("不存在")));
    }
    {
        const QString p = dir.filePath(QStringLiteral("data.e57"));
        QFile f(p);
        QVERIFY(f.open(QIODevice::WriteOnly));
        f.write("abc");
        f.close();
        const LoadResult res = CloudIO::load(p);
        QVERIFY(!res.ok());
        QVERIFY(res.error.contains(QStringLiteral("不支持")));
        QVERIFY(res.error.contains(QStringLiteral("e57")));
    }
    {
        // A cancellation request wins for a valid file.
        const QString p = dir.filePath(QStringLiteral("valid.pcd"));
        QFile f(p);
        QVERIFY(f.open(QIODevice::WriteOnly));
        f.write("VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                "WIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n1 2 3\n");
        f.close();
        const LoadResult res = CloudIO::load(p, {}, {}, []() { return true; });
        QVERIFY(res.canceled);
        QVERIFY(res.data == nullptr);
        QVERIFY(res.error.isEmpty());
    }
}

void TestIoDispatch::saveDispatchErrors()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    PointCloudBuilder b;
    b.setWorldPoints({{1, 2, 3}}, true);
    QString err;
    PointCloudData::Ptr cloud = b.build(&err);
    QVERIFY2(cloud != nullptr, qPrintable(err));

    QVERIFY(!CloudIO::save(QString(), *cloud, &err));
    QVERIFY(!err.isEmpty());

    QVERIFY(!CloudIO::save(dir.filePath(QStringLiteral("out.unknown")), *cloud, &err));
    QVERIFY(err.contains(QStringLiteral("不支持")));

    QVERIFY(!CloudIO::save(dir.filePath(QStringLiteral("out.pcd")), *cloud, &err, {},
                           []() { return true; }));
    QVERIFY(err.contains(QStringLiteral("已取消")));

    QVERIFY(!CloudIO::save(dir.filePath(QStringLiteral("missing_dir/out.ply")), *cloud, &err));
    QVERIFY(!err.isEmpty());
}

QTEST_GUILESS_MAIN(TestIoDispatch)
#include "test_io_dispatch.moc"
