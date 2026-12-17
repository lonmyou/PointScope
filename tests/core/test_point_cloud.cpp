#include "pcv/core/point_cloud.h"

#include <QtTest>

#include <cmath>
#include <limits>

using namespace pcv;

namespace {

Mat4d translation(double tx, double ty, double tz)
{
    Mat4d m;
    m(0, 3) = tx;
    m(1, 3) = ty;
    m(2, 3) = tz;
    return m;
}

Mat4d rotationZ90()
{
    // Maps (1,0,0) -> (0,1,0), (0,1,0) -> (-1,0,0)
    return Mat4d::fromRowMajor({0, -1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1});
}

bool near(double a, double b, double eps = 1e-5)
{
    return std::abs(a - b) <= eps;
}

} // namespace

class TestPointCloud : public QObject {
    Q_OBJECT

private slots:
    void emptyCloud();
    void worldPointsRecomputeOrigin();
    void worldPointsKeepOrigin();
    void setPointsKeepsOrigin();
    void addWorldPointUsesOrigin();
    void validationErrors_data();
    void validationErrors();
    void accessorsAndElevation();
    void labelsAndNames();
    void builderCopyFromCloud();
    void transformCloud();
    void transformNormals();
    void transformNonFiniteMatrixReturnsNull();
    void immutableSharedData();
};

void TestPointCloud::emptyCloud()
{
    PointCloudBuilder b;
    QString err = QStringLiteral("x");
    PointCloudData::Ptr cloud = b.build(&err);
    QVERIFY(cloud != nullptr);
    QVERIFY(err.isEmpty());
    QCOMPARE(cloud->size(), size_t(0));
    QVERIFY(cloud->empty());
    QVERIFY(!cloud->hasNormals());
    QVERIFY(!cloud->hasColors());
    QVERIFY(!cloud->bounds().isValid());
    QCOMPARE(cloud->worldPoint(0).x, 0.0);
    QCOMPARE(cloud->worldPoint(5).y, 0.0);
    QVERIFY(cloud->scalarFields().isEmpty());
    QCOMPARE(cloud->colorScalarFields(), QStringList{QStringLiteral("elevation")});
    QVERIFY(cloud->scalars(QStringLiteral("nope")).empty());
    QVERIFY(cloud->labels(QStringLiteral("nope")).empty());
    QVERIFY(cloud->labelNames(QStringLiteral("nope")).isEmpty());
    QVERIFY(cloud->uniqueLabels(QStringLiteral("nope")).isEmpty());
    QVERIFY(std::isnan(cloud->scalarValue(QStringLiteral("elevation"), 0)));
    QVERIFY(std::isnan(cloud->scalarValue(QStringLiteral("missing"), 0)));
}

void TestPointCloud::worldPointsRecomputeOrigin()
{
    PointCloudBuilder b;
    const std::vector<Vec3d> world = {{10.0, 20.0, 30.0}, {13.0, 24.0, 26.0}, {11.5, 18.0, 33.0}};
    b.setWorldPoints(world, true);
    const Vec3d org = b.origin();
    QCOMPARE(org.x, 10.0);
    QCOMPARE(org.y, 20.0);
    QCOMPARE(org.z, 30.0);
    PointCloudData::Ptr cloud = b.build();
    QVERIFY(cloud != nullptr);
    QCOMPARE(cloud->size(), size_t(3));
    const Vec3f& p0 = cloud->points()[0];
    QCOMPARE(p0.x, 0.0f);
    QCOMPARE(p0.y, 0.0f);
    QCOMPARE(p0.z, 0.0f);
    for (size_t i = 0; i < world.size(); ++i) {
        const Vec3d got = cloud->worldPoint(i);
        QVERIFY(near(got.x, world[i].x, 1e-4));
        QVERIFY(near(got.y, world[i].y, 1e-4));
        QVERIFY(near(got.z, world[i].z, 1e-4));
    }

    // Empty world points reset origin to zero.
    b.setWorldPoints({}, true);
    QCOMPARE(b.origin().x, 0.0);
    QCOMPARE(b.origin().y, 0.0);
    QCOMPARE(b.origin().z, 0.0);
    QCOMPARE(b.pointCount(), size_t(0));
}

void TestPointCloud::worldPointsKeepOrigin()
{
    PointCloudBuilder b;
    b.setOrigin({1.0, 2.0, 3.0});
    b.setWorldPoints({{5.0, 7.0, 9.0}, {2.0, 2.0, 2.0}}, false);
    QCOMPARE(b.origin().x, 1.0);
    QCOMPARE(b.origin().y, 2.0);
    QCOMPARE(b.origin().z, 3.0);
    QCOMPARE(b.points().size(), size_t(2));
    QCOMPARE(b.points()[0].x, 4.0f);
    QCOMPARE(b.points()[0].y, 5.0f);
    QCOMPARE(b.points()[0].z, 6.0f);
    QCOMPARE(b.points()[1].x, 1.0f);
    QCOMPARE(b.points()[1].y, 0.0f);
    QCOMPARE(b.points()[1].z, -1.0f);

    PointCloudData::Ptr cloud = b.build();
    QVERIFY(cloud != nullptr);
    const Bounds bounds = cloud->bounds();
    QVERIFY(bounds.isValid());
    QCOMPARE(bounds.min.x, 2.0);
    QCOMPARE(bounds.min.y, 2.0);
    QCOMPARE(bounds.min.z, 2.0);
    QCOMPARE(bounds.max.x, 5.0);
    QCOMPARE(bounds.max.y, 7.0);
    QCOMPARE(bounds.max.z, 9.0);
    // Out-of-range worldPoint returns {0,0,0}.
    QCOMPARE(cloud->worldPoint(2).x, 0.0);
    QCOMPARE(cloud->worldPoint(2).y, 0.0);
    QCOMPARE(cloud->worldPoint(2).z, 0.0);
}

void TestPointCloud::setPointsKeepsOrigin()
{
    PointCloudBuilder b;
    b.setOrigin({100.0, 200.0, 300.0});
    b.setWorldPoints({{110.0, 220.0, 330.0}}, true);
    QCOMPARE(b.origin().x, 110.0);
    b.setPoints({{1.0f, 2.0f, 3.0f}, {4.0f, 5.0f, 6.0f}});
    QCOMPARE(b.origin().x, 110.0);
    QCOMPARE(b.origin().y, 220.0);
    QCOMPARE(b.origin().z, 330.0);
    QCOMPARE(b.pointCount(), size_t(2));
    QCOMPARE(b.points()[0].x, 1.0f);
}

void TestPointCloud::addWorldPointUsesOrigin()
{
    PointCloudBuilder b;
    b.setOrigin({10.0, 20.0, 30.0});
    b.addWorldPoint({12.0, 25.0, 28.0});
    b.addWorldPoint({10.0, 20.0, 30.0});
    QCOMPARE(b.pointCount(), size_t(2));
    QCOMPARE(b.points()[0].x, 2.0f);
    QCOMPARE(b.points()[0].y, 5.0f);
    QCOMPARE(b.points()[0].z, -2.0f);
    QCOMPARE(b.points()[1].x, 0.0f);
    QCOMPARE(b.origin().x, 10.0);
}

void TestPointCloud::validationErrors_data()
{
    QTest::addColumn<int>("kind");
    QTest::addColumn<QString>("expectedFragment");

    QTest::newRow("normal-size") << 0 << QStringLiteral("法线");
    QTest::newRow("color-size") << 1 << QStringLiteral("颜色");
    QTest::newRow("scalar-size") << 2 << QStringLiteral("标量");
    QTest::newRow("label-size") << 3 << QStringLiteral("标签");
    QTest::newRow("scalar-name-empty") << 4 << QStringLiteral("字段名");
    QTest::newRow("label-name-empty") << 5 << QStringLiteral("字段名");
    QTest::newRow("nonfinite-point") << 6 << QStringLiteral("非有限");
    QTest::newRow("nonfinite-normal") << 7 << QStringLiteral("非有限");
    QTest::newRow("nonfinite-origin") << 8 << QStringLiteral("非有限");
}

void TestPointCloud::validationErrors()
{
    QFETCH(int, kind);
    QFETCH(QString, expectedFragment);

    PointCloudBuilder b;
    b.setPoints({{0.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 1.0f}});
    switch (kind) {
    case 0:
        b.setNormals({{0.0f, 0.0f, 1.0f}});
        break;
    case 1:
        b.setColors({{1, 2, 3}});
        break;
    case 2:
        b.setScalar(QStringLiteral("intensity"), {1.0f});
        break;
    case 3:
        b.setLabels(QStringLiteral("cls"), {1});
        break;
    case 4:
        b.setScalar(QStringLiteral(""), {1.0f, 2.0f});
        break;
    case 5:
        b.setLabels(QStringLiteral("   "), {1, 2});
        break;
    case 6:
        b.setPoints({{0.0f, 0.0f, 0.0f}, {std::numeric_limits<float>::quiet_NaN(), 1.0f, 1.0f}});
        break;
    case 7:
        b.setNormals({{0.0f, 0.0f, 1.0f},
                      {std::numeric_limits<float>::infinity(), 0.0f, 0.0f}});
        break;
    case 8:
        b.setOrigin({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0});
        break;
    default:
        QFAIL("unknown case");
    }

    QString error;
    QVERIFY(!b.validate(&error));
    QVERIFY(!error.isEmpty());
    QVERIFY2(error.contains(expectedFragment),
             qPrintable(QStringLiteral("unexpected error: %1").arg(error)));
    QVERIFY(b.build(&error) == nullptr);
    QVERIFY(!error.isEmpty());
}

void TestPointCloud::accessorsAndElevation()
{
    PointCloudBuilder b;
    b.setOrigin({2.0, 3.0, 10.0});
    b.setPoints({{0.0f, 0.0f, 1.0f}, {1.0f, 2.0f, 5.0f}});
    b.setNormals({{0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f}});
    b.setColors({{10, 20, 30}, {40, 50, 60}});
    b.setScalar(QStringLiteral("intensity"), {0.5f, 1.5f});
    b.setScalar(QStringLiteral("elevation"), {999.0f, 888.0f});
    b.setScalar(QStringLiteral("score"), {7.0f, 8.0f});
    PointCloudData::Ptr cloud = b.build();
    QVERIFY(cloud != nullptr);

    QVERIFY(cloud->hasNormals());
    QVERIFY(cloud->hasColors());
    QCOMPARE(cloud->normals().size(), size_t(2));
    QCOMPARE(cloud->colors()[1].r, quint8(40));
    QCOMPARE(cloud->scalarFields(),
             QStringList({QStringLiteral("intensity"), QStringLiteral("elevation"),
                          QStringLiteral("score")}));
    QVERIFY(cloud->hasScalar(QStringLiteral("intensity")));
    QVERIFY(!cloud->hasScalar(QStringLiteral("missing")));
    QCOMPARE(cloud->colorScalarFields(),
             QStringList({QStringLiteral("elevation"), QStringLiteral("intensity"),
                          QStringLiteral("score")}));

    // elevation always uses world-space z, ignoring any stored scalar named elevation.
    QVERIFY(near(cloud->scalarValue(QStringLiteral("elevation"), 0), 11.0, 1e-4));
    QVERIFY(near(cloud->scalarValue(QStringLiteral("elevation"), 1), 15.0, 1e-4));
    QVERIFY(near(cloud->scalarValue(QStringLiteral("intensity"), 1), 1.5, 1e-5));
    QVERIFY(near(cloud->scalarValue(QStringLiteral("score"), 0), 7.0, 1e-5));
    QVERIFY(std::isnan(cloud->scalarValue(QStringLiteral("missing"), 0)));
    QVERIFY(std::isnan(cloud->scalarValue(QStringLiteral("intensity"), 2)));
    QVERIFY(std::isnan(cloud->scalarValue(QStringLiteral("elevation"), 2)));
    QVERIFY(cloud->scalars(QStringLiteral("missing")).empty());
}

void TestPointCloud::labelsAndNames()
{
    PointCloudBuilder b;
    b.setPoints({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}});
    QMap<qint32, QString> names;
    names[3] = QStringLiteral("建筑");
    names[1] = QStringLiteral("地面");
    b.setLabels(QStringLiteral("classification"), {3, 1, 3, 1}, names);
    b.setLabels(QStringLiteral("other"), {9, 9, 2, 2});
    PointCloudData::Ptr cloud = b.build();
    QVERIFY(cloud != nullptr);
    QCOMPARE(cloud->labelFields(),
             QStringList({QStringLiteral("classification"), QStringLiteral("other")}));
    QVERIFY(cloud->hasLabels(QStringLiteral("classification")));
    QVERIFY(!cloud->hasLabels(QStringLiteral("nope")));
    QCOMPARE(cloud->labels(QStringLiteral("classification")).size(), size_t(4));
    QCOMPARE(cloud->uniqueLabels(QStringLiteral("classification")), QList<qint32>({1, 3}));
    QCOMPARE(cloud->uniqueLabels(QStringLiteral("other")), QList<qint32>({2, 9}));
    const QMap<qint32, QString> gotNames = cloud->labelNames(QStringLiteral("classification"));
    QCOMPARE(gotNames.size(), 2);
    QCOMPARE(gotNames.value(1), QStringLiteral("地面"));
    QCOMPARE(gotNames.value(3), QStringLiteral("建筑"));
    QVERIFY(cloud->labelNames(QStringLiteral("other")).isEmpty());
    QVERIFY(cloud->labelNames(QStringLiteral("missing")).isEmpty());
    QVERIFY(cloud->uniqueLabels(QStringLiteral("missing")).isEmpty());
}

void TestPointCloud::builderCopyFromCloud()
{
    PointCloudBuilder b;
    b.setOrigin({1, 2, 3});
    b.setPoints({{4, 5, 6}, {7, 8, 9}});
    b.setNormals({{0, 0, 1}, {0, 1, 0}});
    b.setColors({{1, 2, 3}, {4, 5, 6}});
    b.setScalar(QStringLiteral("s"), {1.0f, 2.0f});
    b.setLabels(QStringLiteral("l"), {10, 20}, {{10, QStringLiteral("十")}});
    const PointCloudData::Ptr original = b.build();
    QVERIFY(original);

    PointCloudBuilder copy(*original);
    copy.setPoints({{0, 0, 0}});
    copy.setNormals({{1, 0, 0}});
    copy.setColors({{7, 8, 9}});
    copy.setScalar(QStringLiteral("s"), {42.0f});
    copy.setLabels(QStringLiteral("l"), {99}, {{99, QStringLiteral("九九")}});

    QCOMPARE(original->size(), size_t(2));
    QCOMPARE(original->origin().x, 1.0);
    QCOMPARE(original->scalars(QStringLiteral("s"))[0], 1.0f);
    QCOMPARE(original->labels(QStringLiteral("l"))[0], qint32(10));
    QCOMPARE(original->labelNames(QStringLiteral("l")).value(10), QStringLiteral("十"));
    QCOMPARE(original->normals().size(), size_t(2));

    PointCloudData::Ptr modified = copy.build();
    QVERIFY(modified);
    QCOMPARE(modified->size(), size_t(1));
    QCOMPARE(modified->scalars(QStringLiteral("s"))[0], 42.0f);
    QCOMPARE(modified->labelNames(QStringLiteral("l")).value(99), QStringLiteral("九九"));
}

void TestPointCloud::transformCloud()
{
    PointCloudBuilder b;
    b.setOrigin({1.0, 2.0, 3.0});
    b.setPoints({{1.0f, 0.0f, 0.0f}, {0.0f, 2.0f, 0.0f}});
    b.setColors({{5, 6, 7}, {8, 9, 10}});
    b.setScalar(QStringLiteral("intensity"), {0.25f, 0.75f});
    b.setLabels(QStringLiteral("cls"), {1, 2}, {{1, QStringLiteral("A")}, {2, QStringLiteral("B")}});
    const PointCloudData::Ptr src = b.build();
    QVERIFY(src);

    const Mat4d rot = rotationZ90();
    const Mat4d trans = translation(5.0, -1.0, 2.0);
    const Mat4d t = trans * rot;
    const PointCloudData::Ptr out = transformPointCloud(*src, t);
    QVERIFY(out);

    // origin transformed as a point.
    const Vec3d expectedOrigin = t.mapPoint(src->origin());
    QVERIFY(near(out->origin().x, expectedOrigin.x));
    QVERIFY(near(out->origin().y, expectedOrigin.y));
    QVERIFY(near(out->origin().z, expectedOrigin.z));

    // world points follow world-space transform.
    for (size_t i = 0; i < src->size(); ++i) {
        const Vec3d expected = t.mapPoint(src->worldPoint(i));
        const Vec3d actual = out->worldPoint(i);
        QVERIFY(near(actual.x, expected.x, 1e-4));
        QVERIFY(near(actual.y, expected.y, 1e-4));
        QVERIFY(near(actual.z, expected.z, 1e-4));
    }
    // local point = linear part on old local point.
    const Vec3d local0 = t.mapDirection({1.0, 0.0, 0.0});
    QVERIFY(near(out->points()[0].x, local0.x, 1e-4));
    QVERIFY(near(out->points()[0].y, local0.y, 1e-4));
    QVERIFY(near(out->points()[0].z, local0.z, 1e-4));

    // Fields and maps preserved.
    QCOMPARE(out->colors()[1].b, quint8(10));
    QCOMPARE(out->scalarFields(), QStringList{QStringLiteral("intensity")});
    QCOMPARE(out->scalars(QStringLiteral("intensity"))[0], 0.25f);
    QCOMPARE(out->labelFields(), QStringList{QStringLiteral("cls")});
    QCOMPARE(out->labels(QStringLiteral("cls"))[1], qint32(2));
    QCOMPARE(out->labelNames(QStringLiteral("cls")).value(2), QStringLiteral("B"));
}

void TestPointCloud::transformNormals()
{
    PointCloudBuilder b;
    b.setPoints({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});
    // (1) unit normal along +x, (2) zero normal, (3) non-unit normal (0,0,5)
    b.setNormals({{1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 5.0f}});
    const PointCloudData::Ptr src = b.build();
    QVERIFY(src);

    // Use uniform scale 3 combined with rotation and translation.
    Mat4d uniform = translation(10.0, 20.0, 30.0);
    const Mat4d rot = rotationZ90();
    uniform(0, 0) = 3.0 * rot(0, 0);
    uniform(0, 1) = 3.0 * rot(0, 1);
    uniform(1, 0) = 3.0 * rot(1, 0);
    uniform(1, 1) = 3.0 * rot(1, 1);
    uniform(2, 2) = 3.0;

    const PointCloudData::Ptr out = transformPointCloud(*src, uniform);
    QVERIFY(out);
    QCOMPARE(out->normals().size(), size_t(3));
    // +x rotated 90deg around z -> +y
    QVERIFY(near(out->normals()[0].x, 0.0, 1e-5));
    QVERIFY(near(out->normals()[0].y, 1.0, 1e-5));
    QVERIFY(near(out->normals()[0].z, 0.0, 1e-5));
    const float len0 = std::sqrt(out->normals()[0].x * out->normals()[0].x +
                                 out->normals()[0].y * out->normals()[0].y +
                                 out->normals()[0].z * out->normals()[0].z);
    QVERIFY(near(len0, 1.0, 1e-5));
    // Zero normal stays zero.
    QCOMPARE(out->normals()[1].x, 0.0f);
    QCOMPARE(out->normals()[1].y, 0.0f);
    QCOMPARE(out->normals()[1].z, 0.0f);
    // Non-unit +z normal normalized.
    QVERIFY(near(out->normals()[2].x, 0.0, 1e-5));
    QVERIFY(near(out->normals()[2].y, 0.0, 1e-5));
    QVERIFY(near(out->normals()[2].z, 1.0, 1e-5));

    // Degenerate (singular) matrix maps normals to zero without NaN.
    Mat4d singular;
    singular(0, 0) = 0.0;
    singular(1, 1) = 0.0;
    singular(2, 2) = 0.0;
    const PointCloudData::Ptr collapsed = transformPointCloud(*src, singular);
    QVERIFY(collapsed);
    for (const Vec3f& n : collapsed->normals()) {
        QVERIFY(std::isfinite(n.x));
        QVERIFY(std::isfinite(n.y));
        QVERIFY(std::isfinite(n.z));
        QCOMPARE(n.x, 0.0f);
        QCOMPARE(n.y, 0.0f);
        QCOMPARE(n.z, 0.0f);
    }
}

void TestPointCloud::transformNonFiniteMatrixReturnsNull()
{
    PointCloudBuilder b;
    b.setPoints({{0, 0, 0}});
    const PointCloudData::Ptr src = b.build();
    QVERIFY(src);

    Mat4d m;
    m(0, 3) = std::numeric_limits<double>::quiet_NaN();
    QVERIFY(transformPointCloud(*src, m) == nullptr);

    Mat4d inf;
    inf(2, 2) = std::numeric_limits<double>::infinity();
    QVERIFY(transformPointCloud(*src, inf) == nullptr);

    // Empty cloud with valid transform succeeds.
    PointCloudBuilder eb;
    const PointCloudData::Ptr empty = eb.build();
    const PointCloudData::Ptr transformed = transformPointCloud(*empty, translation(1, 2, 3));
    QVERIFY(transformed);
    QVERIFY(transformed->empty());
    QCOMPARE(transformed->origin().x, 1.0);
    QCOMPARE(transformed->origin().y, 2.0);
    QCOMPARE(transformed->origin().z, 3.0);
}

void TestPointCloud::immutableSharedData()
{
    PointCloudBuilder b;
    b.setPoints({{0, 0, 0}, {1, 0, 0}});
    const PointCloudData::Ptr cloud = b.build();
    QVERIFY(cloud);

    // Builder mutation after build does not affect the built payload.
    b.setPoints({{9, 9, 9}});
    QCOMPARE(cloud->size(), size_t(2));
    QCOMPARE(cloud->points()[0].x, 0.0f);

    const PointCloudData::Ptr shared = cloud;
    QCOMPARE(shared.get(), cloud.get());
    QCOMPARE(shared->size(), cloud->size());
}

QTEST_GUILESS_MAIN(TestPointCloud)
#include "test_point_cloud.moc"
