#include "pcv/core/point_cloud.h"
#include "pcv/algorithms/registry.h"

#include <QRegularExpression>
#include <QtTest>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

using namespace pcv;
using namespace pcv::algo;

namespace {

constexpr double kPi = 3.14159265358979323846;

Mat4d translation(double x, double y, double z)
{
    Mat4d m;
    m(0, 3) = x;
    m(1, 3) = y;
    m(2, 3) = z;
    return m;
}

Mat4d rotationX(double deg)
{
    const double a = deg * kPi / 180.0;
    const double c = std::cos(a), s = std::sin(a);
    Mat4d m;
    m(1, 1) = c;
    m(1, 2) = -s;
    m(2, 1) = s;
    m(2, 2) = c;
    return m;
}

Mat4d rotationY(double deg)
{
    const double a = deg * kPi / 180.0;
    const double c = std::cos(a), s = std::sin(a);
    Mat4d m;
    m(0, 0) = c;
    m(0, 2) = s;
    m(2, 0) = -s;
    m(2, 2) = c;
    return m;
}

Mat4d rotationZ(double deg)
{
    const double a = deg * kPi / 180.0;
    const double c = std::cos(a), s = std::sin(a);
    Mat4d m;
    m(0, 0) = c;
    m(0, 1) = -s;
    m(1, 0) = s;
    m(1, 1) = c;
    return m;
}

Mat4d rigid(double rxDeg, double ryDeg, double rzDeg, double tx, double ty, double tz)
{
    return translation(tx, ty, tz) * rotationZ(rzDeg) * rotationY(ryDeg) * rotationX(rxDeg);
}

Mat4d invertRigid(const Mat4d& m)
{
    Mat4d inv;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c)
            inv(r, c) = m(c, r);
    }
    const Vec3d t{m(0, 3), m(1, 3), m(2, 3)};
    const Vec3d rt = inv.mapDirection(t);
    inv(0, 3) = -rt.x;
    inv(1, 3) = -rt.y;
    inv(2, 3) = -rt.z;
    return inv;
}

double rotationAngleDeg(const Mat4d& a, const Mat4d& b)
{
    double trace = 0.0;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c)
            trace += a(r, c) * b(r, c);
    }
    const double cosAngle = std::max(-1.0, std::min(1.0, (trace - 1.0) * 0.5));
    return std::acos(cosAngle) * 180.0 / kPi;
}

double translationError(const Mat4d& a, const Mat4d& b)
{
    const double dx = a(0, 3) - b(0, 3);
    const double dy = a(1, 3) - b(1, 3);
    const double dz = a(2, 3) - b(2, 3);
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double rmsPointError(const Mat4d& transform, const std::vector<Vec3d>& points,
                     const std::vector<Vec3d>& expected)
{
    double sum = 0.0;
    const size_t n = std::min(points.size(), expected.size());
    for (size_t i = 0; i < n; ++i) {
        const Vec3d p = transform.mapPoint(points[i]);
        const double dx = p.x - expected[i].x;
        const double dy = p.y - expected[i].y;
        const double dz = p.z - expected[i].z;
        sum += dx * dx + dy * dy + dz * dz;
    }
    return n > 0 ? std::sqrt(sum / static_cast<double>(n)) : 0.0;
}

// Rich asymmetric structured scene: base slab + tower + small box + sphere.
std::vector<Vec3d> generateScene()
{
    std::mt19937 rng(20240617u);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    std::vector<Vec3d> pts;

    auto addBox = [&](const Vec3d& lo, const Vec3d& hi, double density) {
        const double dx = hi.x - lo.x;
        const double dy = hi.y - lo.y;
        const double dz = hi.z - lo.z;
        struct Face {
            double area;
            Vec3d origin;
            Vec3d uAxis;
            Vec3d vAxis;
        };
        const std::vector<Face> faces = {
            {dx * dy, {lo.x, lo.y, lo.z}, {dx, 0, 0}, {0, dy, 0}},
            {dx * dy, {lo.x, lo.y, hi.z}, {dx, 0, 0}, {0, dy, 0}},
            {dx * dz, {lo.x, lo.y, lo.z}, {dx, 0, 0}, {0, 0, dz}},
            {dx * dz, {lo.x, hi.y, lo.z}, {dx, 0, 0}, {0, 0, dz}},
            {dy * dz, {lo.x, lo.y, lo.z}, {0, dy, 0}, {0, 0, dz}},
            {dy * dz, {hi.x, lo.y, lo.z}, {0, dy, 0}, {0, 0, dz}},
        };
        for (const Face& f : faces) {
            const int count = std::max(1, static_cast<int>(std::lround(f.area * density)));
            for (int i = 0; i < count; ++i) {
                const double a = u(rng);
                const double b = u(rng);
                pts.push_back({f.origin.x + f.uAxis.x * a + f.vAxis.x * b,
                               f.origin.y + f.uAxis.y * a + f.vAxis.y * b,
                               f.origin.z + f.uAxis.z * a + f.vAxis.z * b});
            }
        }
    };

    addBox({-1.1, -0.65, 0.0}, {1.1, 0.65, 0.22}, 220.0);
    addBox({0.35, -0.25, 0.22}, {0.85, 0.25, 1.15}, 220.0);
    addBox({-0.65, -0.15, 0.22}, {-0.15, 0.35, 0.62}, 220.0);

    const Vec3d center{-0.55, -0.4, 0.52};
    const double radius = 0.28;
    const int sphereCount = 420;
    for (int i = 0; i < sphereCount; ++i) {
        const double z = 2.0 * u(rng) - 1.0;
        const double phi = 2.0 * kPi * u(rng);
        const double rxy = std::sqrt(std::max(0.0, 1.0 - z * z));
        pts.push_back({center.x + radius * rxy * std::cos(phi),
                       center.y + radius * rxy * std::sin(phi),
                       center.z + radius * z});
    }
    return pts;
}

std::vector<Vec3d> mapPoints(const std::vector<Vec3d>& pts, const Mat4d& m)
{
    std::vector<Vec3d> out;
    out.reserve(pts.size());
    for (const Vec3d& p : pts)
        out.push_back(m.mapPoint(p));
    return out;
}

PointCloudData::Ptr buildCloud(const std::vector<Vec3d>& worldPoints, bool withFields = false)
{
    PointCloudBuilder b;
    b.setWorldPoints(worldPoints, true);
    if (withFields) {
        const size_t n = worldPoints.size();
        std::vector<Vec3f> normals(n);
        std::vector<Color3u8> colors(n);
        std::vector<float> intensity(n);
        std::vector<qint32> labels(n);
        for (size_t i = 0; i < n; ++i) {
            const Vec3d& p = worldPoints[i];
            Vec3d nrm{p.x, p.y, p.z - 0.4};
            const double len = std::sqrt(nrm.x * nrm.x + nrm.y * nrm.y + nrm.z * nrm.z);
            if (len > 1e-12) {
                normals[i] = {static_cast<float>(nrm.x / len), static_cast<float>(nrm.y / len),
                              static_cast<float>(nrm.z / len)};
            } else {
                normals[i] = {0.0f, 0.0f, 1.0f};
            }
            colors[i] = {static_cast<quint8>(i % 256), static_cast<quint8>((i * 3) % 256),
                         static_cast<quint8>((i * 7) % 256)};
            intensity[i] = static_cast<float>(i) * 0.5f;
            labels[i] = static_cast<qint32>(i % 3);
        }
        b.setNormals(normals);
        b.setColors(colors);
        b.setScalar(QStringLiteral("intensity"), intensity);
        b.setLabels(QStringLiteral("classification"), labels,
                    {{0, QStringLiteral("地面")}, {1, QStringLiteral("植被")},
                     {2, QStringLiteral("建筑")}});
    }
    QString error;
    PointCloudData::Ptr data = b.build(&error);
    if (!data)
        qWarning() << "buildCloud failed:" << error;
    return data;
}

QStringList summaryLines(const QString& summary)
{
    return summary.split(QLatin1Char('\n'));
}

int countValidMatrixRows(const QString& summary)
{
    const QRegularExpression rowRe(QStringLiteral("^\\[([^\\]]+)\\]$"));
    int count = 0;
    for (const QString& raw : summaryLines(summary)) {
        const QString line = raw.trimmed();
        const QRegularExpressionMatch m = rowRe.match(line);
        if (!m.hasMatch())
            continue;
        const QStringList parts = m.captured(1).split(QLatin1Char(' '), Qt::SkipEmptyParts);
        if (parts.size() != 4)
            continue;
        bool ok = true;
        for (const QString& part : parts) {
            part.toDouble(&ok);
            if (!ok)
                break;
        }
        if (ok)
            ++count;
    }
    return count;
}

bool matchesFixed6(const QString& value)
{
    static const QRegularExpression re(QStringLiteral("^-?\\d+\\.\\d{6}$"));
    return re.match(value).hasMatch();
}

void verifyCommonOutput(const AlgorithmResult& result, const PointCloudData::Ptr& input,
                        const QString& expectedName)
{
    QVERIFY2(result.success, qPrintable(result.error));
    QVERIFY(!result.canceled);
    const AlgorithmOutput& out = result.output;
    QVERIFY(out.data != nullptr);
    QCOMPARE(out.data->size(), input->size());
    QCOMPARE(out.kind, LayerKind::Registered);
    QVERIFY(out.hasTransform);
    QCOMPARE(out.suggestedName, expectedName);

    QVERIFY(out.metrics.contains(QStringLiteral("fitness")));
    QVERIFY(out.metrics.contains(QStringLiteral("rmse")));
    QVERIFY(out.metrics.contains(QStringLiteral("iterations")));
    QVERIFY(out.metrics.contains(QStringLiteral("converged")));
    QVERIFY(out.metrics.contains(QStringLiteral("pointCount")));
    QVERIFY(matchesFixed6(out.metrics.value(QStringLiteral("fitness"))));
    QVERIFY(matchesFixed6(out.metrics.value(QStringLiteral("rmse"))));
    QVERIFY(out.metrics.value(QStringLiteral("iterations")).toInt() >= 0);
    const QString conv = out.metrics.value(QStringLiteral("converged"));
    QVERIFY(conv == QStringLiteral("true") || conv == QStringLiteral("false"));
    QCOMPARE(out.metrics.value(QStringLiteral("pointCount")),
             QString::number(static_cast<qulonglong>(input->size())));

    QVERIFY(out.summary.contains(QStringLiteral("源点数")));
    QVERIFY(out.summary.contains(QStringLiteral("目标点数")));
    QVERIFY(out.summary.contains(QStringLiteral("fitness")));
    QVERIFY(out.summary.contains(QStringLiteral("rmse")));
    QVERIFY(out.summary.contains(QStringLiteral("收敛")));
    QCOMPARE(countValidMatrixRows(out.summary), 4);
}

// Verify transformPointCloud(*input, transform) matches output.data and fields survive.
void verifyDataMatchesTransform(const AlgorithmResult& result, const PointCloudData::Ptr& input,
                                bool withFields)
{
    const AlgorithmOutput& out = result.output;
    PointCloudData::Ptr expected = transformPointCloud(*input, out.transform);
    QVERIFY(expected != nullptr);
    QCOMPARE(expected->size(), out.data->size());
    QCOMPARE(out.data->size(), input->size());
    QVERIFY(out.data->bounds().diagonal() > 0.0);

    for (size_t i = 0; i < input->size(); i += std::max<size_t>(1, input->size() / 50)) {
        const Vec3d a = expected->worldPoint(i);
        const Vec3d b = out.data->worldPoint(i);
        QVERIFY(std::abs(a.x - b.x) < 1e-4);
        QVERIFY(std::abs(a.y - b.y) < 1e-4);
        QVERIFY(std::abs(a.z - b.z) < 1e-4);
    }

    if (!withFields)
        return;
    QCOMPARE(out.data->colors().size(), input->colors().size());
    for (size_t i = 0; i < input->colors().size(); ++i) {
        QCOMPARE(out.data->colors()[i].r, input->colors()[i].r);
        QCOMPARE(out.data->colors()[i].g, input->colors()[i].g);
        QCOMPARE(out.data->colors()[i].b, input->colors()[i].b);
    }
    QVERIFY(out.data->hasScalar(QStringLiteral("intensity")));
    QCOMPARE(out.data->scalars(QStringLiteral("intensity")), input->scalars(QStringLiteral("intensity")));
    QVERIFY(out.data->hasLabels(QStringLiteral("classification")));
    QCOMPARE(out.data->labels(QStringLiteral("classification")),
             input->labels(QStringLiteral("classification")));
    QCOMPARE(out.data->labelNames(QStringLiteral("classification")),
             input->labelNames(QStringLiteral("classification")));

    QVERIFY(out.data->hasNormals());
    QCOMPARE(out.data->normals().size(), input->normals().size());
    for (size_t i = 0; i < input->normals().size(); i += std::max<size_t>(1, input->normals().size() / 25)) {
        const Vec3f n = out.data->normals()[i];
        const Vec3d rotated = out.transform.mapDirection(
            {input->normals()[i].x, input->normals()[i].y, input->normals()[i].z});
        const double len = std::sqrt(rotated.x * rotated.x + rotated.y * rotated.y +
                                     rotated.z * rotated.z);
        QVERIFY(len > 0.5);
        if (len > 1e-9) {
            QVERIFY(std::abs(n.x - rotated.x / len) < 1e-4);
            QVERIFY(std::abs(n.y - rotated.y / len) < 1e-4);
            QVERIFY(std::abs(n.z - rotated.z / len) < 1e-4);
        }
    }
}

AlgorithmRequest makeRequest(LayerId inputId, LayerId targetId, const QVariantMap& params = {})
{
    AlgorithmRequest req;
    req.inputLayer = inputId;
    req.targetLayer = targetId;
    req.params = params;
    return req;
}

} // namespace

class TestRegistration : public QObject {
    Q_OBJECT

private slots:
    void initTestCase();
    void registrySpecs();
    void invalidAndCancelInputs();
    void icpDefaultConverges();
    void icpInitialTransformAndFields();
    void gicpDefaultConverges();
    void gicpInitialTransform();
    void coarseSacIa();
    void deterministicRepeatedCalls();
    void notConvergedWarnings();
    void largeOriginPrecision();
};

void TestRegistration::initTestCase()
{
    registerRegistrationAlgorithms(AlgorithmRegistry::instance());
}

void TestRegistration::registrySpecs()
{
    AlgorithmRegistry& registry = AlgorithmRegistry::instance();

    const auto regSpecs = registry.specificationsByCategory(QStringLiteral("registration"));
    // Exactly the three registration algorithms from this module.
    for (const AlgorithmSpec& s : regSpecs) {
        QVERIFY(s.id == QStringLiteral("registration.coarse") ||
                s.id == QStringLiteral("registration.icp") ||
                s.id == QStringLiteral("registration.gicp"));
    }
    const QStringList expectedIds = {QStringLiteral("registration.coarse"),
                                     QStringLiteral("registration.icp"),
                                     QStringLiteral("registration.gicp")};
    for (const QString& id : expectedIds) {
        const AlgorithmSpec* spec = registry.specification(id);
        QVERIFY2(spec != nullptr, qPrintable(id));
        QCOMPARE(spec->category, QStringLiteral("registration"));
        QVERIFY(spec->requiresTargetLayer);
        QVERIFY(spec->supportsPreviewTransform);
        QVERIFY(!spec->name.isEmpty());
        QVERIFY(!spec->description.isEmpty());
        for (const ParamSpec& p : spec->params) {
            QVERIFY(!p.id.isEmpty());
            QVERIFY(!p.label.isEmpty());
            QVERIFY(!p.tooltip.isEmpty());
        }
    }

    {
        const AlgorithmSpec* spec = registry.specification(QStringLiteral("registration.coarse"));
        QCOMPARE(spec->name, QStringLiteral("粗配准（FPFH + SAC-IA）"));
        QStringList ids;
        for (const ParamSpec& p : spec->params)
            ids << p.id;
        QCOMPARE(ids, QStringList({QStringLiteral("voxelLeafSize"), QStringLiteral("normalRadius"),
                                   QStringLiteral("featureRadius"), QStringLiteral("maxIterations"),
                                   QStringLiteral("maxCorrespondenceDistance")}));
        const auto& ps = spec->params;
        QCOMPARE(ps[0].type, ParamType::Double);
        QCOMPARE(ps[0].defaultValue.toDouble(), 0.05);
        QCOMPARE(ps[0].minimum.toDouble(), 1e-6);
        QVERIFY(!ps[0].maximum.isValid());
        QCOMPARE(ps[1].defaultValue.toDouble(), 0.1);
        QCOMPARE(ps[1].minimum.toDouble(), 1e-6);
        QCOMPARE(ps[2].defaultValue.toDouble(), 0.25);
        QCOMPARE(ps[2].minimum.toDouble(), 1e-6);
        QCOMPARE(ps[3].type, ParamType::Int);
        QCOMPARE(ps[3].defaultValue.toInt(), 1000);
        QCOMPARE(ps[3].minimum.toInt(), 1);
        QCOMPARE(ps[3].maximum.toInt(), 1000000);
        QCOMPARE(ps[4].type, ParamType::Double);
        QCOMPARE(ps[4].defaultValue.toDouble(), 0.1);
        QCOMPARE(ps[4].minimum.toDouble(), 1e-6);
        QVERIFY(!ps[4].maximum.isValid());
    }

    {
        const AlgorithmSpec* spec = registry.specification(QStringLiteral("registration.icp"));
        QCOMPARE(spec->name, QStringLiteral("精配准（ICP）"));
        QStringList ids;
        for (const ParamSpec& p : spec->params)
            ids << p.id;
        QCOMPARE(ids, QStringList({QStringLiteral("maxCorrespondenceDistance"),
                                   QStringLiteral("maxIterations"),
                                   QStringLiteral("transformationEpsilon"),
                                   QStringLiteral("euclideanFitnessEpsilon")}));
        const auto& ps = spec->params;
        QCOMPARE(ps[0].type, ParamType::Double);
        QCOMPARE(ps[0].defaultValue.toDouble(), 0.1);
        QCOMPARE(ps[0].minimum.toDouble(), 1e-6);
        QCOMPARE(ps[1].type, ParamType::Int);
        QCOMPARE(ps[1].defaultValue.toInt(), 50);
        QCOMPARE(ps[1].minimum.toInt(), 1);
        QCOMPARE(ps[1].maximum.toInt(), 100000);
        QCOMPARE(ps[2].type, ParamType::Double);
        QCOMPARE(ps[2].defaultValue.toDouble(), 1e-8);
        QCOMPARE(ps[2].minimum.toDouble(), 0.0);
        QCOMPARE(ps[3].type, ParamType::Double);
        QCOMPARE(ps[3].defaultValue.toDouble(), 1e-6);
        QCOMPARE(ps[3].minimum.toDouble(), 0.0);
    }

    {
        const AlgorithmSpec* spec = registry.specification(QStringLiteral("registration.gicp"));
        QCOMPARE(spec->name, QStringLiteral("精配准（GICP）"));
        QStringList ids;
        for (const ParamSpec& p : spec->params)
            ids << p.id;
        QCOMPARE(ids, QStringList({QStringLiteral("correspondenceRandomness"),
                                   QStringLiteral("maxCorrespondenceDistance"),
                                   QStringLiteral("maxIterations"),
                                   QStringLiteral("transformationEpsilon"),
                                   QStringLiteral("euclideanFitnessEpsilon")}));
        const auto& ps = spec->params;
        QCOMPARE(ps[0].type, ParamType::Int);
        QCOMPARE(ps[0].defaultValue.toInt(), 20);
        QCOMPARE(ps[0].minimum.toInt(), 2);
        QCOMPARE(ps[0].maximum.toInt(), 1000);
        QCOMPARE(ps[1].type, ParamType::Double);
        QCOMPARE(ps[1].defaultValue.toDouble(), 0.1);
        QCOMPARE(ps[1].minimum.toDouble(), 1e-6);
        QCOMPARE(ps[2].type, ParamType::Int);
        QCOMPARE(ps[2].defaultValue.toInt(), 50);
        QCOMPARE(ps[2].minimum.toInt(), 1);
        QCOMPARE(ps[2].maximum.toInt(), 100000);
        QCOMPARE(ps[3].defaultValue.toDouble(), 1e-8);
        QCOMPARE(ps[3].minimum.toDouble(), 0.0);
        QCOMPARE(ps[4].defaultValue.toDouble(), 1e-6);
        QCOMPARE(ps[4].minimum.toDouble(), 0.0);
    }

    QVERIFY(!registry.contains(QStringLiteral("registration.unknown")));
}

void TestRegistration::invalidAndCancelInputs()
{
    AlgorithmRegistry& registry = AlgorithmRegistry::instance();
    const std::vector<Vec3d> scene = generateScene();
    const Mat4d truth = rigid(0.0, 0.0, 1.5, 0.03, -0.02, 0.01);
    auto target = buildCloud(scene);
    auto source = buildCloud(mapPoints(scene, invertRigid(truth)));
    QVERIFY(target && source);

    // Same source/target layer id.
    {
        AlgorithmRequest req = makeRequest(7, 7);
        auto res = registry.execute(QStringLiteral("registration.icp"), req, source, target);
        QVERIFY(!res.success);
        QCOMPARE(res.error, QStringLiteral("源图层与目标图层不能相同"));
    }

    // Insufficient point count.
    {
        auto small = buildCloud({{0, 0, 0}, {1, 0, 0}});
        QVERIFY(small != nullptr);
        AlgorithmRequest req = makeRequest(1, 2);
        auto res = registry.execute(QStringLiteral("registration.icp"), req, small, target);
        QVERIFY(!res.success);
        QVERIFY(!res.error.isEmpty());
        QVERIFY(res.error.contains(QStringLiteral("点数不足")));
    }
    {
        auto small = buildCloud({{0, 0, 0}, {0, 1, 0}, {0, 0, 1}});
        QVERIFY(small != nullptr);
        auto targetSmall = buildCloud({{0, 0, 0}, {0, 1, 0}});
        AlgorithmRequest req = makeRequest(1, 2);
        auto res = registry.execute(QStringLiteral("registration.gicp"), req, small, targetSmall);
        QVERIFY(!res.success);
        QVERIFY(res.error.contains(QStringLiteral("点数不足")));
    }

    // Null input / null target: either registry validation or algorithm rejects it.
    {
        AlgorithmRequest req = makeRequest(1, 2);
        auto res = registry.execute(QStringLiteral("registration.coarse"), req, nullptr, target);
        QVERIFY(!res.success);
        QVERIFY(!res.error.isEmpty());
        auto res2 = registry.execute(QStringLiteral("registration.icp"), req, source, nullptr);
        QVERIFY(!res2.success);
        QVERIFY(!res2.error.isEmpty());
    }

    // Empty cloud if builder allows constructing it.
    {
        PointCloudBuilder eb;
        QString err;
        auto emptyCloud = eb.build(&err);
        if (emptyCloud) {
            AlgorithmRequest req = makeRequest(1, 2);
            auto res = registry.execute(QStringLiteral("registration.icp"), req, emptyCloud, target);
            QVERIFY(!res.success);
            QVERIFY(!res.error.isEmpty());
            auto res2 =
                registry.execute(QStringLiteral("registration.gicp"), req, source, emptyCloud);
            QVERIFY(!res2.success);
            QVERIFY(!res2.error.isEmpty());
        }
    }

    // Cancellation: callback requests cancel immediately.
    for (const QString& id : {QStringLiteral("registration.coarse"), QStringLiteral("registration.icp"),
                              QStringLiteral("registration.gicp")}) {
        AlgorithmRequest req = makeRequest(1, 2);
        auto res = registry.execute(
            id, req, source, target, {},
            []() { return true; });
        QVERIFY(!res.success);
        QVERIFY(res.canceled);
    }

    // Invalid initial transform (NaN) is rejected.
    {
        AlgorithmRequest req = makeRequest(1, 2);
        req.hasInitialTransform = true;
        req.initialTransform(0, 3) = std::numeric_limits<double>::quiet_NaN();
        auto res = registry.execute(QStringLiteral("registration.icp"), req, source, target);
        QVERIFY(!res.success);
        QVERIFY(!res.error.isEmpty());
    }
}

void TestRegistration::icpDefaultConverges()
{
    AlgorithmRegistry& registry = AlgorithmRegistry::instance();
    const std::vector<Vec3d> scene = generateScene();
    const Mat4d truth = rigid(2.0, -3.0, 4.0, 0.05, -0.04, 0.03);
    auto target = buildCloud(scene);
    auto source = buildCloud(mapPoints(scene, invertRigid(truth)));
    QVERIFY(target && source);

    const std::vector<Vec3f> inputPointsBefore = source->points();
    const Vec3d inputOriginBefore = source->origin();
    const std::vector<Vec3d> sceneBefore = scene;

    QList<float> fractions;
    QStringList stages;
    const ProgressCallback progress = [&](float f, const QString& stage) {
        fractions.append(f);
        stages.append(stage);
    };

    // Empty params map exercises default parameter values.
    AlgorithmRequest req = makeRequest(1, 2);
    auto res = registry.execute(QStringLiteral("registration.icp"), req, source, target, progress);

    verifyCommonOutput(res, source, QStringLiteral("ICP 精配准"));
    const AlgorithmOutput& out = res.output;
    QVERIFY(out.metrics.value(QStringLiteral("converged")) == QStringLiteral("true"));
    QVERIFY(out.warnings.isEmpty());

    const double angleErr = rotationAngleDeg(out.transform, truth);
    const double transErr = translationError(out.transform, truth);
    qInfo() << "ICP default: angleErr(deg)" << angleErr << "transErr" << transErr
            << "fitness" << out.metrics.value(QStringLiteral("fitness"))
            << "rmse" << out.metrics.value(QStringLiteral("rmse"))
            << "iterations" << out.metrics.value(QStringLiteral("iterations"));
    QVERIFY2(angleErr < 1.0, qPrintable(QString::number(angleErr)));
    QVERIFY2(transErr < 0.01, qPrintable(QString::number(transErr)));
    QVERIFY(out.metrics.value(QStringLiteral("fitness")).toDouble() > 0.9);
    QVERIFY(out.metrics.value(QStringLiteral("rmse")).toDouble() < 0.02);
    QVERIFY(out.metrics.value(QStringLiteral("iterations")).toInt() > 0);

    verifyDataMatchesTransform(res, source, false);

    // Input must not be modified.
    QCOMPARE(source->origin().x, inputOriginBefore.x);
    QCOMPARE(source->origin().y, inputOriginBefore.y);
    QCOMPARE(source->origin().z, inputOriginBefore.z);
    QCOMPARE(source->points().size(), inputPointsBefore.size());
    for (size_t i = 0; i < inputPointsBefore.size(); i += 97) {
        QCOMPARE(source->points()[i].x, inputPointsBefore[i].x);
        QCOMPARE(source->points()[i].y, inputPointsBefore[i].y);
        QCOMPARE(source->points()[i].z, inputPointsBefore[i].z);
    }
    QCOMPARE(scene.size(), sceneBefore.size());

    // Progress: starts at 0, ends at 1, monotonic and bounded.
    QVERIFY(!fractions.isEmpty());
    QCOMPARE(fractions.first(), 0.0f);
    QCOMPARE(fractions.last(), 1.0f);
    float prev = 0.0f;
    for (int i = 0; i < fractions.size(); ++i) {
        QVERIFY(fractions[i] >= 0.0f && fractions[i] <= 1.0f);
        QVERIFY(fractions[i] >= prev - 1e-6f);
        QVERIFY(!stages[i].isEmpty());
        prev = fractions[i];
    }
    QVERIFY(stages.contains(QStringLiteral("评估精度")) ||
            stages.join(QLatin1Char(',')).contains(QStringLiteral("评估")));
    QVERIFY(stages.last() == QStringLiteral("完成"));
}

void TestRegistration::icpInitialTransformAndFields()
{
    AlgorithmRegistry& registry = AlgorithmRegistry::instance();
    const std::vector<Vec3d> scene = generateScene();

    // Larger rotation/translation where a near-truth initial guess is required.
    const Mat4d truth = rigid(4.0, -5.0, 18.0, 0.18, -0.12, 0.08);
    const Mat4d initial = rigid(4.8, -4.4, 16.5, 0.16, -0.11, 0.07);
    auto target = buildCloud(scene);
    auto baseSource = buildCloud(mapPoints(scene, invertRigid(truth)), true);
    QVERIFY(target && baseSource);

    QVariantMap params;
    params.insert(QStringLiteral("maxCorrespondenceDistance"), 0.35);
    params.insert(QStringLiteral("maxIterations"), 80);
    AlgorithmRequest req = makeRequest(3, 4, params);
    req.hasInitialTransform = true;
    req.initialTransform = initial;

    auto res = registry.execute(QStringLiteral("registration.icp"), req, baseSource, target);
    verifyCommonOutput(res, baseSource, QStringLiteral("ICP 精配准"));
    const AlgorithmOutput& out = res.output;
    QVERIFY(out.metrics.value(QStringLiteral("converged")) == QStringLiteral("true"));

    const double angleErr = rotationAngleDeg(out.transform, truth);
    const double transErr = translationError(out.transform, truth);
    qInfo() << "ICP initial: angleErr(deg)" << angleErr << "transErr" << transErr
            << "fitness" << out.metrics.value(QStringLiteral("fitness"))
            << "rmse" << out.metrics.value(QStringLiteral("rmse"));
    QVERIFY2(angleErr < 1.5, qPrintable(QString::number(angleErr)));
    QVERIFY2(transErr < 0.02, qPrintable(QString::number(transErr)));
    QVERIFY(out.metrics.value(QStringLiteral("fitness")).toDouble() > 0.9);
    QVERIFY(out.metrics.value(QStringLiteral("rmse")).toDouble() < 0.02);
    // The result should stay near the provided initial guess rather than identity.
    QVERIFY(rotationAngleDeg(out.transform, initial) < rotationAngleDeg(Mat4d(), initial));

    verifyDataMatchesTransform(res, baseSource, true);
}

void TestRegistration::gicpDefaultConverges()
{
    AlgorithmRegistry& registry = AlgorithmRegistry::instance();
    const std::vector<Vec3d> scene = generateScene();
    const Mat4d truth = rigid(1.5, -2.0, 3.0, 0.05, -0.03, 0.02);
    auto target = buildCloud(scene);
    auto source = buildCloud(mapPoints(scene, invertRigid(truth)));
    QVERIFY(target && source);

    QVariantMap params;
    params.insert(QStringLiteral("correspondenceRandomness"), 20);
    params.insert(QStringLiteral("maxCorrespondenceDistance"), 0.2);
    params.insert(QStringLiteral("maxIterations"), 50);
    AlgorithmRequest req = makeRequest(11, 12, params);
    auto res = registry.execute(QStringLiteral("registration.gicp"), req, source, target);

    verifyCommonOutput(res, source, QStringLiteral("GICP 精配准"));
    const AlgorithmOutput& out = res.output;
    QVERIFY(out.metrics.value(QStringLiteral("converged")) == QStringLiteral("true"));
    const double angleErr = rotationAngleDeg(out.transform, truth);
    const double transErr = translationError(out.transform, truth);
    qInfo() << "GICP default: angleErr(deg)" << angleErr << "transErr" << transErr
            << "fitness" << out.metrics.value(QStringLiteral("fitness"))
            << "rmse" << out.metrics.value(QStringLiteral("rmse"))
            << "iterations" << out.metrics.value(QStringLiteral("iterations"));
    QVERIFY2(angleErr < 1.0, qPrintable(QString::number(angleErr)));
    QVERIFY2(transErr < 0.01, qPrintable(QString::number(transErr)));
    QVERIFY(out.metrics.value(QStringLiteral("fitness")).toDouble() > 0.9);
    QVERIFY(out.metrics.value(QStringLiteral("rmse")).toDouble() < 0.02);
    QVERIFY(out.warnings.isEmpty());

    verifyDataMatchesTransform(res, source, false);
}

void TestRegistration::gicpInitialTransform()
{
    AlgorithmRegistry& registry = AlgorithmRegistry::instance();
    const std::vector<Vec3d> scene = generateScene();
    const Mat4d truth = rigid(3.0, -4.0, 15.0, 0.16, -0.10, 0.07);
    const Mat4d initial = rigid(3.7, -3.5, 13.8, 0.14, -0.09, 0.06);
    auto target = buildCloud(scene);
    auto source = buildCloud(mapPoints(scene, invertRigid(truth)));
    QVERIFY(target && source);

    QVariantMap params;
    params.insert(QStringLiteral("correspondenceRandomness"), 20);
    params.insert(QStringLiteral("maxCorrespondenceDistance"), 0.35);
    params.insert(QStringLiteral("maxIterations"), 60);
    AlgorithmRequest req = makeRequest(21, 22, params);
    req.hasInitialTransform = true;
    req.initialTransform = initial;

    auto res = registry.execute(QStringLiteral("registration.gicp"), req, source, target);
    verifyCommonOutput(res, source, QStringLiteral("GICP 精配准"));
    const AlgorithmOutput& out = res.output;
    QVERIFY(out.metrics.value(QStringLiteral("converged")) == QStringLiteral("true"));
    const double angleErr = rotationAngleDeg(out.transform, truth);
    const double transErr = translationError(out.transform, truth);
    qInfo() << "GICP initial: angleErr(deg)" << angleErr << "transErr" << transErr
            << "fitness" << out.metrics.value(QStringLiteral("fitness"))
            << "rmse" << out.metrics.value(QStringLiteral("rmse"));
    QVERIFY2(angleErr < 1.5, qPrintable(QString::number(angleErr)));
    QVERIFY2(transErr < 0.02, qPrintable(QString::number(transErr)));
    QVERIFY(out.metrics.value(QStringLiteral("fitness")).toDouble() > 0.9);
    QVERIFY(out.metrics.value(QStringLiteral("rmse")).toDouble() < 0.02);
    verifyDataMatchesTransform(res, source, false);
}

void TestRegistration::coarseSacIa()
{
    AlgorithmRegistry& registry = AlgorithmRegistry::instance();
    const std::vector<Vec3d> scene = generateScene();
    const Mat4d truth = rigid(5.0, -7.0, 20.0, 0.20, -0.14, 0.10);
    auto target = buildCloud(scene);
    auto source = buildCloud(mapPoints(scene, invertRigid(truth)));
    QVERIFY(target && source);

    QVariantMap params;
    params.insert(QStringLiteral("voxelLeafSize"), 0.12);
    params.insert(QStringLiteral("normalRadius"), 0.3);
    params.insert(QStringLiteral("featureRadius"), 0.5);
    params.insert(QStringLiteral("maxIterations"), 8000);
    params.insert(QStringLiteral("maxCorrespondenceDistance"), 0.18);

    AlgorithmRequest req = makeRequest(31, 32, params);
    auto res = registry.execute(QStringLiteral("registration.coarse"), req, source, target);
    verifyCommonOutput(res, source, QStringLiteral("粗配准"));
    const AlgorithmOutput& out = res.output;
    QCOMPARE(out.metrics.value(QStringLiteral("iterations")), QString::number(8000));

    const double angleErr = rotationAngleDeg(out.transform, truth);
    const double transErr = translationError(out.transform, truth);
    qInfo() << "Coarse SAC-IA: angleErr(deg)" << angleErr << "transErr" << transErr
            << "fitness" << out.metrics.value(QStringLiteral("fitness"))
            << "rmse" << out.metrics.value(QStringLiteral("rmse"))
            << "converged" << out.metrics.value(QStringLiteral("converged"));
    QVERIFY2(angleErr < 5.0, qPrintable(QString::number(angleErr)));
    QVERIFY2(transErr < 0.08, qPrintable(QString::number(transErr)));
    QVERIFY(out.metrics.value(QStringLiteral("fitness")).toDouble() > 0.6);
    QVERIFY(out.metrics.value(QStringLiteral("rmse")).toDouble() < 0.05);
    QVERIFY(out.metrics.value(QStringLiteral("converged")) == QStringLiteral("true"));
    verifyDataMatchesTransform(res, source, false);
}

void TestRegistration::deterministicRepeatedCalls()
{
    AlgorithmRegistry& registry = AlgorithmRegistry::instance();
    const std::vector<Vec3d> scene = generateScene();
    const Mat4d truth = rigid(1.0, -1.5, 2.5, 0.04, -0.03, 0.02);
    auto target = buildCloud(scene);
    auto source = buildCloud(mapPoints(scene, invertRigid(truth)));
    QVERIFY(target && source);

    // ICP repeated.
    {
        AlgorithmRequest req = makeRequest(41, 42);
        auto r1 = registry.execute(QStringLiteral("registration.icp"), req, source, target);
        auto r2 = registry.execute(QStringLiteral("registration.icp"), req, source, target);
        QVERIFY(r1.success && r2.success);
        for (int i = 0; i < 16; ++i)
            QVERIFY(std::abs(r1.output.transform.m[i] - r2.output.transform.m[i]) < 1e-6);
        QCOMPARE(r1.output.metrics.value(QStringLiteral("iterations")),
                 r2.output.metrics.value(QStringLiteral("iterations")));
    }

    // GICP repeated.
    {
        QVariantMap params;
        params.insert(QStringLiteral("maxCorrespondenceDistance"), 0.2);
        AlgorithmRequest req = makeRequest(43, 44, params);
        auto r1 = registry.execute(QStringLiteral("registration.gicp"), req, source, target);
        auto r2 = registry.execute(QStringLiteral("registration.gicp"), req, source, target);
        QVERIFY(r1.success && r2.success);
        for (int i = 0; i < 16; ++i)
            QVERIFY(std::abs(r1.output.transform.m[i] - r2.output.transform.m[i]) < 1e-5);
        QCOMPARE(r1.output.metrics.value(QStringLiteral("iterations")),
                 r2.output.metrics.value(QStringLiteral("iterations")));
    }

    // Coarse SAC-IA repeated with a fixed random seed.
    {
        QVariantMap params;
        params.insert(QStringLiteral("voxelLeafSize"), 0.15);
        params.insert(QStringLiteral("normalRadius"), 0.3);
        params.insert(QStringLiteral("featureRadius"), 0.5);
        params.insert(QStringLiteral("maxIterations"), 400);
        params.insert(QStringLiteral("maxCorrespondenceDistance"), 0.2);
        AlgorithmRequest req = makeRequest(45, 46, params);
        auto r1 = registry.execute(QStringLiteral("registration.coarse"), req, source, target);
        auto r2 = registry.execute(QStringLiteral("registration.coarse"), req, source, target);
        QVERIFY(r1.success && r2.success);
        for (int i = 0; i < 16; ++i)
            QVERIFY(std::abs(r1.output.transform.m[i] - r2.output.transform.m[i]) < 1e-7);
        QCOMPARE(r1.output.metrics.value(QStringLiteral("fitness")),
                 r2.output.metrics.value(QStringLiteral("fitness")));
    }
}

void TestRegistration::notConvergedWarnings()
{
    AlgorithmRegistry& registry = AlgorithmRegistry::instance();
    const std::vector<Vec3d> scene = generateScene();
    auto target = buildCloud(scene);
    auto farSource = buildCloud(mapPoints(scene, translation(20.0, 5.0, -3.0)));
    QVERIFY(target && farSource);

    {
        QVariantMap params;
        params.insert(QStringLiteral("maxCorrespondenceDistance"), 0.02);
        params.insert(QStringLiteral("maxIterations"), 10);
        AlgorithmRequest req = makeRequest(51, 52, params);
        auto res = registry.execute(QStringLiteral("registration.icp"), req, farSource, target);
        QVERIFY(res.success);
        QVERIFY(res.output.data != nullptr);
        QCOMPARE(res.output.metrics.value(QStringLiteral("converged")), QStringLiteral("false"));
        QCOMPARE(res.output.metrics.value(QStringLiteral("fitness")), QStringLiteral("0.000000"));
        QCOMPARE(res.output.metrics.value(QStringLiteral("rmse")), QStringLiteral("0.000000"));
        QVERIFY(res.output.warnings.contains(QStringLiteral("配准未收敛，请检查初始位置或参数")));
        QVERIFY(res.output.warnings.contains(QStringLiteral("配准适应度较低，建议调整参数或初始位置")));
        QVERIFY(res.output.summary.contains(QStringLiteral("是否收敛: 否")));
    }

    {
        QVariantMap params;
        params.insert(QStringLiteral("maxCorrespondenceDistance"), 0.02);
        params.insert(QStringLiteral("maxIterations"), 10);
        AlgorithmRequest req = makeRequest(53, 54, params);
        auto res = registry.execute(QStringLiteral("registration.gicp"), req, farSource, target);
        QVERIFY(res.success);
        QVERIFY(res.output.data != nullptr);
        QCOMPARE(res.output.metrics.value(QStringLiteral("converged")), QStringLiteral("false"));
        QCOMPARE(res.output.metrics.value(QStringLiteral("fitness")), QStringLiteral("0.000000"));
        QVERIFY(res.output.warnings.contains(QStringLiteral("配准未收敛，请检查初始位置或参数")));
        QVERIFY(res.output.warnings.contains(QStringLiteral("配准适应度较低，建议调整参数或初始位置")));
    }
}

void TestRegistration::largeOriginPrecision()
{
    AlgorithmRegistry& registry = AlgorithmRegistry::instance();
    const std::vector<Vec3d> base = generateScene();

    // Large world coordinates (100 km scale). Local float coordinates stay small because
    // each cloud has its own large origin.
    const Vec3d center{1.0e5, -2.0e5, 5.0e4};
    const Vec3d sourceOffset{0.37, -0.21, 0.13};
    const Mat4d localTruth = rigid(1.0, -1.5, 3.0, 0.05, -0.04, 0.03);
    const Mat4d expectedWorld =
        translation(center.x, center.y, center.z) * localTruth *
        translation(-center.x, -center.y, -center.z);

    // Target world = center + base; target origin = center, local = base.
    std::vector<Vec3f> targetLocal;
    targetLocal.reserve(base.size());
    for (const Vec3d& p : base)
        targetLocal.push_back({static_cast<float>(p.x), static_cast<float>(p.y),
                               static_cast<float>(p.z)});
    PointCloudBuilder tb;
    tb.setOrigin(center);
    tb.setPoints(targetLocal);
    auto target = tb.build();
    QVERIFY(target != nullptr);

    // Source world = center + localTruth^-1 * base, with a different origin.
    const Vec3d sourceWorldOrigin{center.x + sourceOffset.x, center.y + sourceOffset.y,
                                  center.z + sourceOffset.z};
    const Mat4d invLocal = invertRigid(localTruth);
    std::vector<Vec3f> sourceLocal;
    sourceLocal.reserve(base.size());
    for (const Vec3d& p : base) {
        const Vec3d sp = invLocal.mapPoint(p);
        const Vec3d local = {sp.x - sourceOffset.x, sp.y - sourceOffset.y, sp.z - sourceOffset.z};
        sourceLocal.push_back(
            {static_cast<float>(local.x), static_cast<float>(local.y), static_cast<float>(local.z)});
    }
    PointCloudBuilder sb;
    sb.setOrigin(sourceWorldOrigin);
    sb.setPoints(sourceLocal);
    auto source = sb.build();
    QVERIFY(source != nullptr);

    AlgorithmRequest req = makeRequest(61, 62);
    auto res = registry.execute(QStringLiteral("registration.icp"), req, source, target);
    verifyCommonOutput(res, source, QStringLiteral("ICP 精配准"));
    const AlgorithmOutput& out = res.output;
    const double angleErr = rotationAngleDeg(out.transform, expectedWorld);
    qInfo() << "Large origin ICP: angleErr(deg)" << angleErr
            << "fitness" << out.metrics.value(QStringLiteral("fitness"))
            << "rmse" << out.metrics.value(QStringLiteral("rmse"));

    // Compare mapped world positions instead of raw world translation entries.
    std::vector<Vec3d> sourceWorld;
    std::vector<Vec3d> targetWorld;
    sourceWorld.reserve(base.size());
    targetWorld.reserve(base.size());
    for (size_t i = 0; i < base.size(); ++i) {
        sourceWorld.push_back(source->worldPoint(i));
        targetWorld.push_back(target->worldPoint(i));
    }
    const double rms = rmsPointError(out.transform, sourceWorld, targetWorld);
    qInfo() << "Large origin world RMS error" << rms;
    QVERIFY2(angleErr < 1.0, qPrintable(QString::number(angleErr)));
    QVERIFY2(rms < 0.05, qPrintable(QString::number(rms)));
    QVERIFY(out.metrics.value(QStringLiteral("fitness")).toDouble() > 0.85);
    QVERIFY(out.metrics.value(QStringLiteral("rmse")).toDouble() < 0.05);

    // Data points transformed in world space should match the target cloud.
    double dataSum = 0.0;
    for (size_t i = 0; i < base.size(); ++i) {
        const Vec3d p = out.data->worldPoint(i);
        const Vec3d t = target->worldPoint(i);
        const double dx = p.x - t.x, dy = p.y - t.y, dz = p.z - t.z;
        dataSum += dx * dx + dy * dy + dz * dz;
    }
    const double dataRms = std::sqrt(dataSum / static_cast<double>(base.size()));
    qInfo() << "Large origin data world RMS error" << dataRms;
    QVERIFY2(dataRms < 0.05, qPrintable(QString::number(dataRms)));
}

QTEST_GUILESS_MAIN(TestRegistration)
#include "test_registration.moc"
