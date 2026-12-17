// Independent acceptance tests for registration algorithms (A6).
#include "pcv/algorithms/registry.h"
#include "pcv/core/point_cloud.h"

#include <QRegularExpression>
#include <QtTest>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

using namespace pcv;
using namespace pcv::algo;

namespace {

Mat4d makeTranslate(double x, double y, double z)
{
    Mat4d m;
    m(0, 3) = x;
    m(1, 3) = y;
    m(2, 3) = z;
    return m;
}

Mat4d makeRotZ(double degrees)
{
    const double a = degrees * M_PI / 180.0;
    Mat4d m;
    const double c = std::cos(a), s = std::sin(a);
    m(0, 0) = c;
    m(0, 1) = -s;
    m(1, 0) = s;
    m(1, 1) = c;
    return m;
}

/** Rotation about a pivot followed by a translation. */
Mat4d makeRigid(const Vec3d& pivot, double rotZDeg, const Vec3d& translation)
{
    return makeTranslate(translation.x, translation.y, translation.z) *
           makeTranslate(pivot.x, pivot.y, pivot.z) * makeRotZ(rotZDeg) *
           makeTranslate(-pivot.x, -pivot.y, -pivot.z);
}

/** Asymmetric corner scene (floor + two walls + raised block), spacing ~0.06. */
std::vector<Vec3d> makeScene(double ox = 0.0, double oy = 0.0, double oz = 0.0)
{
    std::vector<Vec3d> pts;
    const double step = 0.06;
    auto add = [&](double x, double y, double z) { pts.push_back({x + ox, y + oy, z + oz}); };
    // Floor: x [0,2], y [0,1.3], z=0
    for (int i = 0; i <= 33; ++i)
        for (int j = 0; j <= 21; ++j)
            add(i * step, j * step, 0.0);
    // Wall 1: x=0, y [0,1.3], z (0,0.9]
    for (int j = 0; j <= 21; ++j)
        for (int k = 1; k <= 15; ++k)
            add(0.0, j * step, k * step);
    // Wall 2: y=1.3, x [0,2], z (0,0.7]
    for (int i = 0; i <= 33; ++i)
        for (int k = 1; k <= 11; ++k)
            add(i * step, 1.3, k * step);
    // Raised block top: z=0.36, x [1.2,2], y [0.7,1.3]
    for (int i = 0; i <= 13; ++i)
        for (int j = 0; j <= 10; ++j)
            add(1.2 + i * step, 0.7 + j * step, 0.36);
    // Block side: x=1.2, y [0.7,1.3], z (0,0.36)
    for (int j = 0; j <= 10; ++j)
        for (int k = 1; k <= 5; ++k)
            add(1.2, 0.7 + j * step, k * step);
    return pts;
}

PointCloudData::Ptr buildCloudFromWorld(const std::vector<Vec3d>& world, const Vec3d& origin)
{
    PointCloudBuilder b;
    b.setOrigin(origin);
    std::vector<Vec3f> local;
    local.reserve(world.size());
    for (const auto& p : world)
        local.push_back(Vec3f{float(p.x - origin.x), float(p.y - origin.y), float(p.z - origin.z)});
    b.setPoints(local);
    std::vector<Color3u8> colors;
    std::vector<float> scalars;
    std::vector<qint32> labels;
    for (size_t i = 0; i < world.size(); ++i) {
        colors.push_back(Color3u8{static_cast<quint8>(i % 256), static_cast<quint8>((i * 3) % 256),
                                  static_cast<quint8>((i * 5) % 256)});
        scalars.push_back(float(i) * 0.5f);
        labels.push_back(qint32(i % 3));
    }
    b.setColors(colors);
    b.setScalar("intensity", scalars);
    b.setLabels("classification", labels, {{0, "A"}, {1, "B"}, {2, "C"}});
    QString err;
    auto data = b.build(&err);
    if (!data)
        qFatal("buildCloudFromWorld failed: %s", qPrintable(err));
    return data;
}

std::vector<Vec3d> worldPoints(const PointCloudData& c)
{
    std::vector<Vec3d> out;
    out.reserve(c.size());
    for (size_t i = 0; i < c.size(); ++i)
        out.push_back(c.worldPoint(i));
    return out;
}

double pointDistance(const Vec3d& a, const Vec3d& b)
{
    const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double meanNearestDistance(const std::vector<Vec3d>& a, const std::vector<Vec3d>& b)
{
    double sum = 0.0;
    for (const auto& p : a) {
        double best = std::numeric_limits<double>::max();
        for (const auto& q : b)
            best = std::min(best, pointDistance(p, q));
        sum += best;
    }
    return a.empty() ? 0.0 : sum / double(a.size());
}

QVariantMap params(std::initializer_list<std::pair<QString, QVariant>> init)
{
    QVariantMap m;
    for (const auto& kv : init)
        m.insert(kv.first, kv.second);
    return m;
}

AlgorithmResult runReg(const QString& id, const QVariantMap& p, const PointCloudData::Ptr& input,
                       const PointCloudData::Ptr& target, LayerId inId = 1, LayerId tgtId = 2,
                       bool hasInit = false, const Mat4d& init = Mat4d())
{
    AlgorithmRequest req;
    req.inputLayer = inId;
    req.targetLayer = tgtId;
    req.params = p;
    req.hasInitialTransform = hasInit;
    req.initialTransform = init;
    return AlgorithmRegistry::instance().execute(id, req, input, target);
}

void verifyCommonOutput(const AlgorithmResult& r, const PointCloudData& input,
                        const QString& suggestedName)
{
    QVERIFY2(r.success, qPrintable(r.error));
    const auto& out = r.output;
    QCOMPARE(out.kind, LayerKind::Registered);
    QVERIFY(out.hasTransform);
    QVERIFY(out.data != nullptr);
    QCOMPARE(out.data->size(), input.size());
    QCOMPARE(out.suggestedName, suggestedName);

    // Result data must equal transformPointCloud(input, transform) and preserve fields/order.
    for (size_t i = 0; i < input.size(); ++i) {
        const Vec3d expected = out.transform.mapPoint(input.worldPoint(i));
        const Vec3d got = out.data->worldPoint(i);
        QVERIFY2(pointDistance(expected, got) < 1e-3,
                 qPrintable(QString("mismatch at %1: %2 vs %3").arg(i).arg(expected.x).arg(got.x)));
        if (input.hasColors()) {
            QVERIFY(out.data->hasColors());
            QCOMPARE(int(out.data->colors()[i].r), int(input.colors()[i].r));
        }
        if (input.hasScalar("intensity")) {
            QVERIFY(out.data->hasScalar("intensity"));
            QCOMPARE(out.data->scalars("intensity")[i], input.scalars("intensity")[i]);
        }
        if (input.hasLabels("classification")) {
            QVERIFY(out.data->hasLabels("classification"));
            QCOMPARE(out.data->labels("classification")[i], input.labels("classification")[i]);
            QCOMPARE(out.data->labelNames("classification").value(input.labels("classification")[i]),
                     input.labelNames("classification").value(input.labels("classification")[i]));
        }
    }

    const QStringList metricKeys = {"fitness", "rmse", "iterations", "converged", "pointCount"};
    for (const QString& k : metricKeys)
        QVERIFY2(out.metrics.contains(k), qPrintable("missing metric " + k));
    bool okF = false, okR = false, okI = false;
    const double fitness = out.metrics.value("fitness").toDouble(&okF);
    const double rmse = out.metrics.value("rmse").toDouble(&okR);
    out.metrics.value("iterations").toInt(&okI);
    QVERIFY(okF && okR && okI);
    QVERIFY(fitness >= 0.0 && fitness <= 1.0 + 1e-9);
    QVERIFY(rmse >= 0.0);
    QVERIFY(out.metrics.value("converged") == "true" || out.metrics.value("converged") == "false");
    QCOMPARE(out.metrics.value("pointCount").toInt(), int(input.size()));
    QVERIFY(!out.summary.isEmpty());
    // Summary must contain a 4x4 matrix, each row formatted as [a b c d].
    const QRegularExpression re(QStringLiteral("\\[[^\\]]+\\]"));
    int matrixRows = 0;
    auto it = re.globalMatch(out.summary);
    while (it.hasNext()) {
        it.next();
        ++matrixRows;
    }
    QVERIFY2(matrixRows >= 4,
             qPrintable("summary does not contain a 4x4 matrix:\n" + out.summary));
}

} // namespace

class TestAcceptanceRegistration : public QObject {
    Q_OBJECT

private slots:
    void initTestCase()
    {
        registerRegistrationAlgorithms(AlgorithmRegistry::instance());
    }

    void specifications()
    {
        auto& reg = AlgorithmRegistry::instance();
        struct Expected {
            QString id;
            QString name;
            QStringList params;
        };
        const QList<Expected> expected = {
            {"registration.coarse",
             "粗配准（FPFH + SAC-IA）",
             {"voxelLeafSize", "normalRadius", "featureRadius", "maxIterations",
              "maxCorrespondenceDistance"}},
            {"registration.icp",
             "精配准（ICP）",
             {"maxCorrespondenceDistance", "maxIterations", "transformationEpsilon",
              "euclideanFitnessEpsilon"}},
            {"registration.gicp",
             "精配准（GICP）",
             {"correspondenceRandomness", "maxCorrespondenceDistance", "maxIterations",
              "transformationEpsilon", "euclideanFitnessEpsilon"}},
        };
        for (const auto& exp : expected) {
            const AlgorithmSpec* spec = reg.specification(exp.id);
            QVERIFY2(spec != nullptr, qPrintable("missing " + exp.id));
            QCOMPARE(spec->name, exp.name);
            QCOMPARE(spec->category, QString("registration"));
            QVERIFY(spec->requiresTargetLayer);
            QVERIFY(spec->supportsPreviewTransform);
            QStringList ids;
            for (const auto& p : spec->params)
                ids << p.id;
            QCOMPARE(ids, exp.params);
        }
        const auto* coarse = reg.specification("registration.coarse");
        QCOMPARE(coarse->params[0].defaultValue.toDouble(), 0.05);
        QCOMPARE(coarse->params[3].defaultValue.toInt(), 1000);
        const auto* icp = reg.specification("registration.icp");
        QCOMPARE(icp->params[1].defaultValue.toInt(), 50);
        const auto* gicp = reg.specification("registration.gicp");
        QCOMPARE(gicp->params[0].defaultValue.toInt(), 20);
    }

    void invalidInputs()
    {
        auto& reg = AlgorithmRegistry::instance();
        const auto target = buildCloudFromWorld(makeScene(), {0, 0, 0});
        const auto source = buildCloudFromWorld(makeScene(), {0, 0, 0});
        QString err;
        QVERIFY(reg.validateRequest("registration.icp", {}, source, target, &err));
        QVERIFY(!reg.validateRequest("registration.icp", {}, source, nullptr, &err));
        QVERIFY(!reg.validateRequest("registration.icp", {}, nullptr, target, &err));
        QVERIFY(!reg.validateRequest("registration.icp", params({{"maxIterations", 0}}), source,
                                     target, &err));
        QVERIFY(!reg.validateRequest("registration.gicp", params({{"correspondenceRandomness", 1}}),
                                     source, target, &err));
        QVERIFY(!reg.validateRequest("registration.coarse", params({{"voxelLeafSize", 0.0}}),
                                     source, target, &err));
        // Same input and target layer id must fail.
        auto same = runReg("registration.icp", {}, source, target, 7, 7);
        QVERIFY(!same.success);
        QVERIFY(!same.error.isEmpty());
        // Empty / too few points.
        auto empty = buildCloudFromWorld({}, {0, 0, 0});
        auto two = buildCloudFromWorld({{0, 0, 0}, {1, 0, 0}}, {0, 0, 0});
        for (const QString& id : {QString("registration.coarse"), QString("registration.icp"),
                                  QString("registration.gicp")}) {
            QVERIFY(!runReg(id, {}, empty, target).success);
            QVERIFY(!runReg(id, {}, source, empty).success);
            QVERIFY(!runReg(id, {}, two, target).success);
            QVERIFY(!runReg(id, {}, source, two).success);
        }
    }

    void icpAlignment()
    {
        const std::vector<Vec3d> targetPts = makeScene();
        const Vec3d pivot{1.0, 0.65, 0.3};
        const Mat4d T = makeRigid(pivot, 5.0, {0.05, -0.04, 0.02});
        Mat4d TInv = T.inverse();
        std::vector<Vec3d> sourcePts;
        for (const auto& p : targetPts)
            sourcePts.push_back(TInv.mapPoint(p));
        auto target = buildCloudFromWorld(targetPts, {0, 0, 0});
        auto source = buildCloudFromWorld(sourcePts, {0, 0, 0});

        auto r = runReg("registration.icp",
                        params({{"maxCorrespondenceDistance", 0.25},
                                {"maxIterations", 100},
                                {"transformationEpsilon", 1e-9},
                                {"euclideanFitnessEpsilon", 1e-7}}),
                        source, target);
        verifyCommonOutput(r, *source, "ICP 精配准");
        const double fitness = r.output.metrics.value("fitness").toDouble();
        const double rmse = r.output.metrics.value("rmse").toDouble();
        QVERIFY2(fitness > 0.95, qPrintable(QString("fitness %1").arg(fitness)));
        QVERIFY2(rmse < 0.01, qPrintable(QString("rmse %1").arg(rmse)));
        QCOMPARE(r.output.metrics.value("converged"), QString("true"));
        // Transformed source must match target geometry closely.
        const double mnd = meanNearestDistance(worldPoints(*r.output.data), targetPts);
        QVERIFY2(mnd < 0.01, qPrintable(QString("mean nearest distance %1").arg(mnd)));
        // Transform maps points close to expected T.
        for (const auto& p : sourcePts) {
            const Vec3d expected = T.mapPoint(p);
            const Vec3d got = r.output.transform.mapPoint(p);
            QVERIFY(pointDistance(expected, got) < 0.01);
            break;
        }
    }

    void gicpAlignment()
    {
        const std::vector<Vec3d> targetPts = makeScene();
        const Vec3d pivot{1.0, 0.65, 0.3};
        const Mat4d T = makeRigid(pivot, 4.0, {0.03, -0.02, 0.015});
        Mat4d TInv = T.inverse();
        std::vector<Vec3d> sourcePts;
        for (const auto& p : targetPts)
            sourcePts.push_back(TInv.mapPoint(p));
        auto target = buildCloudFromWorld(targetPts, {0, 0, 0});
        auto source = buildCloudFromWorld(sourcePts, {0, 0, 0});

        auto r = runReg("registration.gicp",
                        params({{"correspondenceRandomness", 20},
                                {"maxCorrespondenceDistance", 0.25},
                                {"maxIterations", 100},
                                {"transformationEpsilon", 1e-9},
                                {"euclideanFitnessEpsilon", 1e-7}}),
                        source, target);
        verifyCommonOutput(r, *source, "GICP 精配准");
        const double fitness = r.output.metrics.value("fitness").toDouble();
        const double rmse = r.output.metrics.value("rmse").toDouble();
        QVERIFY2(fitness > 0.9, qPrintable(QString("fitness %1").arg(fitness)));
        QVERIFY2(rmse < 0.02, qPrintable(QString("rmse %1").arg(rmse)));
        const double mnd = meanNearestDistance(worldPoints(*r.output.data), targetPts);
        QVERIFY2(mnd < 0.02, qPrintable(QString("mean nearest distance %1").arg(mnd)));
    }

    void icpInitialTransformAndOriginOffset()
    {
        const std::vector<Vec3d> basePts = makeScene();
        // Target placed at a world offset with a large origin; source has a different origin.
        const Vec3d worldOffset{1000.0, 2000.0, 500.0};
        std::vector<Vec3d> targetPts;
        for (const auto& p : basePts)
            targetPts.push_back({p.x + worldOffset.x, p.y + worldOffset.y, p.z + worldOffset.z});
        const Vec3d pivot{worldOffset.x + 1.0, worldOffset.y + 0.65, worldOffset.z + 0.3};
        const Mat4d T = makeRigid(pivot, 25.0, {0.12, -0.08, 0.03});
        Mat4d TInv = T.inverse();
        std::vector<Vec3d> sourcePts;
        for (const auto& p : targetPts)
            sourcePts.push_back(TInv.mapPoint(p));
        auto target = buildCloudFromWorld(targetPts, {worldOffset.x, worldOffset.y, worldOffset.z});
        auto source =
            buildCloudFromWorld(sourcePts, {worldOffset.x + 50.0, worldOffset.y - 40.0, worldOffset.z + 30.0});
        QVERIFY(std::abs(source->origin().x - target->origin().x) > 1.0);

        // Without initial transform the 25 degree offset is outside the correspondence radius.
        auto withoutInit = runReg("registration.icp",
                                  params({{"maxCorrespondenceDistance", 0.1},
                                          {"maxIterations", 50}}),
                                  source, target);
        // Must not produce a high quality alignment when starting from identity.
        if (withoutInit.success) {
            QVERIFY2(withoutInit.output.metrics.value("fitness").toDouble() < 0.5,
                     qPrintable("ICP unexpectedly aligned without initial transform: " +
                                withoutInit.output.metrics.value("fitness")));
        }

        // With the exact initial transform ICP converges immediately and handles world offsets.
        auto r = runReg("registration.icp",
                        params({{"maxCorrespondenceDistance", 0.1},
                                {"maxIterations", 50},
                                {"transformationEpsilon", 1e-9},
                                {"euclideanFitnessEpsilon", 1e-7}}),
                        source, target, 1, 2, true, T);
        verifyCommonOutput(r, *source, "ICP 精配准");
        const double fitness = r.output.metrics.value("fitness").toDouble();
        const double rmse = r.output.metrics.value("rmse").toDouble();
        QVERIFY2(fitness > 0.99, qPrintable(QString("fitness %1").arg(fitness)));
        QVERIFY2(rmse < 1e-3, qPrintable(QString("rmse %1").arg(rmse)));
        QCOMPARE(r.output.metrics.value("converged"), QString("true"));
        const double mnd = meanNearestDistance(worldPoints(*r.output.data), targetPts);
        QVERIFY2(mnd < 0.005, qPrintable(QString("mean nearest distance %1").arg(mnd)));
        for (size_t i = 0; i < source->size(); i += 200) {
            const Vec3d expected = T.mapPoint(source->worldPoint(i));
            const Vec3d got = r.output.transform.mapPoint(source->worldPoint(i));
            QVERIFY2(pointDistance(expected, got) < 0.005,
                     qPrintable(QString("initial transform not respected at %1").arg(i)));
        }
    }

    void coarseAlignment()
    {
        const std::vector<Vec3d> basePts = makeScene();
        // World coordinates with different origins on source and target.
        const Vec3d targetBase{1000.0, 2000.0, 500.0};
        const Vec3d sourceBase{1100.0, 1900.0, 450.0};
        std::vector<Vec3d> targetPts;
        for (const auto& p : basePts)
            targetPts.push_back({p.x + targetBase.x, p.y + targetBase.y, p.z + targetBase.z});
        const Vec3d pivot{targetBase.x + 1.0, targetBase.y + 0.65, targetBase.z + 0.3};
        const Mat4d T = makeRigid(pivot, 20.0, {0.25, -0.15, 0.05});
        Mat4d TInv = T.inverse();
        std::vector<Vec3d> sourcePts;
        for (const auto& p : targetPts)
            sourcePts.push_back(TInv.mapPoint(p));
        auto target = buildCloudFromWorld(targetPts, targetBase);
        auto source = buildCloudFromWorld(sourcePts, sourceBase);

        auto r = runReg("registration.coarse",
                        params({{"voxelLeafSize", 0.08},
                                {"normalRadius", 0.2},
                                {"featureRadius", 0.35},
                                {"maxIterations", 4000},
                                {"maxCorrespondenceDistance", 0.15}}),
                        source, target);
        verifyCommonOutput(r, *source, "粗配准");
        const double fitness = r.output.metrics.value("fitness").toDouble();
        QVERIFY2(fitness > 0.6, qPrintable(QString("coarse fitness %1\n%2\n%3")
                                               .arg(fitness)
                                               .arg(r.output.summary)
                                               .arg(r.output.warnings.join("\n"))));
        const double mnd = meanNearestDistance(worldPoints(*r.output.data), targetPts);
        QVERIFY2(mnd < 0.06, qPrintable(QString("coarse mean nearest distance %1").arg(mnd)));
        // Determinism: second run yields identical fitness.
        auto r2 = runReg("registration.coarse",
                         params({{"voxelLeafSize", 0.08},
                                 {"normalRadius", 0.2},
                                 {"featureRadius", 0.35},
                                 {"maxIterations", 4000},
                                 {"maxCorrespondenceDistance", 0.15}}),
                         source, target);
        QVERIFY2(r2.success, qPrintable(r2.error));
        QCOMPARE(r2.output.metrics.value("fitness"), r.output.metrics.value("fitness"));
    }

    void lowQualityWarning()
    {
        // Two disjoint clouds: contract requires success with fitness=0/rmse=0 and a warning.
        std::vector<Vec3d> a, b;
        for (int i = 0; i < 5; ++i) {
            a.push_back({i * 0.1, 0.0, 0.0});
            b.push_back({100.0 + i * 0.1, 100.0, 100.0});
        }
        auto source = buildCloudFromWorld(a, {0, 0, 0});
        auto target = buildCloudFromWorld(b, {0, 0, 0});
        auto r = runReg("registration.icp",
                        params({{"maxCorrespondenceDistance", 0.05}, {"maxIterations", 10}}),
                        source, target);
        QVERIFY2(r.success, qPrintable(r.error));
        QCOMPARE(r.output.metrics.value("fitness").toDouble(), 0.0);
        QCOMPARE(r.output.metrics.value("rmse").toDouble(), 0.0);
        QVERIFY(!r.output.warnings.isEmpty());
    }
};

QTEST_GUILESS_MAIN(TestAcceptanceRegistration)
#include "test_acceptance_registration.moc"
