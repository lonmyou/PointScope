#include "algo_test_utils.h"

#include <cmath>
#include <random>

using namespace pcv;
using namespace pcv::algo;
using namespace testutil;

namespace {

std::vector<Vec3d> makePatch(double cx, double cy, double z, int nx, int ny, double spacing)
{
    std::vector<Vec3d> pts;
    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            pts.push_back({cx + i * spacing, cy + j * spacing, z});
        }
    }
    return pts;
}

} // namespace

class TestSegmentation : public QObject {
    Q_OBJECT

private slots:
    void initTestCase()
    {
        registerBuiltinAlgorithms(AlgorithmRegistry::instance());
    }

    void ransacPlane()
    {
        std::vector<Vec3d> pts = planeGrid(15, 15, 0.1);
        const size_t planeCount = pts.size();
        pts.push_back({0.5, 0.5, 1.0});
        pts.push_back({0.2, 0.7, 1.2});
        pts.push_back({0.9, 0.1, 0.8});
        pts.push_back({0.4, 0.3, 1.5});
        pts.push_back({0.1, 0.1, 1.1});
        const PointCloudData::Ptr input = buildCloud(pts);
        const std::vector<Vec3f> originalPoints = input->points();
        const std::vector<Vec3f> originalNormals = input->normals();

        const QVariantMap params = makeParams({{"model", 0}, {"distanceThreshold", 0.01},
                                               {"maxIterations", 1000}});
        const AlgorithmResult r = runAlgorithm("segmentation.ransac", params, input);
        QVERIFY2(r.success, qPrintable(r.error));
        QVERIFY(r.output.data != nullptr);
        const PointCloudData& out = *r.output.data;
        QVERIFY(out.size() >= planeCount);
        QVERIFY(out.size() <= planeCount + 2);
        for (size_t i = 0; i < out.size(); ++i) {
            const Vec3d p = out.worldPoint(i);
            QVERIFY2(std::abs(p.z) < 0.011, "RANSAC plane inlier deviates from plane");
            QVERIFY(p.z < 0.5); // far outliers must not be inliers
        }
        QVERIFY(out.hasColors());
        QVERIFY(out.hasScalar("intensity"));
        QVERIFY(out.hasLabels("classification"));
        QCOMPARE(out.labelNames("classification").value(1), QStringLiteral("地面"));
        QCOMPARE(r.output.kind, LayerKind::Segmented);
        QCOMPARE(r.output.suggestedName, QStringLiteral("RANSAC 分割"));
        QVERIFY(r.output.summary.contains(QStringLiteral("平面")));
        QVERIFY(!r.output.details.isEmpty());
        QVERIFY(r.output.details.join(QStringLiteral("\n")).contains(QStringLiteral("模型系数")));
        QVERIFY(r.output.details.join(QStringLiteral("\n")).contains(QStringLiteral("a=")));
        QVERIFY(r.output.metrics.contains("inlierCount"));
        QVERIFY(r.output.metrics.contains("pointCount"));
        QCOMPARE(r.output.metrics.value("inlierCount").toInt(), int(out.size()));
        QCOMPARE(r.output.metrics.value("pointCount").toInt(), int(out.size()));

        // Input must remain untouched.
        QCOMPARE(input->size(), pts.size());
        QCOMPARE(input->points().size(), originalPoints.size());
        QCOMPARE(input->normals().size(), originalNormals.size());
        for (size_t i = 0; i < originalPoints.size(); ++i) {
            QCOMPARE(input->points()[i].z, originalPoints[i].z);
        }

        // Deterministic repeated runs.
        const AlgorithmResult r2 = runAlgorithm("segmentation.ransac", params, input);
        QVERIFY2(r2.success, qPrintable(r2.error));
        QCOMPARE(r2.output.data->size(), r.output.data->size());
        QCOMPARE(r2.output.details, r.output.details);

        // Failure cases.
        QVERIFY(!runAlgorithm("segmentation.ransac", params, buildCloud({})).success);
        QVERIFY(!runAlgorithm("segmentation.ransac", params,
                              buildCloud({{0, 0, 0}, {1, 0, 0}}))
                     .success);

        // Cancellation.
        AlgorithmRequest request;
        request.inputLayer = 1;
        request.params = params;
        const AlgorithmResult canceled = AlgorithmRegistry::instance().execute(
            "segmentation.ransac", request, input, nullptr, {}, []() { return true; });
        QVERIFY(canceled.canceled);
        QVERIFY(!canceled.success);

        // Progress reporting.
        bool progressCalled = false;
        const AlgorithmResult progressed = AlgorithmRegistry::instance().execute(
            "segmentation.ransac", request, input, nullptr,
            [&](float fraction, const QString& stage) {
                QVERIFY(fraction >= 0.0f && fraction <= 1.0f);
                QVERIFY(!stage.isEmpty());
                progressCalled = true;
            },
            []() { return false; });
        QVERIFY2(progressed.success, qPrintable(progressed.error));
        QVERIFY(progressCalled);
    }

    void ransacPlaneOffsetAcceptance()
    {
        // Matches acceptance scenario: plane z=1.5 with non-zero origin and 20 far outliers.
        std::vector<Vec3d> pts = planeGrid(10, 10, 0.5, 1.5);
        const size_t planeCount = pts.size();
        std::mt19937 rng(7);
        std::uniform_real_distribution<double> ud(5.0, 8.0);
        for (int i = 0; i < 20; ++i)
            pts.push_back({ud(rng), ud(rng), 5.0 + (i % 3) * 0.7});
        const PointCloudData::Ptr input = buildCloud(pts);
        QVERIFY(std::abs(input->origin().z - 1.5) < 1e-9);

        const QVariantMap params = makeParams({{"model", 0}, {"distanceThreshold", 0.02},
                                               {"maxIterations", 2000}});
        const AlgorithmResult r = runAlgorithm("segmentation.ransac", params, input);
        QVERIFY2(r.success, qPrintable(r.error));
        if (r.output.data->size() != planeCount) {
            qWarning() << "inliers:" << r.output.data->size() << "details:" << r.output.details
                       << "summary:" << r.output.summary;
        }
        QCOMPARE(r.output.data->size(), planeCount);
        for (size_t i = 0; i < r.output.data->size(); ++i) {
            const Vec3d p = r.output.data->worldPoint(i);
            QVERIFY2(near(p.z, 1.5, 0.021), qPrintable(QString("z=%1").arg(p.z)));
        }
        QCOMPARE(r.output.metrics.value("inlierCount"), QString::number(planeCount));
    }

    void ransacSphere()
    {
        std::vector<Vec3d> pts;
        const double radius = 2.0;
        const int rings = 14;
        const int sectors = 28;
        for (int i = 1; i < rings; ++i) {
            const double theta = M_PI * i / rings;
            for (int j = 0; j < sectors; ++j) {
                const double phi = 2.0 * M_PI * j / sectors;
                pts.push_back({radius * std::sin(theta) * std::cos(phi),
                               radius * std::sin(theta) * std::sin(phi),
                               radius * std::cos(theta)});
            }
        }
        const size_t sphereCount = pts.size();
        pts.push_back({6.0, 0.0, 0.0});
        pts.push_back({0.0, 7.0, 3.0});
        pts.push_back({-8.0, 1.0, 2.0});

        const PointCloudData::Ptr input = buildCloud(pts);
        const QVariantMap params = makeParams({{"model", 1}, {"distanceThreshold", 0.03},
                                               {"maxIterations", 1500}});
        const AlgorithmResult r = runAlgorithm("segmentation.ransac", params, input);
        QVERIFY2(r.success, qPrintable(r.error));
        const PointCloudData& out = *r.output.data;
        QVERIFY2(out.size() >= sphereCount - 20, qPrintable(QString("sphere inliers %1").arg(out.size())));
        for (size_t i = 0; i < out.size(); ++i) {
            const Vec3d p = out.worldPoint(i);
            QVERIFY(std::abs(p.x) < 3.0 && std::abs(p.y) < 3.0 && std::abs(p.z) < 3.0);
        }
        QVERIFY(r.output.summary.contains(QStringLiteral("球体")));
        QVERIFY(!r.output.details.isEmpty());
        QVERIFY(r.output.details.join(QStringLiteral("\n")).contains(QStringLiteral("模型系数")));
        QVERIFY(r.output.details.join(QStringLiteral("\n")).contains(QStringLiteral("r=")));
    }

    void ransacCylinder()
    {
        std::vector<Vec3d> pts;
        const double radius = 1.0;
        for (int iz = 0; iz < 25; ++iz) {
            const double z = iz * 0.08;
            for (int ia = 0; ia < 40; ++ia) {
                const double angle = 2.0 * M_PI * ia / 40.0;
                pts.push_back({radius * std::cos(angle), radius * std::sin(angle), z});
            }
        }
        const size_t cylinderCount = pts.size();
        pts.push_back({5.0, 5.0, 5.0});
        pts.push_back({-6.0, 2.0, 1.0});
        pts.push_back({2.0, -7.0, 3.0});

        const PointCloudData::Ptr input = buildCloud(pts);
        const QVariantMap params = makeParams({{"model", 2}, {"distanceThreshold", 0.02},
                                               {"maxIterations", 1500}});
        const AlgorithmResult r = runAlgorithm("segmentation.ransac", params, input);
        QVERIFY2(r.success, qPrintable(r.error));
        const PointCloudData& out = *r.output.data;
        QVERIFY2(out.size() >= cylinderCount / 2,
                 qPrintable(QString("cylinder inliers %1").arg(out.size())));
        for (size_t i = 0; i < out.size(); ++i) {
            const Vec3d p = out.worldPoint(i);
            const double radial = std::sqrt(p.x * p.x + p.y * p.y);
            QVERIFY2(std::abs(radial - radius) < 0.05, "inlier not on cylinder surface");
        }
        QVERIFY(r.output.summary.contains(QStringLiteral("圆柱")));
        QVERIFY(!r.output.details.isEmpty());
        QVERIFY(r.output.details.join(QStringLiteral("\n")).contains(QStringLiteral("模型系数")));
        QVERIFY(r.output.details.join(QStringLiteral("\n")).contains(QStringLiteral("r=")));
    }

    void euclideanClusters()
    {
        const std::vector<Vec3d> patchA = makePatch(0.0, 0.0, 0.0, 5, 5, 0.05); // 25 points
        const std::vector<Vec3d> patchB = makePatch(10.0, 0.0, 0.0, 4, 4, 0.05); // 16 points
        std::vector<Vec3d> pts = patchA;
        pts.insert(pts.end(), patchB.begin(), patchB.end());
        pts.push_back({5.0, 5.0, 5.0}); // noise

        PointCloudBuilder builder;
        builder.setOrigin({10.0, 20.0, 30.0});
        builder.setPoints([&]() {
            std::vector<Vec3f> v;
            v.reserve(pts.size());
            for (const Vec3d& p : pts)
                v.push_back(Vec3f{float(p.x - 10.0), float(p.y - 20.0), float(p.z - 30.0)});
            return v;
        }());
        std::vector<Color3u8> colors(pts.size(), Color3u8{10, 20, 30});
        for (size_t i = 0; i < pts.size(); ++i)
            colors[i].r = quint8(i % 251);
        builder.setColors(colors);
        builder.setScalar(QStringLiteral("intensity"), std::vector<float>(pts.size(), 0.5f));
        builder.setLabels(QStringLiteral("classification"), std::vector<qint32>(pts.size(), 1),
                          {{1, QStringLiteral("地面")}});
        QString error;
        const PointCloudData::Ptr input = builder.build(&error);
        QVERIFY2(input != nullptr, qPrintable(error));
        const std::vector<Vec3f> originalPoints = input->points();
        const std::vector<Vec3f> originalNormals = input->normals();

        const QVariantMap params = makeParams({{"clusterTolerance", 0.12}, {"minClusterSize", 5},
                                               {"maxClusterSize", 1000}});
        const AlgorithmResult r = runAlgorithm("segmentation.euclidean_cluster", params, input);
        QVERIFY2(r.success, qPrintable(r.error));
        const PointCloudData& out = *r.output.data;
        QCOMPARE(out.size(), size_t(41));
        QVERIFY(out.hasLabels("cluster"));
        QVERIFY(out.hasLabels("classification"));
        QCOMPARE(out.labelNames("cluster").value(0), QStringLiteral("实例 1"));
        QCOMPARE(out.labelNames("cluster").value(1), QStringLiteral("实例 2"));
        QCOMPARE(out.labelNames("classification").value(1), QStringLiteral("地面"));
        const std::vector<qint32>& clusterLabels = out.labels("cluster");
        for (int i = 0; i < 25; ++i)
            QCOMPARE(clusterLabels[size_t(i)], qint32(0));
        for (int i = 25; i < 41; ++i)
            QCOMPARE(clusterLabels[size_t(i)], qint32(1));
        // Noise point excluded and field values remapped consistently.
        for (size_t i = 0; i < out.size(); ++i) {
            const Vec3d p = out.worldPoint(i);
            QVERIFY(!(std::abs(p.x - 15.0) < 0.01 && std::abs(p.y - 25.0) < 0.01));
            QVERIFY(near(out.scalars("intensity")[i], 0.5f, 1e-5));
        }
        QCOMPARE(out.colors().size(), out.size());
        QCOMPARE(r.output.kind, LayerKind::Segmented);
        QCOMPARE(r.output.suggestedName, QStringLiteral("欧式聚类"));
        QCOMPARE(r.output.metrics.value("clusterCount"), QString("2"));
        QCOMPARE(r.output.metrics.value("pointCount"), QString("41"));
        QVERIFY(r.output.summary.contains(QStringLiteral("2")));

        // Input untouched.
        QCOMPARE(input->size(), pts.size());
        QCOMPARE(input->points().size(), originalPoints.size());
        QCOMPARE(input->normals().size(), originalNormals.size());
        QVERIFY(!input->hasLabels("cluster"));

        // Deterministic repeated runs.
        const AlgorithmResult r2 = runAlgorithm("segmentation.euclidean_cluster", params, input);
        QVERIFY2(r2.success, qPrintable(r2.error));
        QCOMPARE(r2.output.data->size(), r.output.data->size());
        QCOMPARE(r2.output.data->labels("cluster"), out.labels("cluster"));

        // min > max fails; empty cloud fails.
        QVERIFY(!runAlgorithm("segmentation.euclidean_cluster",
                              makeParams({{"clusterTolerance", 0.12}, {"minClusterSize", 10},
                                          {"maxClusterSize", 5}}),
                              input)
                     .success);
        QVERIFY(!runAlgorithm("segmentation.euclidean_cluster", params, buildCloud({})).success);

        // Empty result succeeds with warning.
        const PointCloudData::Ptr sparse = buildCloud({{0, 0, 0}, {5, 5, 5}, {10, 10, 10}});
        const AlgorithmResult emptyResult = runAlgorithm(
            "segmentation.euclidean_cluster", params, sparse);
        QVERIFY2(emptyResult.success, qPrintable(emptyResult.error));
        QCOMPARE(emptyResult.output.data->size(), size_t(0));
        QVERIFY(!emptyResult.output.warnings.isEmpty());
        QCOMPARE(emptyResult.output.metrics.value("clusterCount"), QString("0"));

        // Cancellation.
        AlgorithmRequest request;
        request.inputLayer = 1;
        request.params = params;
        const AlgorithmResult canceled = AlgorithmRegistry::instance().execute(
            "segmentation.euclidean_cluster", request, input, nullptr, {}, []() { return true; });
        QVERIFY(canceled.canceled);
    }

    void regionGrowingTwoPlanes()
    {
        std::vector<Vec3d> pts = makePatch(0.0, 0.0, 0.0, 10, 10, 0.05);
        const std::vector<Vec3d> patchB = makePatch(5.0, 0.0, 0.0, 10, 10, 0.05);
        pts.insert(pts.end(), patchB.begin(), patchB.end());

        PointCloudBuilder builder;
        builder.setPoints([&]() {
            std::vector<Vec3f> v;
            v.reserve(pts.size());
            for (const Vec3d& p : pts)
                v.push_back(Vec3f{float(p.x), float(p.y), float(p.z)});
            return v;
        }());
        builder.setColors(std::vector<Color3u8>(pts.size(), Color3u8{40, 50, 60}));
        builder.setScalar(QStringLiteral("intensity"), std::vector<float>(pts.size(), 1.0f));
        builder.setLabels(QStringLiteral("classification"), std::vector<qint32>(pts.size(), 1),
                          {{1, QStringLiteral("地面")}});
        QString error;
        const PointCloudData::Ptr input = builder.build(&error);
        QVERIFY2(input != nullptr, qPrintable(error));
        const std::vector<Vec3f> originalPoints = input->points();
        const std::vector<Vec3f> originalNormals = input->normals();

        const QVariantMap params = makeParams({{"neighborCount", 20},
                                               {"smoothnessThresholdDeg", 5.0},
                                               {"curvatureThreshold", 1.0},
                                               {"minClusterSize", 10},
                                               {"maxClusterSize", 1000}});
        const AlgorithmResult r = runAlgorithm("segmentation.region_growing", params, input);
        QVERIFY2(r.success, qPrintable(r.error));
        const PointCloudData& out = *r.output.data;
        QCOMPARE(out.size(), pts.size());
        QVERIFY(out.hasLabels("cluster"));
        QVERIFY(out.hasLabels("classification"));
        QCOMPARE(out.labelNames("cluster").value(0), QStringLiteral("实例 1"));
        QCOMPARE(out.labelNames("cluster").value(1), QStringLiteral("实例 2"));
        const std::vector<qint32>& clusterLabels = out.labels("cluster");
        for (int i = 0; i < 100; ++i)
            QCOMPARE(clusterLabels[size_t(i)], qint32(0));
        for (int i = 100; i < 200; ++i)
            QCOMPARE(clusterLabels[size_t(i)], qint32(1));
        QVERIFY(!out.hasNormals()); // internal normals must not leak into output
        QCOMPARE(out.labelNames("classification").value(1), QStringLiteral("地面"));
        QCOMPARE(out.colors().size(), out.size());
        QCOMPARE(out.scalars("intensity").size(), out.size());
        QCOMPARE(r.output.kind, LayerKind::Segmented);
        QCOMPARE(r.output.suggestedName, QStringLiteral("区域生长分割"));
        QCOMPARE(r.output.metrics.value("clusterCount"), QString("2"));
        QCOMPARE(r.output.metrics.value("pointCount"), QString("200"));

        // Input untouched.
        QCOMPARE(input->size(), pts.size());
        QCOMPARE(input->points().size(), originalPoints.size());
        QCOMPARE(input->normals().size(), originalNormals.size());
        QVERIFY(!input->hasLabels("cluster"));

        // Deterministic repeated runs.
        const AlgorithmResult r2 = runAlgorithm("segmentation.region_growing", params, input);
        QVERIFY2(r2.success, qPrintable(r2.error));
        QCOMPARE(r2.output.data->size(), r.output.data->size());
        QCOMPARE(r2.output.data->labels("cluster"), out.labels("cluster"));

        // Failure cases.
        QVERIFY(!runAlgorithm("segmentation.region_growing",
                              makeParams({{"minClusterSize", 50}, {"maxClusterSize", 10}}),
                              input)
                     .success);
        QVERIFY(!runAlgorithm("segmentation.region_growing", params, buildCloud({})).success);

        // Empty result succeeds with warning.
        const PointCloudData::Ptr sparse = buildCloud({{0, 0, 0}, {5, 5, 5}, {10, 10, 10}});
        const AlgorithmResult emptyResult = runAlgorithm("segmentation.region_growing", params,
                                                          sparse);
        QVERIFY2(emptyResult.success, qPrintable(emptyResult.error));
        QCOMPARE(emptyResult.output.data->size(), size_t(0));
        QVERIFY(!emptyResult.output.warnings.isEmpty());
        QCOMPARE(emptyResult.output.metrics.value("clusterCount"), QString("0"));

        // Cancellation and progress.
        AlgorithmRequest request;
        request.inputLayer = 1;
        request.params = params;
        const AlgorithmResult canceled = AlgorithmRegistry::instance().execute(
            "segmentation.region_growing", request, input, nullptr, {}, []() { return true; });
        QVERIFY(canceled.canceled);

        bool progressCalled = false;
        const AlgorithmResult progressed = AlgorithmRegistry::instance().execute(
            "segmentation.region_growing", request, input, nullptr,
            [&](float fraction, const QString& stage) {
                QVERIFY(fraction >= 0.0f && fraction <= 1.0f);
                QVERIFY(!stage.isEmpty());
                progressCalled = true;
            },
            []() { return false; });
        QVERIFY2(progressed.success, qPrintable(progressed.error));
        QVERIFY(progressCalled);
    }
};

QTEST_GUILESS_MAIN(TestSegmentation)
#include "test_segmentation.moc"
