#include "algo_test_utils.h"

#include <algorithm>
#include <set>

using namespace pcv;
using namespace pcv::algo;
using namespace testutil;

namespace {

void checkInputUntouched(const PointCloudData& input, const std::vector<Vec3f>& points,
                         const std::vector<Vec3f>& normals, size_t size)
{
    QCOMPARE(input.size(), size);
    QCOMPARE(input.points().size(), points.size());
    for (size_t i = 0; i < points.size(); ++i) {
        QCOMPARE(input.points()[i].x, points[i].x);
        QCOMPARE(input.points()[i].y, points[i].y);
        QCOMPARE(input.points()[i].z, points[i].z);
    }
    QCOMPARE(input.normals().size(), normals.size());
    QCOMPARE(input.hasNormals(), !normals.empty());
}

} // namespace

class TestFilters : public QObject {
    Q_OBJECT

private slots:
    void initTestCase()
    {
        registerBuiltinAlgorithms(AlgorithmRegistry::instance());
    }

    void normalsEstimate()
    {
        const std::vector<Vec3d> grid = planeGrid(12, 12, 0.2);
        const PointCloudData::Ptr input = buildCloud(grid);
        const std::vector<Vec3f> originalPoints = input->points();
        const std::vector<Vec3f> originalNormals = input->normals();

        const AlgorithmResult r = runAlgorithm(
            "normals.estimate", makeParams({{"mode", 1}, {"knn", 10}}), input);
        QVERIFY2(r.success, qPrintable(r.error));
        QVERIFY(r.output.data != nullptr);
        QCOMPARE(r.output.data->size(), input->size());
        QVERIFY(r.output.data->hasNormals());
        QCOMPARE(r.output.data->normals().size(), input->size());
        for (const Vec3f& n : r.output.data->normals()) {
            const double len = std::sqrt(double(n.x) * n.x + double(n.y) * n.y + double(n.z) * n.z);
            QVERIFY2(near(len, 1.0, 1e-4), qPrintable(QString("normal length %1").arg(len)));
            QVERIFY2(n.z > 0.99, qPrintable(QString("normal z %1").arg(n.z)));
        }
        QVERIFY(r.output.data->hasColors());
        QVERIFY(r.output.data->hasScalar("intensity"));
        QVERIFY(r.output.data->hasLabels("classification"));
        QCOMPARE(r.output.data->labelNames("classification").value(1), QStringLiteral("地面"));
        QCOMPARE(r.output.data->labelNames("classification").value(2), QStringLiteral("植被"));
        QVERIFY(!r.output.summary.isEmpty());
        QCOMPARE(r.output.kind, LayerKind::Derived);
        QCOMPARE(r.output.suggestedName, QStringLiteral("法线估计"));
        QCOMPARE(r.output.metrics.value("pointCount"), QString::number(input->size()));
        checkInputUntouched(*input, originalPoints, originalNormals, grid.size());

        // Radius search mode.
        const AlgorithmResult radiusResult = runAlgorithm(
            "normals.estimate", makeParams({{"mode", 0}, {"radius", 0.5}}), input);
        QVERIFY2(radiusResult.success, qPrintable(radiusResult.error));
        QVERIFY(radiusResult.output.data->hasNormals());
        for (const Vec3f& n : radiusResult.output.data->normals()) {
            const double len = std::sqrt(double(n.x) * n.x + double(n.y) * n.y + double(n.z) * n.z);
            QVERIFY(near(len, 1.0, 1e-4));
            QVERIFY(n.z > 0.99);
        }

        // Empty / insufficient point clouds fail.
        QVERIFY(!runAlgorithm("normals.estimate", {}, buildCloud({})).success);
        QVERIFY(!runAlgorithm("normals.estimate", {}, buildCloud({{0, 0, 0}, {1, 0, 0}})).success);

        // Cancellation and progress.
        AlgorithmRequest request;
        request.inputLayer = 1;
        request.params = makeParams({{"mode", 1}, {"knn", 10}});
        const AlgorithmResult canceled = AlgorithmRegistry::instance().execute(
            "normals.estimate", request, input, nullptr, {}, []() { return true; });
        QVERIFY(canceled.canceled);
        QVERIFY(!canceled.success);

        bool progressCalled = false;
        bool fractionsValid = true;
        const AlgorithmResult progressed = AlgorithmRegistry::instance().execute(
            "normals.estimate", request, input, nullptr,
            [&](float fraction, const QString& stage) {
                progressCalled = true;
                if (!(fraction >= 0.0f && fraction <= 1.0f) || stage.isEmpty())
                    fractionsValid = false;
            },
            []() { return false; });
        QVERIFY2(progressed.success, qPrintable(progressed.error));
        QVERIFY(progressCalled);
        QVERIFY(fractionsValid);
    }

    void voxelGridAggregation()
    {
        PointCloudBuilder builder;
        builder.setOrigin({100.0, 200.0, 300.0});
        builder.setPoints({Vec3f{2.2f, 2.2f, 2.2f}, Vec3f{0.2f, 0.2f, 0.2f}, Vec3f{0.4f, 0.4f, 0.4f}});
        builder.setColors({Color3u8{255, 0, 0}, Color3u8{255, 0, 0}, Color3u8{1, 0, 0}});
        builder.setScalar(QStringLiteral("intensity"), {100.0f, 10.0f, 20.0f});
        builder.setLabels(QStringLiteral("classification"), {6, 2, 6},
                          {{1, QStringLiteral("其他")}, {2, QStringLiteral("地面")},
                           {6, QStringLiteral("建筑")}});
        builder.setNormals({Vec3f{1.0f, 0.0f, 0.0f}, Vec3f{0.0f, 0.0f, 1.0f},
                            Vec3f{0.0f, 0.0f, 1.0f}});
        QString error;
        const PointCloudData::Ptr input = builder.build(&error);
        QVERIFY2(input != nullptr, qPrintable(error));

        const AlgorithmResult r = runAlgorithm("filter.voxel_grid", makeParams({{"leafSize", 1.0}}),
                                               input);
        QVERIFY2(r.success, qPrintable(r.error));
        const PointCloudData& out = *r.output.data;
        QCOMPARE(out.size(), size_t(2));
        QVERIFY(r.output.metrics.contains("pointCount"));
        QVERIFY(r.output.metrics.contains("removedCount"));
        QCOMPARE(r.output.metrics.value("pointCount"), QString("2"));
        QCOMPARE(r.output.metrics.value("removedCount"), QString("1"));
        QCOMPARE(r.output.kind, LayerKind::Filtered);
        QCOMPARE(r.output.suggestedName, QStringLiteral("体素降采样"));

        // Sorted by voxel key: (100,200,300) first, centroid of (100.2,200.2,300.2) and
        // (100.4,200.4,300.4).
        QVERIFY2(nearPoint(out.worldPoint(0), 100.3, 200.3, 300.3, 2e-3),
                 qPrintable(QString("%1 %2 %3")
                                .arg(out.worldPoint(0).x)
                                .arg(out.worldPoint(0).y)
                                .arg(out.worldPoint(0).z)));
        QVERIFY(nearPoint(out.worldPoint(1), 102.2, 202.2, 302.2, 2e-3));
        QVERIFY(out.hasColors());
        QCOMPARE(int(out.colors()[0].r), 128);
        QCOMPARE(int(out.colors()[0].g), 0);
        QCOMPARE(int(out.colors()[1].r), 255);
        QVERIFY(out.hasScalar("intensity"));
        QVERIFY(near(out.scalars("intensity")[0], 15.0f, 1e-4));
        QVERIFY(near(out.scalars("intensity")[1], 100.0f, 1e-4));
        QVERIFY(out.hasLabels("classification"));
        QCOMPARE(out.labels("classification")[0], qint32(2)); // tie -> smallest label
        QCOMPARE(out.labels("classification")[1], qint32(6));
        QCOMPARE(out.labelNames("classification").value(2), QStringLiteral("地面"));
        QCOMPARE(out.labelNames("classification").value(6), QStringLiteral("建筑"));
        QVERIFY(out.hasNormals());
        QVERIFY(near(out.normals()[0].x, 0.0f, 1e-5));
        QVERIFY(near(out.normals()[0].z, 1.0f, 1e-5));
        QVERIFY(near(out.normals()[1].x, 1.0f, 1e-5));

        // Input untouched.
        QCOMPARE(input->size(), size_t(3));
        QVERIFY(nearPoint(input->worldPoint(0), 102.2, 202.2, 302.2, 1e-3));

        QVERIFY(!runAlgorithm("filter.voxel_grid", makeParams({{"leafSize", 1.0}}), buildCloud({}))
                     .success);
    }

    void voxelGridUsesWorldCoordinates()
    {
        PointCloudBuilder builder;
        builder.setOrigin({0.6, 0.6, 0.6});
        builder.setPoints({Vec3f{0.0f, 0.0f, 0.0f}, Vec3f{0.8f, 0.0f, 0.0f}});
        QString error;
        const PointCloudData::Ptr input = builder.build(&error);
        QVERIFY2(input != nullptr, qPrintable(error));

        // World coordinates are (0.6,..) -> box 0 and (1.4,..) -> box 1.
        const AlgorithmResult r = runAlgorithm("filter.voxel_grid", makeParams({{"leafSize", 1.0}}),
                                               input);
        QVERIFY2(r.success, qPrintable(r.error));
        const PointCloudData& out = *r.output.data;
        QCOMPARE(out.size(), size_t(2));
        QVERIFY(nearPoint(out.worldPoint(0), 0.6, 0.6, 0.6, 1e-4));
        QVERIFY(nearPoint(out.worldPoint(1), 1.4, 0.6, 0.6, 1e-4));
    }

    void passthroughBoundsAndFields()
    {
        PointCloudBuilder builder;
        builder.setOrigin({1000.0, 2000.0, 3000.0});
        builder.setPoints({Vec3f{0, 0, 0}, Vec3f{1, 0, 0}, Vec3f{2, 0, 0}, Vec3f{3, 0, 0},
                           Vec3f{4, 0, 0}});
        builder.setColors({Color3u8{1, 0, 0}, Color3u8{2, 0, 0}, Color3u8{3, 0, 0}, Color3u8{4, 0, 0},
                           Color3u8{5, 0, 0}});
        builder.setScalar(QStringLiteral("intensity"), {0.f, 1.f, 2.f, 3.f, 4.f});
        builder.setLabels(QStringLiteral("classification"), {1, 2, 1, 2, 1},
                          {{1, QStringLiteral("地面")}, {2, QStringLiteral("植被")}});
        QString error;
        const PointCloudData::Ptr input = builder.build(&error);
        QVERIFY2(input != nullptr, qPrintable(error));
        const std::vector<Vec3f> originalPoints = input->points();
        const std::vector<Vec3f> originalNormals = input->normals();

        const AlgorithmResult r = runAlgorithm(
            "filter.passthrough",
            makeParams({{"axis", 0}, {"lower", 1001.0}, {"upper", 1003.0}}), input);
        QVERIFY2(r.success, qPrintable(r.error));
        const PointCloudData& out = *r.output.data;
        QCOMPARE(out.size(), size_t(3));
        for (size_t i = 0; i < 3; ++i) {
            QVERIFY(near(out.worldPoint(i).x, 1001.0 + double(i), 1e-4));
            QVERIFY(near(out.scalars("intensity")[i], float(1 + i), 1e-5));
            QCOMPARE(int(out.colors()[i].r), int(2 + i));
        }
        QCOMPARE(out.labels("classification")[0], qint32(2));
        QCOMPARE(out.labelNames("classification").value(2), QStringLiteral("植被"));
        QCOMPARE(r.output.kind, LayerKind::Filtered);
        QCOMPARE(r.output.suggestedName, QStringLiteral("直通滤波"));
        QCOMPARE(r.output.metrics.value("pointCount"), QString("3"));
        QVERIFY(r.output.warnings.isEmpty());
        checkInputUntouched(*input, originalPoints, originalNormals, 5);

        // Inclusive boundaries: exact lower/upper are kept.
        const AlgorithmResult inclusive = runAlgorithm(
            "filter.passthrough",
            makeParams({{"axis", 0}, {"lower", 1000.0}, {"upper", 1004.0}}), input);
        QVERIFY(inclusive.success);
        QCOMPARE(inclusive.output.data->size(), size_t(5));

        // Lower > upper fails.
        QVERIFY(!runAlgorithm("filter.passthrough",
                              makeParams({{"axis", 0}, {"lower", 10.0}, {"upper", 0.0}}), input)
                     .success);
        // Empty input fails.
        QVERIFY(!runAlgorithm("filter.passthrough",
                              makeParams({{"axis", 1}, {"lower", 0.0}, {"upper", 1.0}}),
                              buildCloud({}))
                     .success);

        // Empty result succeeds with warning.
        const AlgorithmResult emptyResult = runAlgorithm(
            "filter.passthrough", makeParams({{"axis", 2}, {"lower", 0.0}, {"upper", 1.0}}),
            input);
        QVERIFY2(emptyResult.success, qPrintable(emptyResult.error));
        QVERIFY(emptyResult.output.data != nullptr);
        QCOMPARE(emptyResult.output.data->size(), size_t(0));
        QVERIFY(emptyResult.output.warnings.contains(QStringLiteral("过滤后没有保留任何点")));
        QCOMPARE(emptyResult.output.metrics.value("pointCount"), QString("0"));
    }

    void statisticalOutlierRemovesFarPoints()
    {
        std::vector<Vec3d> pts = planeGrid(10, 10, 0.1);
        const size_t clusterCount = pts.size();
        pts.push_back({50, 50, 50});
        pts.push_back({-40, 30, 20});
        pts.push_back({10, -80, 30});
        const PointCloudData::Ptr input = buildCloud(pts);
        const std::vector<Vec3f> originalPoints = input->points();
        const std::vector<Vec3f> originalNormals = input->normals();

        const AlgorithmResult r = runAlgorithm(
            "filter.statistical_outlier",
            makeParams({{"meanK", 10}, {"stdDevMulThresh", 1.0}}), input);
        QVERIFY2(r.success, qPrintable(r.error));
        const PointCloudData& out = *r.output.data;
        QVERIFY(out.size() <= clusterCount);
        QVERIFY(out.size() >= clusterCount - 10);
        for (size_t i = 0; i < out.size(); ++i) {
            const Vec3d p = out.worldPoint(i);
            QVERIFY2(std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z) < 5.0,
                     "statistical outlier was not removed");
        }
        QVERIFY(out.hasColors());
        QCOMPARE(out.colors().size(), out.size());
        QVERIFY(out.hasScalar("intensity"));
        QCOMPARE(out.scalars("intensity").size(), out.size());
        QVERIFY(out.hasLabels("classification"));
        QCOMPARE(out.labelNames("classification").value(1), QStringLiteral("地面"));
        QCOMPARE(r.output.kind, LayerKind::Filtered);
        QCOMPARE(r.output.suggestedName, QStringLiteral("统计离群滤波"));
        QVERIFY(r.output.metrics.contains("pointCount"));
        QVERIFY(r.output.metrics.contains("removedCount"));
        QVERIFY(r.output.metrics.value("removedCount").toInt() >= 3);
        checkInputUntouched(*input, originalPoints, originalNormals, pts.size());

        // N <= meanK and N < 3 fail; empty fails.
        const PointCloudData::Ptr few = buildCloud(planeGrid(2, 2, 0.1));
        QVERIFY(!runAlgorithm("filter.statistical_outlier", makeParams({{"meanK", 20}}), few).success);
        QVERIFY(!runAlgorithm("filter.statistical_outlier", makeParams({{"meanK", 2}}),
                              buildCloud({{0, 0, 0}, {1, 0, 0}}))
                     .success);
        QVERIFY(!runAlgorithm("filter.statistical_outlier", {}, buildCloud({})).success);

        AlgorithmRequest request;
        request.inputLayer = 1;
        request.params = makeParams({{"meanK", 10}, {"stdDevMulThresh", 1.0}});
        const AlgorithmResult canceled = AlgorithmRegistry::instance().execute(
            "filter.statistical_outlier", request, input, nullptr, {}, []() { return true; });
        QVERIFY(canceled.canceled);
    }

    void radiusOutlierCountsOtherPoints()
    {
        std::vector<Vec3d> pts;
        for (int i = 0; i < 10; ++i)
            pts.push_back({i * 0.01, (i % 3) * 0.01, 0.0});
        pts.push_back({10.0, 0.0, 0.0});
        const PointCloudData::Ptr input = buildCloud(pts);
        const std::vector<Vec3f> originalPoints = input->points();
        const std::vector<Vec3f> originalNormals = input->normals();

        const AlgorithmResult r = runAlgorithm(
            "filter.radius_outlier", makeParams({{"radius", 0.2}, {"minNeighbors", 1}}), input);
        QVERIFY2(r.success, qPrintable(r.error));
        const PointCloudData& out = *r.output.data;
        QCOMPARE(out.size(), size_t(10));
        for (size_t i = 0; i < out.size(); ++i) {
            const Vec3d p = out.worldPoint(i);
            QVERIFY(std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z) < 1.0);
            QCOMPARE(int(out.colors()[i].r), int(input->colors()[i].r));
            QCOMPARE(out.labels("classification")[i], input->labels("classification")[i]);
        }
        QCOMPARE(r.output.metrics.value("pointCount"), QString("10"));
        QCOMPARE(r.output.metrics.value("removedCount"), QString("1"));
        QCOMPARE(r.output.kind, LayerKind::Filtered);
        QCOMPARE(r.output.suggestedName, QStringLiteral("半径离群滤波"));
        checkInputUntouched(*input, originalPoints, originalNormals, pts.size());

        // Empty result succeeds with warning.
        const PointCloudData::Ptr sparse = buildCloud({{0, 0, 0}, {10, 0, 0}});
        const AlgorithmResult emptyResult = runAlgorithm(
            "filter.radius_outlier", makeParams({{"radius", 0.1}, {"minNeighbors", 1}}), sparse);
        QVERIFY2(emptyResult.success, qPrintable(emptyResult.error));
        QCOMPARE(emptyResult.output.data->size(), size_t(0));
        QVERIFY(!emptyResult.output.warnings.isEmpty());

        QVERIFY(!runAlgorithm("filter.radius_outlier", makeParams({{"radius", 0.2}}), buildCloud({}))
                     .success);

        AlgorithmRequest request;
        request.inputLayer = 1;
        request.params = makeParams({{"radius", 0.2}, {"minNeighbors", 1}});
        const AlgorithmResult canceled = AlgorithmRegistry::instance().execute(
            "filter.radius_outlier", request, input, nullptr, {}, []() { return true; });
        QVERIFY(canceled.canceled);
    }

    void voxelGridCancelAndProgress()
    {
        const PointCloudData::Ptr input = buildCloud(planeGrid(30, 30, 0.1));
        AlgorithmRequest request;
        request.inputLayer = 1;
        request.params = makeParams({{"leafSize", 0.05}});
        const AlgorithmResult canceled = AlgorithmRegistry::instance().execute(
            "filter.voxel_grid", request, input, nullptr,
            [](float, const QString&) {}, []() { return true; });
        QVERIFY(canceled.canceled);
        QVERIFY(!canceled.success);

        std::vector<float> fractions;
        const AlgorithmResult progressed = AlgorithmRegistry::instance().execute(
            "filter.voxel_grid", request, input, nullptr,
            [&](float fraction, const QString& stage) {
                QVERIFY(!stage.isEmpty());
                fractions.push_back(fraction);
            },
            []() { return false; });
        QVERIFY2(progressed.success, qPrintable(progressed.error));
        QVERIFY(!fractions.empty());
        QCOMPARE(fractions.front(), 0.0f);
        QCOMPARE(fractions.back(), 1.0f);
        for (float f : fractions) {
            QVERIFY(f >= 0.0f && f <= 1.0f);
        }
    }
};

QTEST_GUILESS_MAIN(TestFilters)
#include "test_filters.moc"
