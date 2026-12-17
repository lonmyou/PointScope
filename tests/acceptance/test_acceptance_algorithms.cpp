// Independent acceptance tests for algorithms, registry, and background runner (A5).
#include "pcv/algorithms/registry.h"
#include "pcv/algorithms/runner.h"
#include "pcv/core/document.h"
#include "pcv/core/point_cloud.h"

#include <QCoreApplication>
#include <QSignalSpy>
#include <QThread>
#include <QtTest>

#include <atomic>
#include <cmath>
#include <map>
#include <random>
#include <set>
#include <tuple>
#include <vector>

using namespace pcv;
using namespace pcv::algo;

namespace {

PointCloudData::Ptr buildCloud(const std::vector<Vec3d>& pts, bool withColors = true,
                               bool withFields = true, const Vec3d& explicitOrigin = {},
                               bool hasExplicitOrigin = false)
{
    PointCloudBuilder b;
    if (hasExplicitOrigin) {
        b.setOrigin(explicitOrigin);
        std::vector<Vec3f> local;
        for (const auto& p : pts)
            local.push_back(Vec3f{float(p.x - explicitOrigin.x), float(p.y - explicitOrigin.y),
                                  float(p.z - explicitOrigin.z)});
        b.setPoints(local);
    } else {
        b.setWorldPoints(pts, true);
    }
    if (withColors) {
        std::vector<Color3u8> colors;
        for (size_t i = 0; i < pts.size(); ++i) {
            colors.push_back(Color3u8{static_cast<quint8>(i % 256), static_cast<quint8>((i * 7) % 256),
                                      static_cast<quint8>((i * 13) % 256)});
        }
        b.setColors(colors);
    }
    if (withFields) {
        std::vector<float> inten;
        std::vector<qint32> cls;
        for (size_t i = 0; i < pts.size(); ++i) {
            inten.push_back(static_cast<float>(i));
            cls.push_back(static_cast<qint32>(i % 2 + 1));
        }
        b.setScalar("intensity", inten);
        b.setLabels("classification", cls, {{1, "地面"}, {2, "植被"}});
    }
    QString err;
    auto data = b.build(&err);
    if (!data)
        qFatal("cloud build failed: %s", qPrintable(err));
    return data;
}

std::vector<Vec3d> planeGrid(int nx, int ny, double spacing, double z = 0.0, double x0 = 0.0,
                             double y0 = 0.0)
{
    std::vector<Vec3d> pts;
    for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j)
            pts.push_back({x0 + i * spacing, y0 + j * spacing, z});
    return pts;
}

QVariantMap params(std::initializer_list<std::pair<QString, QVariant>> init)
{
    QVariantMap m;
    for (const auto& kv : init)
        m.insert(kv.first, kv.second);
    return m;
}

AlgorithmResult runAlg(const QString& id, const QVariantMap& p, const PointCloudData::Ptr& input,
                       const PointCloudData::Ptr& target = nullptr)
{
    AlgorithmRequest req;
    req.inputLayer = 1;
    req.targetLayer = target ? 2 : kInvalidLayerId;
    req.params = p;
    return AlgorithmRegistry::instance().execute(id, req, input, target);
}

bool near(double a, double b, double eps = 1e-3)
{
    return std::abs(a - b) <= eps;
}

bool nearPoint(const Vec3d& p, double x, double y, double z, double eps = 1e-3)
{
    return near(p.x, x, eps) && near(p.y, y, eps) && near(p.z, z, eps);
}

void verifySubsetFields(const PointCloudData& src, const PointCloudData& out,
                        const std::vector<int>& indices)
{
    if (src.hasColors()) {
        QVERIFY(out.hasColors());
        QCOMPARE(out.colors().size(), out.size());
        for (size_t i = 0; i < indices.size(); ++i) {
            QCOMPARE(int(out.colors()[i].r), int(src.colors()[indices[i]].r));
            QCOMPARE(int(out.colors()[i].g), int(src.colors()[indices[i]].g));
        }
    }
    if (src.hasScalar("intensity")) {
        QVERIFY(out.hasScalar("intensity"));
        for (size_t i = 0; i < indices.size(); ++i)
            QVERIFY(near(out.scalars("intensity")[i], src.scalars("intensity")[indices[i]], 1e-5));
    }
    if (src.hasLabels("classification")) {
        QVERIFY(out.hasLabels("classification"));
        for (size_t i = 0; i < indices.size(); ++i)
            QCOMPARE(out.labels("classification")[i], src.labels("classification")[indices[i]]);
    }
}

} // namespace

class TestAcceptanceAlgorithms : public QObject {
    Q_OBJECT

private slots:
    void initTestCase()
    {
        registerBuiltinAlgorithms(AlgorithmRegistry::instance());
    }

    void registrySpecifications()
    {
        auto& reg = AlgorithmRegistry::instance();
        const QStringList expectedIds = {
            "normals.estimate",          "filter.voxel_grid",          "filter.passthrough",
            "filter.statistical_outlier", "filter.radius_outlier",     "segmentation.ransac",
            "segmentation.euclidean_cluster", "segmentation.region_growing",
        };
        for (const QString& id : expectedIds) {
            const AlgorithmSpec* spec = reg.specification(id);
            QVERIFY2(spec != nullptr, qPrintable("missing algorithm " + id));
            QVERIFY(!spec->name.isEmpty());
            QVERIFY(!spec->description.isEmpty());
            QVERIFY(spec->requiresTargetLayer == false);
            QVERIFY(spec->supportsPreviewTransform == false);
        }
        auto paramIds = [&](const QString& id) {
            QStringList ids;
            for (const auto& p : reg.specification(id)->params)
                ids << p.id;
            return ids;
        };
        QCOMPARE(paramIds("normals.estimate"), QStringList({"mode", "radius", "knn"}));
        QCOMPARE(paramIds("filter.voxel_grid"), QStringList({"leafSize"}));
        QCOMPARE(paramIds("filter.passthrough"), QStringList({"axis", "lower", "upper"}));
        QCOMPARE(paramIds("filter.statistical_outlier"), QStringList({"meanK", "stdDevMulThresh"}));
        QCOMPARE(paramIds("filter.radius_outlier"), QStringList({"radius", "minNeighbors"}));
        QCOMPARE(paramIds("segmentation.ransac"),
                 QStringList({"model", "distanceThreshold", "maxIterations"}));
        QCOMPARE(paramIds("segmentation.euclidean_cluster"),
                 QStringList({"clusterTolerance", "minClusterSize", "maxClusterSize"}));
        QCOMPARE(paramIds("segmentation.region_growing"),
                 QStringList({"neighborCount", "smoothnessThresholdDeg", "curvatureThreshold",
                              "minClusterSize", "maxClusterSize"}));

        auto spec = reg.specification("filter.voxel_grid");
        QCOMPARE(spec->params[0].type, ParamType::Double);
        QCOMPARE(spec->params[0].defaultValue.toDouble(), 0.1);
        auto voxel = reg.specification("filter.voxel_grid");

        auto cloud = buildCloud(planeGrid(3, 3, 1.0));
        QString err;
        QVERIFY(reg.validateRequest("filter.voxel_grid", {}, cloud, nullptr, &err));
        QVERIFY(!reg.validateRequest("filter.voxel_grid", params({{"leafSize", 0.0}}), cloud, nullptr,
                                     &err));
        QVERIFY(!err.isEmpty());
        QVERIFY(!reg.validateRequest("filter.voxel_grid", params({{"leafSize", -1.0}}), cloud,
                                     nullptr, &err));
        QVERIFY(!reg.validateRequest("filter.voxel_grid", {}, nullptr, nullptr, &err));
        QVERIFY(!reg.validateRequest("no.such.algorithm", {}, cloud, nullptr, &err));

        auto passthrough = reg.specification("filter.passthrough");
        QVERIFY(!reg.validateRequest("filter.passthrough", params({{"axis", 5}}), cloud, nullptr,
                                     &err));
        QVERIFY(!reg.validateRequest("filter.statistical_outlier", params({{"meanK", 1}}), cloud,
                                     nullptr, &err));
        QVERIFY(!err.isEmpty());
        QVERIFY(voxel != nullptr);
        QCOMPARE(voxel->category, QString("filter"));

        QCOMPARE(passthrough->params[0].type, ParamType::Enum);
        QCOMPARE(passthrough->params[0].enumLabels.size(), 3);
        auto r = reg.execute("no.such.algorithm", AlgorithmRequest{}, cloud, nullptr);
        QVERIFY(!r.success);
        QVERIFY(!r.error.isEmpty());
    }

    void normalsEstimate()
    {
        auto input = buildCloud(planeGrid(7, 7, 0.5));
        auto r = runAlg("normals.estimate",
                        params({{"mode", 1}, {"radius", 1.0}, {"knn", 12}}), input);
        QVERIFY2(r.success, qPrintable(r.error));
        QVERIFY(r.output.data != nullptr);
        QCOMPARE(r.output.data->size(), input->size());
        QVERIFY(r.output.data->hasNormals());
        const auto& normals = r.output.data->normals();
        QCOMPARE(normals.size(), input->size());
        for (const auto& n : normals) {
            const double len = std::sqrt(double(n.x) * n.x + double(n.y) * n.y + double(n.z) * n.z);
            QVERIFY2(near(len, 1.0, 1e-3), qPrintable(QString("normal length %1").arg(len)));
            QVERIFY2(std::abs(n.z) > 0.99, qPrintable(QString("normal z %1").arg(n.z)));
        }
        // Source fields preserved.
        QVERIFY(r.output.data->hasColors());
        QVERIFY(r.output.data->hasScalar("intensity"));
        QVERIFY(r.output.data->hasLabels("classification"));
        QCOMPARE(r.output.kind, LayerKind::Derived);
        QVERIFY(!r.output.suggestedName.isEmpty());

        // Radius mode.
        auto r2 = runAlg("normals.estimate", params({{"mode", 0}, {"radius", 1.0}}), input);
        QVERIFY2(r2.success, qPrintable(r2.error));
        QVERIFY(r2.output.data->hasNormals());
        QVERIFY(std::abs(r2.output.data->normals()[24].z) > 0.99);

        // Empty / too few points fail.
        auto empty = buildCloud({});
        QVERIFY(!runAlg("normals.estimate", {}, empty).success);
        auto two = buildCloud({{0, 0, 0}, {1, 0, 0}});
        QVERIFY(!runAlg("normals.estimate", {}, two).success);
    }

    void voxelGrid()
    {
        // Explicit origin offset and world-space voxel keys.
        std::vector<Vec3d> pts = {
            {102.2, 202.2, 302.2}, // voxel (102,202,302)
            {100.2, 200.2, 300.2}, // voxel (100,200,300)
            {100.4, 200.4, 300.4}, // same voxel as above
        };
        PointCloudBuilder b;
        b.setOrigin({100.0, 200.0, 300.0});
        b.setPoints({Vec3f{2.2f, 2.2f, 2.2f}, Vec3f{0.2f, 0.2f, 0.2f}, Vec3f{0.4f, 0.4f, 0.4f}});
        b.setColors({Color3u8{255, 0, 0}, Color3u8{255, 0, 0}, Color3u8{1, 0, 0}});
        b.setScalar("intensity", {100.0f, 10.0f, 20.0f});
        b.setLabels("classification", {6, 2, 6}); // tie -> smaller label 2
        auto input = b.build();
        QVERIFY(input);
        auto r = runAlg("filter.voxel_grid", params({{"leafSize", 1.0}}), input);
        QVERIFY2(r.success, qPrintable(r.error));
        const auto& out = *r.output.data;
        QCOMPARE(out.size(), size_t(2));
        // Sorted by voxel key: (100,200,300) first.
        QVERIFY2(nearPoint(out.worldPoint(0), 100.3, 200.3, 300.3, 2e-3),
                 qPrintable(QString("%1 %2 %3")
                                .arg(out.worldPoint(0).x)
                                .arg(out.worldPoint(0).y)
                                .arg(out.worldPoint(0).z)));
        QVERIFY(nearPoint(out.worldPoint(1), 102.2, 202.2, 302.2, 2e-3));
        QVERIFY(out.hasColors());
        QCOMPARE(int(out.colors()[0].r), 128); // (255 + 1)/2 -> 128
        QVERIFY(near(out.scalars("intensity")[0], 15.0f, 1e-4));
        QCOMPARE(out.labels("classification")[0], qint32(2));
        QVERIFY(r.output.metrics.contains("pointCount"));
        QCOMPARE(r.output.metrics.value("pointCount"), QString("2"));
        QCOMPARE(r.output.kind, LayerKind::Filtered);
        QCOMPARE(r.output.suggestedName, QString("体素降采样"));

        auto empty = buildCloud({});
        QVERIFY(!runAlg("filter.voxel_grid", params({{"leafSize", 1.0}}), empty).success);
    }

    void passthrough()
    {
        PointCloudBuilder b;
        b.setOrigin({1000.0, 2000.0, 3000.0});
        b.setPoints({Vec3f{0, 0, 0}, Vec3f{1, 0, 0}, Vec3f{2, 0, 0}, Vec3f{3, 0, 0}, Vec3f{4, 0, 0}});
        b.setColors({Color3u8{1, 0, 0}, Color3u8{2, 0, 0}, Color3u8{3, 0, 0}, Color3u8{4, 0, 0},
                     Color3u8{5, 0, 0}});
        b.setScalar("intensity", {0.f, 1.f, 2.f, 3.f, 4.f});
        auto input = b.build();
        QVERIFY(input);
        // Axis X in world coordinates: keep [1001, 1003] inclusive.
        auto r = runAlg("filter.passthrough",
                        params({{"axis", 0}, {"lower", 1001.0}, {"upper", 1003.0}}), input);
        QVERIFY2(r.success, qPrintable(r.error));
        const auto& out = *r.output.data;
        QCOMPARE(out.size(), size_t(3));
        for (size_t i = 0; i < 3; ++i) {
            QVERIFY(near(out.worldPoint(i).x, 1001.0 + i, 1e-4));
            QVERIFY(near(out.scalars("intensity")[i], float(1 + i), 1e-5));
            QCOMPARE(int(out.colors()[i].r), int(2 + i));
        }
        QCOMPARE(r.output.kind, LayerKind::Filtered);
        QCOMPARE(r.output.suggestedName, QString("直通滤波"));

        auto emptyRes = runAlg("filter.passthrough",
                               params({{"axis", 2}, {"lower", 0.0}, {"upper", 1.0}}), input);
        QVERIFY2(emptyRes.success, qPrintable(emptyRes.error));
        QVERIFY(emptyRes.output.data != nullptr);
        QCOMPARE(emptyRes.output.data->size(), size_t(0));
        QVERIFY(!emptyRes.output.warnings.isEmpty());

        QVERIFY(!runAlg("filter.passthrough",
                        params({{"axis", 0}, {"lower", 10.0}, {"upper", 0.0}}), input)
                     .success);
        QVERIFY(!runAlg("filter.passthrough", params({{"axis", 1}, {"lower", 0.0}, {"upper", 1.0}}),
                        buildCloud({}))
                     .success);
    }

    void statisticalAndRadiusOutlier()
    {
        std::vector<Vec3d> pts = planeGrid(10, 10, 0.1); // 100 cluster points
        const int clusterCount = int(pts.size());
        pts.push_back({50, 50, 50});
        pts.push_back({-40, 30, 20});
        pts.push_back({10, -80, 30});
        auto input = buildCloud(pts);

        auto r = runAlg("filter.statistical_outlier",
                        params({{"meanK", 10}, {"stdDevMulThresh", 1.0}}), input);
        QVERIFY2(r.success, qPrintable(r.error));
        const auto& out = *r.output.data;
        QVERIFY(out.size() <= size_t(clusterCount));
        QVERIFY(out.size() >= size_t(clusterCount - 10)); // only far outliers should go
        for (size_t i = 0; i < out.size(); ++i) {
            const Vec3d p = out.worldPoint(i);
            QVERIFY2(std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z) < 5.0,
                     "statistical outlier was not removed");
        }
        QCOMPARE(r.output.kind, LayerKind::Filtered);
        QVERIFY(r.output.metrics.contains("pointCount"));
        QVERIFY(r.output.metrics.contains("removedCount"));
        QVERIFY(r.output.metrics.value("removedCount").toInt() >= 3);

        auto few = buildCloud(planeGrid(2, 2, 0.1)); // 4 points < meanK default 20
        QVERIFY(!runAlg("filter.statistical_outlier", params({{"meanK", 20}}), few).success);
        QVERIFY(!runAlg("filter.statistical_outlier", {}, buildCloud({})).success);

        // Radius outlier: 10 clustered points + one isolated point.
        std::vector<Vec3d> rp;
        for (int i = 0; i < 10; ++i)
            rp.push_back({i * 0.01, (i % 3) * 0.01, 0.0});
        rp.push_back({10.0, 0.0, 0.0});
        auto rInput = buildCloud(rp);
        // minNeighbors counts OTHER points; isolated point has zero neighbours.
        auto rr = runAlg("filter.radius_outlier", params({{"radius", 0.2}, {"minNeighbors", 1}}),
                         rInput);
        QVERIFY2(rr.success, qPrintable(rr.error));
        QCOMPARE(rr.output.data->size(), size_t(10));
        for (size_t i = 0; i < rr.output.data->size(); ++i) {
            const Vec3d p = rr.output.data->worldPoint(i);
            QVERIFY(std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z) < 1.0);
        }
        QVERIFY(rr.output.metrics.value("removedCount").toInt() == 1);
        // Verify attributes subset preserved.
        verifySubsetFields(*rInput, *rr.output.data,
                           {0, 1, 2, 3, 4, 5, 6, 7, 8, 9});
        QVERIFY(!runAlg("filter.radius_outlier", params({{"radius", 0.2}}), buildCloud({})).success);
    }

    void ransacModels()
    {
        // Plane z=1.5 with 100 inliers + 20 outliers.
        std::vector<Vec3d> pts = planeGrid(10, 10, 0.5, 1.5);
        const int planeCount = int(pts.size());
        std::mt19937 rng(7);
        std::uniform_real_distribution<double> ud(5.0, 8.0);
        for (int i = 0; i < 20; ++i)
            pts.push_back({ud(rng), ud(rng), 5.0 + (i % 3) * 0.7});
        auto input = buildCloud(pts);
        auto r = runAlg("segmentation.ransac",
                        params({{"model", 0}, {"distanceThreshold", 0.02}, {"maxIterations", 2000}}),
                        input);
        QVERIFY2(r.success, qPrintable(r.error));
        QVERIFY(r.output.data != nullptr);
        QCOMPARE(r.output.data->size(), size_t(planeCount));
        for (size_t i = 0; i < r.output.data->size(); ++i) {
            const Vec3d p = r.output.data->worldPoint(i);
            QVERIFY2(near(p.z, 1.5, 0.021), qPrintable(QString("z=%1").arg(p.z)));
            QVERIFY(p.x <= 4.5 + 1e-4 && p.y <= 4.5 + 1e-4);
        }
        QCOMPARE(r.output.kind, LayerKind::Segmented);
        QCOMPARE(r.output.metrics.value("inlierCount"), QString::number(planeCount));
        QVERIFY(!r.output.details.isEmpty());
        QVERIFY(!r.output.summary.isEmpty());
        // Fields of inliers preserved (first plane point index 0).
        verifySubsetFields(*input, *r.output.data,
                           [&] {
                               std::vector<int> idx;
                               for (int i = 0; i < planeCount; ++i)
                                   idx.push_back(i);
                               return idx;
                           }());
        // Determinism: second run with same inputs/params yields identical output size.
        auto r2 = runAlg("segmentation.ransac",
                         params({{"model", 0}, {"distanceThreshold", 0.02}, {"maxIterations", 2000}}),
                         input);
        QVERIFY(r2.success);
        QCOMPARE(r2.output.data->size(), r.output.data->size());

        // Empty / too few points fail.
        QVERIFY(!runAlg("segmentation.ransac", {}, buildCloud({})).success);
        QVERIFY(!runAlg("segmentation.ransac", {}, buildCloud({{0, 0, 0}, {1, 0, 0}})).success);

        // Sphere model: 300 points on a sphere of radius 2.
        std::vector<Vec3d> sphere;
        const int ns = 300;
        const double ga = M_PI * (3.0 - std::sqrt(5.0));
        for (int i = 0; i < ns; ++i) {
            const double y = 1.0 - (i / double(ns - 1)) * 2.0;
            const double rr = std::sqrt(std::max(0.0, 1.0 - y * y));
            const double th = ga * i;
            sphere.push_back({2.0 * std::cos(th) * rr, 2.0 * y, 2.0 * std::sin(th) * rr});
        }
        for (int i = 0; i < 10; ++i)
            sphere.push_back({20.0 + i, 0, 0});
        auto sphereCloud = buildCloud(sphere);
        auto rs = runAlg("segmentation.ransac",
                         params({{"model", 1}, {"distanceThreshold", 0.05}, {"maxIterations", 3000}}),
                         sphereCloud);
        QVERIFY2(rs.success, qPrintable(rs.error));
        QVERIFY2(rs.output.data->size() >= size_t(250),
                 qPrintable(QString("sphere inliers %1").arg(rs.output.data->size())));
        for (size_t i = 0; i < rs.output.data->size(); ++i) {
            const Vec3d p = rs.output.data->worldPoint(i);
            const double rad = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            QVERIFY2(near(rad, 2.0, 0.06), qPrintable(QString("radius %1").arg(rad)));
        }
        QVERIFY(!rs.output.details.isEmpty());
        QVERIFY(!rs.output.summary.isEmpty());

        // Cylinder model: radius 1 along Z, z in [0, 4].
        std::vector<Vec3d> cyl;
        const int nc = 300;
        for (int i = 0; i < nc; ++i) {
            const double a = i * 2.0 * M_PI / 60.0 * 3.0; // wrap around, deterministic
            const double z = (i * 17 % 400) / 100.0;
            cyl.push_back({std::cos(a), std::sin(a), z});
        }
        for (int i = 0; i < 10; ++i)
            cyl.push_back({15.0 + i, 15.0, 15.0});
        auto cylCloud = buildCloud(cyl);
        auto rc = runAlg("segmentation.ransac",
                         params({{"model", 2}, {"distanceThreshold", 0.05}, {"maxIterations", 3000}}),
                         cylCloud);
        QVERIFY2(rc.success, qPrintable(rc.error));
        QVERIFY2(rc.output.data->size() >= size_t(200),
                 qPrintable(QString("cylinder inliers %1").arg(rc.output.data->size())));
        for (size_t i = 0; i < rc.output.data->size(); ++i) {
            const Vec3d p = rc.output.data->worldPoint(i);
            const double rad = std::sqrt(p.x * p.x + p.y * p.y);
            QVERIFY2(near(rad, 1.0, 0.06), qPrintable(QString("cyl radius %1").arg(rad)));
            QVERIFY(p.z > -0.1 && p.z < 4.1);
        }
        QVERIFY(!rc.output.details.isEmpty());
        QVERIFY(!rc.output.summary.isEmpty());
    }

    void euclideanClustering()
    {
        std::vector<Vec3d> pts;
        for (int i = 0; i < 8; ++i)
            pts.push_back({i * 0.05, 0.0, 0.0}); // cluster A near (0,0,0)
        for (int i = 0; i < 8; ++i)
            pts.push_back({5.0 + i * 0.05, 0.0, 0.0}); // cluster B near (5,0,0)
        pts.push_back({10, 10, 10}); // noise
        pts.push_back({0, 5, 0});    // noise
        auto input = buildCloud(pts);
        auto r = runAlg("segmentation.euclidean_cluster",
                        params({{"clusterTolerance", 0.2},
                                {"minClusterSize", 3},
                                {"maxClusterSize", 100}}),
                        input);
        QVERIFY2(r.success, qPrintable(r.error));
        const auto& out = *r.output.data;
        QCOMPARE(out.size(), size_t(16));
        QVERIFY(out.hasLabels("cluster"));
        const auto labels = out.labels("cluster");
        QCOMPARE(labels.size(), size_t(16));
        const QList<qint32> uniq = out.uniqueLabels("cluster");
        QCOMPARE(uniq.size(), 2);
        QCOMPARE(r.output.metrics.value("clusterCount"), QString("2"));
        QCOMPARE(r.output.kind, LayerKind::Segmented);
        QCOMPARE(r.output.suggestedName, QString("欧式聚类"));
        const auto names = out.labelNames("cluster");
        QVERIFY(!names.isEmpty());
        QVERIFY(names.value(uniq[0]).contains("实例"));
        // Each label must correspond to a single geometric cluster; noise excluded.
        for (size_t i = 0; i < out.size(); ++i) {
            const Vec3d p = out.worldPoint(i);
            QVERIFY2(std::abs(p.x) < 1.0 || std::abs(p.x - 5.35) < 1.0,
                     qPrintable(QString("unexpected point %1 %2 %3").arg(p.x).arg(p.y).arg(p.z)));
            QVERIFY(p.z < 0.5);
            QVERIFY(p.y < 0.5);
        }
        // Labels must separate the two clusters.
        for (qint32 lab : uniq) {
            std::vector<double> xs;
            for (size_t i = 0; i < out.size(); ++i)
                if (labels[i] == lab)
                    xs.push_back(out.worldPoint(i).x);
            QVERIFY(xs.size() >= 7);
            bool allLeft = true, allRight = true;
            for (double x : xs) {
                if (x > 1.0)
                    allLeft = false;
                if (x < 4.0)
                    allRight = false;
            }
            QVERIFY(allLeft || allRight);
        }
        // Colors/scalars subset preserved: output point 0 must be input point 0 if discovery order
        // starts with cluster A, but to remain order-agnostic check that every output color exists
        // in input under the same coordinates.
        if (input->hasColors()) {
            QVERIFY(out.hasColors());
            for (size_t i = 0; i < out.size(); ++i) {
                const Vec3d p = out.worldPoint(i);
                int srcIdx = -1;
                for (size_t j = 0; j < input->size(); ++j) {
                    if (near(input->worldPoint(j).x, p.x, 1e-4) &&
                        near(input->worldPoint(j).y, p.y, 1e-4) &&
                        near(input->worldPoint(j).z, p.z, 1e-4)) {
                        srcIdx = int(j);
                        break;
                    }
                }
                QVERIFY(srcIdx >= 0);
                QCOMPARE(int(out.colors()[i].r), int(input->colors()[srcIdx].r));
            }
        }

        auto emptyRes = runAlg("segmentation.euclidean_cluster",
                               params({{"clusterTolerance", 0.2},
                                       {"minClusterSize", 3},
                                       {"maxClusterSize", 100}}),
                               buildCloud({{0, 0, 0}, {10, 10, 10}}));
        QVERIFY2(emptyRes.success, qPrintable(emptyRes.error));
        QCOMPARE(emptyRes.output.data->size(), size_t(0));
        QVERIFY(!emptyRes.output.warnings.isEmpty());
        QVERIFY(!runAlg("segmentation.euclidean_cluster",
                        params({{"minClusterSize", 10}, {"maxClusterSize", 5}}), input)
                     .success);
        QVERIFY(!runAlg("segmentation.euclidean_cluster", {}, buildCloud({})).success);
    }

    void regionGrowing()
    {
        // Two separated flat patches (21x21 each, spacing 0.05) -> at least two clusters.
        auto p1 = planeGrid(21, 21, 0.05, 0.0);
        auto p2 = planeGrid(21, 21, 0.05, 2.0, 5.0, 0.0);
        std::vector<Vec3d> pts = p1;
        pts.insert(pts.end(), p2.begin(), p2.end());
        auto input = buildCloud(pts);
        auto r = runAlg("segmentation.region_growing",
                        params({{"neighborCount", 20},
                                {"smoothnessThresholdDeg", 5.0},
                                {"curvatureThreshold", 1.0},
                                {"minClusterSize", 30},
                                {"maxClusterSize", 10000}}),
                        input);
        QVERIFY2(r.success, qPrintable(r.error));
        const auto& out = *r.output.data;
        QVERIFY(out.hasLabels("cluster"));
        const auto uniq = out.uniqueLabels("cluster");
        QVERIFY2(uniq.size() >= 2,
                 qPrintable(QString("region growing clusters: %1, points %2")
                                .arg(uniq.size())
                                .arg(out.size())));
        QVERIFY(r.output.metrics.value("clusterCount").toInt() >= 2);
        QCOMPARE(r.output.kind, LayerKind::Segmented);
        QCOMPARE(r.output.suggestedName, QString("区域生长分割"));
        // Every output point must be inside one of the two patches (no cross-contamination check).
        for (size_t i = 0; i < out.size(); ++i) {
            const Vec3d p = out.worldPoint(i);
            QVERIFY(near(p.z, 0.0, 1e-3) || near(p.z, 2.0, 1e-3));
        }
        QVERIFY(!runAlg("segmentation.region_growing",
                        params({{"minClusterSize", 10}, {"maxClusterSize", 5}}), input)
                     .success);
        QVERIFY(!runAlg("segmentation.region_growing", {}, buildCloud({})).success);
    }

    void cancelAndProgressCallbacks()
    {
        auto input = buildCloud(planeGrid(30, 30, 0.1));
        AlgorithmRequest req;
        req.inputLayer = 1;
        req.params = params({{"leafSize", 0.05}});
        auto r = AlgorithmRegistry::instance().execute(
            "filter.voxel_grid", req, input, nullptr,
            [](float frac, const QString&) { Q_UNUSED(frac); }, []() { return true; });
        QVERIFY(r.canceled);
        QVERIFY(!r.success);

        bool progressCalled = false;
        r = AlgorithmRegistry::instance().execute(
            "filter.voxel_grid", req, input, nullptr,
            [&](float frac, const QString&) {
                if (frac >= 0.0f && frac <= 1.0f)
                    progressCalled = true;
            },
            []() { return false; });
        QVERIFY2(r.success, qPrintable(r.error));
        QVERIFY(progressCalled);
    }

    void backgroundRunner()
    {
        Document doc;
        Layer layer;
        layer.name = "Run";
        layer.data = buildCloud(planeGrid(20, 20, 0.1));
        const LayerId id = doc.addLayer(layer);
        auto& reg = AlgorithmRegistry::instance();
        QVERIFY(reg.contains("filter.voxel_grid"));
        const int inputSize = int(layer.data->size());

        AlgorithmRunner runner;
        quint64 startedId = 0;
        quint64 finishedId = 0;
        AlgorithmOutput finishedOutput;
        AlgorithmRequest finishedRequest;
        bool finishedOnGui = false;
        bool progressOnGui = true;
        int progressCount = 0;
        int busyCount = 0;
        QString failedError;
        bool canceled = false;
        QObject::connect(&runner, &AlgorithmRunner::taskStarted, this,
                         [&](quint64 tid, const QString& alg) {
                             if (alg == "filter.voxel_grid")
                                 startedId = tid;
                         });
        QObject::connect(&runner, &AlgorithmRunner::taskFinished, this,
                         [&](quint64 tid, const QString& alg, const AlgorithmRequest& req,
                             const AlgorithmOutput& out) {
                             if (alg == "filter.voxel_grid") {
                                 finishedId = tid;
                                 finishedOutput = out;
                                 finishedRequest = req;
                                 finishedOnGui =
                                     QThread::currentThread() == QCoreApplication::instance()->thread();
                             }
                         });
        QObject::connect(&runner, &AlgorithmRunner::taskFailed, this,
                         [&](quint64, const QString&, const AlgorithmRequest&, const QString& err) {
                             failedError = err;
                         });
        QObject::connect(&runner, &AlgorithmRunner::taskCanceled, this,
                         [&](quint64, const QString&) { canceled = true; });
        QObject::connect(&runner, &AlgorithmRunner::progress, this,
                         [&](quint64, float, const QString&) {
                             ++progressCount;
                             progressOnGui = progressOnGui &&
                                             QThread::currentThread() ==
                                                 QCoreApplication::instance()->thread();
                         });
        QObject::connect(&runner, &AlgorithmRunner::busyChanged, this, [&](bool) { ++busyCount; });

        AlgorithmRequest req;
        req.inputLayer = id;
        req.params = params({{"leafSize", 0.25}});
        const quint64 tid = runner.enqueue(&doc, "filter.voxel_grid", req);
        QVERIFY(tid > 0);
        QCOMPARE(startedId, tid);
        QTRY_VERIFY_WITH_TIMEOUT(finishedId == tid, 15000);
        QVERIFY2(failedError.isEmpty(), qPrintable(failedError));
        QVERIFY(finishedOutput.data != nullptr);
        QVERIFY(finishedOutput.data->size() > 0 && finishedOutput.data->size() < size_t(inputSize));
        QCOMPARE(finishedRequest.inputLayer, id);
        QCOMPARE(finishedRequest.params.value("leafSize").toDouble(), 0.25);
        QVERIFY(finishedOnGui);
        QVERIFY(progressOnGui);
        QVERIFY(progressCount >= 0);
        QVERIFY(busyCount >= 2);
        QVERIFY(runner.lastError().isEmpty());
        QTRY_VERIFY_WITH_TIMEOUT(!runner.isBusy(), 5000);
        runner.waitForIdle();

        // Invalid requests are rejected with id 0 and an error.
        QCOMPARE(runner.enqueue(nullptr, "filter.voxel_grid", req), quint64(0));
        QVERIFY(!runner.lastError().isEmpty());
        AlgorithmRequest badReq;
        badReq.inputLayer = 99999;
        QCOMPARE(runner.enqueue(&doc, "filter.voxel_grid", badReq), quint64(0));
        QVERIFY(!runner.lastError().isEmpty());
        QCOMPARE(runner.enqueue(&doc, "no.such.algorithm", req), quint64(0));
        QVERIFY(!runner.lastError().isEmpty());
        AlgorithmRequest badParam = req;
        badParam.params = params({{"leafSize", -3.0}});
        QCOMPARE(runner.enqueue(&doc, "filter.voxel_grid", badParam), quint64(0));
        QVERIFY(!runner.lastError().isEmpty());

        // Cancel a pending/running task on a larger cloud; cooperative cancellation must end in
        // taskCanceled (or taskFinished if it completed before cancellation was observed).
        Layer big;
        big.name = "Big";
        big.data = buildCloud(planeGrid(300, 300, 0.05)); // 90k points
        const LayerId bigId = doc.addLayer(big);
        bool bigFinished = false;
        bool bigCanceled = false;
        QObject::connect(&runner, &AlgorithmRunner::taskFinished, this,
                         [&](quint64, const QString& alg, const AlgorithmRequest&,
                             const AlgorithmOutput&) {
                             if (alg == "filter.statistical_outlier")
                                 bigFinished = true;
                         });
        QObject::connect(&runner, &AlgorithmRunner::taskCanceled, this,
                         [&](quint64, const QString& alg) {
                             if (alg == "filter.statistical_outlier")
                                 bigCanceled = true;
                         });
        AlgorithmRequest bigReq;
        bigReq.inputLayer = bigId;
        bigReq.params = params({{"meanK", 30}, {"stdDevMulThresh", 1.0}});
        QVERIFY(runner.enqueue(&doc, "filter.statistical_outlier", bigReq) > 0);
        runner.cancelCurrent();
        QTRY_VERIFY_WITH_TIMEOUT(bigCanceled || bigFinished, 20000);
        QVERIFY(bigCanceled || bigFinished);
        runner.waitForIdle();
    }
};

QTEST_GUILESS_MAIN(TestAcceptanceAlgorithms)
#include "test_acceptance_algorithms.moc"
