#include "algo_test_utils.h"

#include <QMetaType>
#include <limits>
#include <stdexcept>

using namespace pcv;
using namespace pcv::algo;
using namespace testutil;

namespace {

AlgorithmSpec minimalSpec(const QString& id)
{
    AlgorithmSpec spec;
    spec.id = id;
    spec.name = QStringLiteral("测试算法");
    spec.category = QStringLiteral("test");
    spec.description = QStringLiteral("仅用于注册表测试");
    return spec;
}

} // namespace

class TestRegistry : public QObject {
    Q_OBJECT

private slots:
    void initTestCase()
    {
        registerBuiltinAlgorithms(AlgorithmRegistry::instance());
    }

    void specificationsMatchContract()
    {
        AlgorithmRegistry& registry = AlgorithmRegistry::instance();
        const QList<AlgorithmSpec> specs = registry.specifications();
        QCOMPARE(specs.size(), 8);

        const QStringList expectedIds = {
            QStringLiteral("normals.estimate"),
            QStringLiteral("filter.voxel_grid"),
            QStringLiteral("filter.passthrough"),
            QStringLiteral("filter.statistical_outlier"),
            QStringLiteral("filter.radius_outlier"),
            QStringLiteral("segmentation.ransac"),
            QStringLiteral("segmentation.euclidean_cluster"),
            QStringLiteral("segmentation.region_growing"),
        };
        const QStringList expectedNames = {
            QStringLiteral("法线估计"),         QStringLiteral("体素降采样"),
            QStringLiteral("直通滤波"),         QStringLiteral("统计离群滤波"),
            QStringLiteral("半径离群滤波"),     QStringLiteral("RANSAC 模型分割"),
            QStringLiteral("欧式聚类"),         QStringLiteral("区域生长分割"),
        };
        const QStringList expectedCategories = {
            QStringLiteral("normals"),      QStringLiteral("filter"),
            QStringLiteral("filter"),       QStringLiteral("filter"),
            QStringLiteral("filter"),       QStringLiteral("segmentation"),
            QStringLiteral("segmentation"), QStringLiteral("segmentation"),
        };

        for (int i = 0; i < expectedIds.size(); ++i) {
            const AlgorithmSpec& spec = specs[i];
            QCOMPARE(spec.id, expectedIds[i]);
            QCOMPARE(spec.name, expectedNames[i]);
            QCOMPARE(spec.category, expectedCategories[i]);
            QVERIFY(!spec.description.isEmpty());
            QVERIFY(!spec.requiresTargetLayer);
            QVERIFY(!spec.supportsPreviewTransform);
            for (const ParamSpec& param : spec.params) {
                QVERIFY(!param.id.isEmpty());
                QVERIFY(!param.label.isEmpty());
                QVERIFY(!param.tooltip.isEmpty());
                QVERIFY(param.defaultValue.isValid());
                if (param.type == ParamType::Enum) {
                    QVERIFY(!param.enumLabels.isEmpty());
                    const int index = param.defaultValue.toInt();
                    QVERIFY(index >= 0 && index < param.enumLabels.size());
                }
            }
            QVERIFY(registry.contains(expectedIds[i]));
            QVERIFY(registry.specification(expectedIds[i]) != nullptr);
        }
        QCOMPARE(registry.specificationsByCategory(QStringLiteral("filter")).size(), 4);
        QCOMPARE(registry.specificationsByCategory(QStringLiteral("segmentation")).size(), 3);
        QCOMPARE(registry.specificationsByCategory(QStringLiteral("normals")).size(), 1);

        // normals.estimate parameters
        {
            const AlgorithmSpec* spec = registry.specification("normals.estimate");
            QCOMPARE(spec->params.size(), 3);
            QCOMPARE(spec->params[0].id, QString("mode"));
            QCOMPARE(spec->params[0].type, ParamType::Enum);
            QCOMPARE(spec->params[0].defaultValue.toInt(), 0);
            QCOMPARE(spec->params[0].enumLabels, QStringList({"半径搜索", "近邻数"}));
            QCOMPARE(spec->params[1].id, QString("radius"));
            QCOMPARE(spec->params[1].type, ParamType::Double);
            QCOMPARE(spec->params[1].defaultValue.toDouble(), 0.1);
            QCOMPARE(spec->params[1].minimum.toDouble(), 1e-6);
            QVERIFY(!spec->params[1].maximum.isValid());
            QCOMPARE(spec->params[2].id, QString("knn"));
            QCOMPARE(spec->params[2].type, ParamType::Int);
            QCOMPARE(spec->params[2].defaultValue.toInt(), 20);
            QCOMPARE(spec->params[2].minimum.toInt(), 3);
            QCOMPARE(spec->params[2].maximum.toInt(), 1000);
        }
        // filter.voxel_grid
        {
            const AlgorithmSpec* spec = registry.specification("filter.voxel_grid");
            QCOMPARE(spec->params.size(), 1);
            QCOMPARE(spec->params[0].id, QString("leafSize"));
            QCOMPARE(spec->params[0].type, ParamType::Double);
            QCOMPARE(spec->params[0].defaultValue.toDouble(), 0.1);
            QCOMPARE(spec->params[0].minimum.toDouble(), 1e-6);
            QVERIFY(!spec->params[0].maximum.isValid());
        }
        // filter.passthrough
        {
            const AlgorithmSpec* spec = registry.specification("filter.passthrough");
            QCOMPARE(spec->params.size(), 3);
            QCOMPARE(spec->params[0].id, QString("axis"));
            QCOMPARE(spec->params[0].type, ParamType::Enum);
            QCOMPARE(spec->params[0].defaultValue.toInt(), 2);
            QCOMPARE(spec->params[0].enumLabels, QStringList({"X", "Y", "Z"}));
            QCOMPARE(spec->params[1].id, QString("lower"));
            QCOMPARE(spec->params[1].defaultValue.toDouble(), 0.0);
            QVERIFY(!spec->params[1].minimum.isValid());
            QVERIFY(!spec->params[1].maximum.isValid());
            QCOMPARE(spec->params[2].id, QString("upper"));
            QCOMPARE(spec->params[2].defaultValue.toDouble(), 1.0);
            QVERIFY(!spec->params[2].minimum.isValid());
            QVERIFY(!spec->params[2].maximum.isValid());
        }
        // filter.statistical_outlier
        {
            const AlgorithmSpec* spec = registry.specification("filter.statistical_outlier");
            QCOMPARE(spec->params.size(), 2);
            QCOMPARE(spec->params[0].id, QString("meanK"));
            QCOMPARE(spec->params[0].type, ParamType::Int);
            QCOMPARE(spec->params[0].defaultValue.toInt(), 20);
            QCOMPARE(spec->params[0].minimum.toInt(), 2);
            QCOMPARE(spec->params[0].maximum.toInt(), 1000);
            QCOMPARE(spec->params[1].id, QString("stdDevMulThresh"));
            QCOMPARE(spec->params[1].type, ParamType::Double);
            QCOMPARE(spec->params[1].defaultValue.toDouble(), 1.0);
            QCOMPARE(spec->params[1].minimum.toDouble(), 1e-6);
            QVERIFY(!spec->params[1].maximum.isValid());
        }
        // filter.radius_outlier
        {
            const AlgorithmSpec* spec = registry.specification("filter.radius_outlier");
            QCOMPARE(spec->params.size(), 2);
            QCOMPARE(spec->params[0].id, QString("radius"));
            QCOMPARE(spec->params[0].type, ParamType::Double);
            QCOMPARE(spec->params[0].defaultValue.toDouble(), 0.1);
            QCOMPARE(spec->params[0].minimum.toDouble(), 1e-6);
            QCOMPARE(spec->params[1].id, QString("minNeighbors"));
            QCOMPARE(spec->params[1].type, ParamType::Int);
            QCOMPARE(spec->params[1].defaultValue.toInt(), 5);
            QCOMPARE(spec->params[1].minimum.toInt(), 1);
            QCOMPARE(spec->params[1].maximum.toInt(), 1000);
        }
        // segmentation.ransac
        {
            const AlgorithmSpec* spec = registry.specification("segmentation.ransac");
            QCOMPARE(spec->params.size(), 3);
            QCOMPARE(spec->params[0].id, QString("model"));
            QCOMPARE(spec->params[0].type, ParamType::Enum);
            QCOMPARE(spec->params[0].defaultValue.toInt(), 0);
            QCOMPARE(spec->params[0].enumLabels, QStringList({"平面", "球体", "圆柱"}));
            QCOMPARE(spec->params[1].id, QString("distanceThreshold"));
            QCOMPARE(spec->params[1].defaultValue.toDouble(), 0.02);
            QCOMPARE(spec->params[1].minimum.toDouble(), 1e-6);
            QCOMPARE(spec->params[2].id, QString("maxIterations"));
            QCOMPARE(spec->params[2].type, ParamType::Int);
            QCOMPARE(spec->params[2].defaultValue.toInt(), 1000);
            QCOMPARE(spec->params[2].minimum.toInt(), 1);
            QCOMPARE(spec->params[2].maximum.toInt(), 1000000);
        }
        // segmentation.euclidean_cluster
        {
            const AlgorithmSpec* spec = registry.specification("segmentation.euclidean_cluster");
            QCOMPARE(spec->params.size(), 3);
            QCOMPARE(spec->params[0].id, QString("clusterTolerance"));
            QCOMPARE(spec->params[0].defaultValue.toDouble(), 0.05);
            QCOMPARE(spec->params[0].minimum.toDouble(), 1e-6);
            QCOMPARE(spec->params[1].id, QString("minClusterSize"));
            QCOMPARE(spec->params[1].defaultValue.toInt(), 10);
            QCOMPARE(spec->params[1].minimum.toInt(), 1);
            QCOMPARE(spec->params[2].id, QString("maxClusterSize"));
            QCOMPARE(spec->params[2].defaultValue.toInt(), 1000000);
            QCOMPARE(spec->params[2].minimum.toInt(), 1);
        }
        // segmentation.region_growing
        {
            const AlgorithmSpec* spec = registry.specification("segmentation.region_growing");
            QCOMPARE(spec->params.size(), 5);
            QCOMPARE(spec->params[0].id, QString("neighborCount"));
            QCOMPARE(spec->params[0].defaultValue.toInt(), 30);
            QCOMPARE(spec->params[0].minimum.toInt(), 3);
            QCOMPARE(spec->params[0].maximum.toInt(), 1000);
            QCOMPARE(spec->params[1].id, QString("smoothnessThresholdDeg"));
            QCOMPARE(spec->params[1].defaultValue.toDouble(), 3.0);
            QCOMPARE(spec->params[1].minimum.toDouble(), 0.0);
            QCOMPARE(spec->params[1].maximum.toDouble(), 180.0);
            QCOMPARE(spec->params[2].id, QString("curvatureThreshold"));
            QCOMPARE(spec->params[2].defaultValue.toDouble(), 1.0);
            QCOMPARE(spec->params[2].minimum.toDouble(), 0.0);
            QVERIFY(!spec->params[2].maximum.isValid());
            QCOMPARE(spec->params[3].id, QString("minClusterSize"));
            QCOMPARE(spec->params[3].defaultValue.toInt(), 50);
            QCOMPARE(spec->params[3].minimum.toInt(), 1);
            QCOMPARE(spec->params[4].id, QString("maxClusterSize"));
            QCOMPARE(spec->params[4].defaultValue.toInt(), 1000000);
            QCOMPARE(spec->params[4].minimum.toInt(), 1);
        }
    }

    void registryRegistrationRules()
    {
        AlgorithmRegistry& registry = AlgorithmRegistry::instance();
        const int baseCount = registry.specifications().size();

        // Empty id and null factory are ignored.
        registry.registerAlgorithm(minimalSpec(QString()), [](const AlgorithmRequest&,
                                                              const PointCloudData::Ptr&,
                                                              const PointCloudData::Ptr&,
                                                              const ProgressCallback&,
                                                              const CancelCallback&) {
            return AlgorithmResult::canceledResult();
        });
        registry.registerAlgorithm(minimalSpec("test.null_factory"), AlgorithmFactory());
        QCOMPARE(registry.specifications().size(), baseCount);
        QVERIFY(!registry.contains("test.null_factory"));

        // Register in order, replace keeps position, specification pointer is stable.
        auto okFactory = [](const AlgorithmRequest&, const PointCloudData::Ptr&,
                            const PointCloudData::Ptr&, const ProgressCallback&,
                            const CancelCallback&) { return AlgorithmResult::canceledResult(); };
        AlgorithmSpec first = minimalSpec("test.alpha");
        first.name = QStringLiteral("甲");
        AlgorithmSpec second = minimalSpec("test.beta");
        second.name = QStringLiteral("乙");
        registry.registerAlgorithm(first, okFactory);
        registry.registerAlgorithm(second, okFactory);
        const AlgorithmSpec* alphaPtr = registry.specification("test.alpha");
        QVERIFY(alphaPtr != nullptr);
        QCOMPARE(alphaPtr->name, QString("甲"));

        AlgorithmSpec alphaReplaced = minimalSpec("test.alpha");
        alphaReplaced.name = QStringLiteral("甲二");
        registry.registerAlgorithm(alphaReplaced, okFactory);
        QCOMPARE(registry.specifications().size(), baseCount + 2);
        QCOMPARE(registry.specification("test.alpha")->name, QString("甲二"));
        const QList<AlgorithmSpec> all = registry.specifications();
        int alphaIndex = -1;
        int betaIndex = -1;
        for (int i = 0; i < all.size(); ++i) {
            if (all[i].id == QStringLiteral("test.alpha"))
                alphaIndex = i;
            else if (all[i].id == QStringLiteral("test.beta"))
                betaIndex = i;
        }
        QVERIFY(alphaIndex >= 0 && betaIndex == alphaIndex + 1);
        QCOMPARE(registry.specificationsByCategory("test").size(), 2);
    }

    void validateRequestRules()
    {
        AlgorithmRegistry& registry = AlgorithmRegistry::instance();
        const PointCloudData::Ptr cloud = buildCloud(planeGrid(3, 3, 0.1));
        QString error;

        QVERIFY(registry.validateRequest("filter.voxel_grid", {}, cloud, nullptr, &error));
        QVERIFY(error.isEmpty());

        // Unknown algorithm / null input.
        QVERIFY(!registry.validateRequest("no.such", {}, cloud, nullptr, &error));
        QVERIFY(!error.isEmpty());
        error.clear();
        QVERIFY(!registry.validateRequest("filter.voxel_grid", {}, nullptr, nullptr, &error));
        QVERIFY(!error.isEmpty());

        // Range / type / finite checks.
        QVERIFY(!registry.validateRequest("filter.voxel_grid", makeParams({{"leafSize", 0.0}}),
                                          cloud, nullptr, &error));
        QVERIFY(!error.isEmpty());
        QVERIFY(!registry.validateRequest("filter.voxel_grid", makeParams({{"leafSize", -1.0}}),
                                          cloud, nullptr, &error));
        QVERIFY(!registry.validateRequest(
            "filter.voxel_grid", makeParams({{"leafSize", std::numeric_limits<double>::quiet_NaN()}}),
            cloud, nullptr, &error));
        QVERIFY(!registry.validateRequest(
            "filter.voxel_grid",
            makeParams({{"leafSize", std::numeric_limits<double>::infinity()}}), cloud, nullptr,
            &error));
        QVERIFY(!registry.validateRequest("filter.voxel_grid",
                                          makeParams({{"leafSize", QStringLiteral("bad")}}),
                                          cloud, nullptr, &error));
        QVERIFY(!registry.validateRequest("filter.voxel_grid", makeParams({{"leafSize", QVariant()}}),
                                          cloud, nullptr, &error));
        QVERIFY(registry.validateRequest("filter.voxel_grid", makeParams({{"leafSize", 1e-6}}),
                                         cloud, nullptr, &error));
        QVERIFY(registry.validateRequest("filter.voxel_grid", makeParams({{"leafSize", 5}}), cloud,
                                         nullptr, &error));

        // Int type checks (integer doubles accepted, fractional / string rejected).
        QVERIFY(!registry.validateRequest("normals.estimate", makeParams({{"knn", 2}}), cloud,
                                          nullptr, &error));
        QVERIFY(!registry.validateRequest("normals.estimate", makeParams({{"knn", 1001}}), cloud,
                                          nullptr, &error));
        QVERIFY(!registry.validateRequest("normals.estimate", makeParams({{"knn", 3.5}}), cloud,
                                          nullptr, &error));
        QVERIFY(!registry.validateRequest("normals.estimate",
                                          makeParams({{"knn", QStringLiteral("20")}}), cloud,
                                          nullptr, &error));
        QVERIFY(registry.validateRequest("normals.estimate", makeParams({{"knn", 3}}), cloud,
                                         nullptr, &error));
        QVERIFY(registry.validateRequest("normals.estimate", makeParams({{"knn", 1000}}), cloud,
                                         nullptr, &error));

        // Enum range checks.
        QVERIFY(!registry.validateRequest("normals.estimate", makeParams({{"mode", 2}}), cloud,
                                          nullptr, &error));
        QVERIFY(!registry.validateRequest("normals.estimate", makeParams({{"mode", -1}}), cloud,
                                          nullptr, &error));
        QVERIFY(!registry.validateRequest("filter.passthrough", makeParams({{"axis", 3}}), cloud,
                                          nullptr, &error));
        QVERIFY(registry.validateRequest("filter.passthrough",
                                         makeParams({{"axis", 2}, {"lower", -1e9}, {"upper", 1e9}}),
                                         cloud, nullptr, &error));

        // Statistical outlier range.
        QVERIFY(!registry.validateRequest("filter.statistical_outlier",
                                          makeParams({{"meanK", 1}}), cloud, nullptr, &error));
        QVERIFY(!registry.validateRequest("filter.statistical_outlier",
                                          makeParams({{"stdDevMulThresh", 0.0}}), cloud, nullptr,
                                          &error));

        // requiresTargetLayer check via temporary registration.
        AlgorithmSpec targetSpec = minimalSpec("test.needs_target");
        targetSpec.requiresTargetLayer = true;
        registry.registerAlgorithm(targetSpec, [](const AlgorithmRequest&,
                                                  const PointCloudData::Ptr&,
                                                  const PointCloudData::Ptr&,
                                                  const ProgressCallback&,
                                                  const CancelCallback&) {
            return AlgorithmResult::canceledResult();
        });
        QVERIFY(!registry.validateRequest("test.needs_target", {}, cloud, nullptr, &error));
        QVERIFY(registry.validateRequest("test.needs_target", {}, cloud, cloud, &error));

        // Bool and Double validation through a temporary algorithm.
        AlgorithmSpec typed = minimalSpec("test.typed");
        ParamSpec boolParamSpec;
        boolParamSpec.id = QStringLiteral("flag");
        boolParamSpec.label = QStringLiteral("开关");
        boolParamSpec.type = ParamType::Bool;
        boolParamSpec.defaultValue = false;
        ParamSpec doubleParamSpec;
        doubleParamSpec.id = QStringLiteral("value");
        doubleParamSpec.label = QStringLiteral("数值");
        doubleParamSpec.type = ParamType::Double;
        doubleParamSpec.defaultValue = 1.0;
        doubleParamSpec.minimum = 0.0;
        doubleParamSpec.maximum = 10.0;
        typed.params = {boolParamSpec, doubleParamSpec};
        registry.registerAlgorithm(typed, [](const AlgorithmRequest&,
                                             const PointCloudData::Ptr&,
                                             const PointCloudData::Ptr&,
                                             const ProgressCallback&,
                                             const CancelCallback&) {
            return AlgorithmResult::canceledResult();
        });
        QVERIFY(registry.validateRequest("test.typed", {}, cloud, nullptr, &error));
        QVERIFY(registry.validateRequest("test.typed",
                                         makeParams({{"flag", true}, {"value", 5}}), cloud,
                                         nullptr, &error));
        QVERIFY(!registry.validateRequest("test.typed", makeParams({{"flag", 1.5}}), cloud, nullptr,
                                          &error));
        QVERIFY(!registry.validateRequest("test.typed", makeParams({{"value", 11.0}}), cloud,
                                          nullptr, &error));
        QVERIFY(!registry.validateRequest("test.typed", makeParams({{"value", -0.1}}), cloud,
                                          nullptr, &error));
    }

    void executeAndParameterHelpers()
    {
        AlgorithmRegistry& registry = AlgorithmRegistry::instance();
        const PointCloudData::Ptr cloud = buildCloud(planeGrid(2, 2, 1.0));

        registry.registerAlgorithm(minimalSpec("test.throws_std"),
                                   [](const AlgorithmRequest&, const PointCloudData::Ptr&,
                                      const PointCloudData::Ptr&, const ProgressCallback&,
                                      const CancelCallback&) -> AlgorithmResult {
                                       throw std::runtime_error("boom");
                                   });
        registry.registerAlgorithm(minimalSpec("test.throws_unknown"),
                                   [](const AlgorithmRequest&, const PointCloudData::Ptr&,
                                      const PointCloudData::Ptr&, const ProgressCallback&,
                                      const CancelCallback&) -> AlgorithmResult {
                                       throw 42;
                                   });
        registry.registerAlgorithm(minimalSpec("test.null_output"),
                                   [](const AlgorithmRequest&, const PointCloudData::Ptr&,
                                      const PointCloudData::Ptr&, const ProgressCallback&,
                                      const CancelCallback&) {
                                       return AlgorithmResult::ok(AlgorithmOutput());
                                   });

        AlgorithmRequest request;
        request.inputLayer = 1;

        AlgorithmResult thrown = registry.execute("test.throws_std", request, cloud, nullptr);
        QVERIFY(!thrown.success);
        QVERIFY(thrown.error.contains(QStringLiteral("boom")));

        AlgorithmResult unknownThrow = registry.execute("test.throws_unknown", request, cloud, nullptr);
        QVERIFY(!unknownThrow.success);
        QVERIFY(!unknownThrow.error.isEmpty());

        AlgorithmResult nullOutput = registry.execute("test.null_output", request, cloud, nullptr);
        QVERIFY(!nullOutput.success);
        QVERIFY(!nullOutput.error.isEmpty());

        AlgorithmRequest invalidRequest;
        invalidRequest.inputLayer = 1;
        invalidRequest.params = makeParams({{"leafSize", -1.0}});
        AlgorithmResult invalid =
            registry.execute("filter.voxel_grid", invalidRequest, cloud, nullptr);
        QVERIFY(!invalid.success);
        QVERIFY(!invalid.error.isEmpty());

        AlgorithmResult missing = registry.execute("missing.algorithm", request, cloud, nullptr);
        QVERIFY(!missing.success);
        QVERIFY(!missing.error.isEmpty());

        // Parameter helpers use defaults when missing.
        AlgorithmSpec helperSpec = minimalSpec("test.helpers");
        ParamSpec d;
        d.id = QStringLiteral("d");
        d.type = ParamType::Double;
        d.defaultValue = 2.5;
        ParamSpec i;
        i.id = QStringLiteral("i");
        i.type = ParamType::Int;
        i.defaultValue = 7;
        ParamSpec b;
        b.id = QStringLiteral("b");
        b.type = ParamType::Bool;
        b.defaultValue = true;
        helperSpec.params = {d, i, b};

        QCOMPARE(paramValue(helperSpec, {}, "d").toDouble(), 2.5);
        QCOMPARE(doubleParam(helperSpec, {}, "d"), 2.5);
        QCOMPARE(intParam(helperSpec, {}, "i"), 7);
        QCOMPARE(boolParam(helperSpec, {}, "b"), true);
        QCOMPARE(doubleParam(helperSpec, makeParams({{"d", 4.25}}), "d"), 4.25);
        QCOMPARE(intParam(helperSpec, makeParams({{"i", 12}}), "i"), 12);
        QCOMPARE(boolParam(helperSpec, makeParams({{"b", false}}), "b"), false);
        QCOMPARE(boolParam(helperSpec, makeParams({{"b", 0}}), "b"), false);
        QVERIFY(!paramValue(helperSpec, {}, "missing").isValid());
    }
};

QTEST_GUILESS_MAIN(TestRegistry)
#include "test_registry.moc"
