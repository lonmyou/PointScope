#include "algorithm_common.h"

#include "pcv/algorithms/registry.h"

#include <QVariant>

namespace pcv::algo::detail {

namespace {

ParamSpec makeEnumParam(const QString& id, const QString& label, int defaultIndex,
                        const QStringList& enumLabels, const QString& tooltip)
{
    ParamSpec p;
    p.id = id;
    p.label = label;
    p.type = ParamType::Enum;
    p.defaultValue = defaultIndex;
    p.step = 1.0;
    p.tooltip = tooltip;
    p.enumLabels = enumLabels;
    return p;
}

ParamSpec makeIntParam(const QString& id, const QString& label, int defaultValue,
                       const QVariant& minimum, const QVariant& maximum, int step,
                       const QString& unit, const QString& tooltip)
{
    ParamSpec p;
    p.id = id;
    p.label = label;
    p.type = ParamType::Int;
    p.defaultValue = defaultValue;
    p.minimum = minimum;
    p.maximum = maximum;
    p.step = step;
    p.unit = unit;
    p.tooltip = tooltip;
    return p;
}

ParamSpec makeDoubleParam(const QString& id, const QString& label, double defaultValue,
                          const QVariant& minimum, const QVariant& maximum, double step,
                          const QString& unit, const QString& tooltip)
{
    ParamSpec p;
    p.id = id;
    p.label = label;
    p.type = ParamType::Double;
    p.defaultValue = defaultValue;
    p.minimum = minimum;
    p.maximum = maximum;
    p.step = step;
    p.unit = unit;
    p.tooltip = tooltip;
    return p;
}

BuiltinSpecs createSpecs()
{
    BuiltinSpecs specs;
    const QVariant noLimit;

    // normals.estimate
    {
        AlgorithmSpec s;
        s.id = QStringLiteral("normals.estimate");
        s.name = QStringLiteral("法线估计");
        s.category = QStringLiteral("normals");
        s.description = QStringLiteral("使用半径搜索或 K 近邻搜索估计点云法线，输出归一化法线向量。");
        s.params = {
            makeEnumParam(QStringLiteral("mode"), QStringLiteral("搜索模式"), 0,
                          {QStringLiteral("半径搜索"), QStringLiteral("近邻数")},
                          QStringLiteral("选择按半径范围或按近邻数量搜索邻域")),
            makeDoubleParam(QStringLiteral("radius"), QStringLiteral("搜索半径"), 0.1, 1e-6, noLimit,
                            0.01, QStringLiteral("m"),
                            QStringLiteral("半径搜索模式下用于查找邻域点的半径")),
            makeIntParam(QStringLiteral("knn"), QStringLiteral("近邻数"), 20, 3, 1000, 1,
                         QString(), QStringLiteral("近邻数模式下参与法线计算的邻域点数量")),
        };
        s.requiresTargetLayer = false;
        s.supportsPreviewTransform = false;
        specs.normalsEstimate = s;
    }

    // filter.voxel_grid
    {
        AlgorithmSpec s;
        s.id = QStringLiteral("filter.voxel_grid");
        s.name = QStringLiteral("体素降采样");
        s.category = QStringLiteral("filter");
        s.description = QStringLiteral("按世界坐标体素网格分箱降采样，每个体素输出质心并保留与聚合原有字段。");
        s.params = {
            makeDoubleParam(QStringLiteral("leafSize"), QStringLiteral("体素边长"), 0.1, 1e-6,
                            noLimit, 0.01, QStringLiteral("m"),
                            QStringLiteral("世界坐标下体素网格的边长")),
        };
        s.requiresTargetLayer = false;
        s.supportsPreviewTransform = false;
        specs.voxelGrid = s;
    }

    // filter.passthrough
    {
        AlgorithmSpec s;
        s.id = QStringLiteral("filter.passthrough");
        s.name = QStringLiteral("直通滤波");
        s.category = QStringLiteral("filter");
        s.description = QStringLiteral("沿指定世界坐标轴保留闭区间内的点，保持原始点顺序。");
        s.params = {
            makeEnumParam(QStringLiteral("axis"), QStringLiteral("坐标轴"), 2,
                          {QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z")},
                          QStringLiteral("选择用于筛选的世界坐标轴")),
            makeDoubleParam(QStringLiteral("lower"), QStringLiteral("下限"), 0.0, noLimit, noLimit,
                            0.1, QStringLiteral("m"), QStringLiteral("保留点的坐标下限（包含）")),
            makeDoubleParam(QStringLiteral("upper"), QStringLiteral("上限"), 1.0, noLimit, noLimit,
                            0.1, QStringLiteral("m"), QStringLiteral("保留点的坐标上限（包含）")),
        };
        s.requiresTargetLayer = false;
        s.supportsPreviewTransform = false;
        specs.passthrough = s;
    }

    // filter.statistical_outlier
    {
        AlgorithmSpec s;
        s.id = QStringLiteral("filter.statistical_outlier");
        s.name = QStringLiteral("统计离群滤波");
        s.category = QStringLiteral("filter");
        s.description = QStringLiteral("基于邻域平均距离的统计分布剔除离群点，保留内点原始顺序。");
        s.params = {
            makeIntParam(QStringLiteral("meanK"), QStringLiteral("邻域点数"), 20, 2, 1000, 1,
                         QString(), QStringLiteral("计算平均邻域距离使用的近邻点数量")),
            makeDoubleParam(QStringLiteral("stdDevMulThresh"), QStringLiteral("标准差倍数"), 1.0,
                            1e-6, noLimit, 0.1, QString(),
                            QStringLiteral("平均距离超过全局均值加该倍数标准差时判定为离群点")),
        };
        s.requiresTargetLayer = false;
        s.supportsPreviewTransform = false;
        specs.statisticalOutlier = s;
    }

    // filter.radius_outlier
    {
        AlgorithmSpec s;
        s.id = QStringLiteral("filter.radius_outlier");
        s.name = QStringLiteral("半径离群滤波");
        s.category = QStringLiteral("filter");
        s.description = QStringLiteral("保留指定半径内除自身外近邻数量不少于阈值的点。");
        s.params = {
            makeDoubleParam(QStringLiteral("radius"), QStringLiteral("搜索半径"), 0.1, 1e-6,
                            noLimit, 0.01, QStringLiteral("m"),
                            QStringLiteral("统计近邻数量所使用的搜索半径")),
            makeIntParam(QStringLiteral("minNeighbors"), QStringLiteral("最少近邻数"), 5, 1, 1000, 1,
                         QString(),
                         QStringLiteral("保留点所需的半径内其他近邻点数量下限")),
        };
        s.requiresTargetLayer = false;
        s.supportsPreviewTransform = false;
        specs.radiusOutlier = s;
    }

    // segmentation.ransac
    {
        AlgorithmSpec s;
        s.id = QStringLiteral("segmentation.ransac");
        s.name = QStringLiteral("RANSAC 模型分割");
        s.category = QStringLiteral("segmentation");
        s.description = QStringLiteral("使用 RANSAC 从点云中分割平面、球体或圆柱模型的内点。");
        s.params = {
            makeEnumParam(QStringLiteral("model"), QStringLiteral("几何模型"), 0,
                          {QStringLiteral("平面"), QStringLiteral("球体"), QStringLiteral("圆柱")},
                          QStringLiteral("选择需要分割的几何模型")),
            makeDoubleParam(QStringLiteral("distanceThreshold"), QStringLiteral("距离阈值"), 0.02,
                            1e-6, noLimit, 0.01, QStringLiteral("m"),
                            QStringLiteral("点到模型的距离小于该阈值时视为内点")),
            makeIntParam(QStringLiteral("maxIterations"), QStringLiteral("最大迭代次数"), 1000, 1,
                         1000000, 100, QString(), QStringLiteral("RANSAC 最大迭代次数")),
        };
        s.requiresTargetLayer = false;
        s.supportsPreviewTransform = false;
        specs.ransac = s;
    }

    // segmentation.euclidean_cluster
    {
        AlgorithmSpec s;
        s.id = QStringLiteral("segmentation.euclidean_cluster");
        s.name = QStringLiteral("欧式聚类");
        s.category = QStringLiteral("segmentation");
        s.description = QStringLiteral("按欧式距离连通性聚类，仅输出有效簇内的点并赋予实例标签。");
        s.params = {
            makeDoubleParam(QStringLiteral("clusterTolerance"), QStringLiteral("聚类容差"), 0.05,
                            1e-6, noLimit, 0.01, QStringLiteral("m"),
                            QStringLiteral("同一簇内相邻点的最大欧式距离")),
            makeIntParam(QStringLiteral("minClusterSize"), QStringLiteral("最小簇点数"), 10, 1,
                         noLimit, 1, QString(),
                         QStringLiteral("簇包含的最少点数，小于该值的簇会被忽略")),
            makeIntParam(QStringLiteral("maxClusterSize"), QStringLiteral("最大簇点数"), 1000000, 1,
                         noLimit, 1, QString(),
                         QStringLiteral("簇包含的最多点数，大于该值的簇会被忽略")),
        };
        s.requiresTargetLayer = false;
        s.supportsPreviewTransform = false;
        specs.euclideanCluster = s;
    }

    // segmentation.region_growing
    {
        AlgorithmSpec s;
        s.id = QStringLiteral("segmentation.region_growing");
        s.name = QStringLiteral("区域生长分割");
        s.category = QStringLiteral("segmentation");
        s.description = QStringLiteral("基于法线平滑度与曲率约束进行区域生长分割，输出带实例标签的有效簇。");
        s.params = {
            makeIntParam(QStringLiteral("neighborCount"), QStringLiteral("邻域点数"), 30, 3, 1000,
                         1, QString(),
                         QStringLiteral("区域生长与法线估计使用的近邻点数量")),
            makeDoubleParam(QStringLiteral("smoothnessThresholdDeg"),
                            QStringLiteral("平滑度阈值"), 3.0, 0.0, 180.0, 0.1,
                            QStringLiteral("°"),
                            QStringLiteral("相邻点法线夹角阈值（单位：度）")),
            makeDoubleParam(QStringLiteral("curvatureThreshold"), QStringLiteral("曲率阈值"), 1.0,
                            0.0, noLimit, 0.05, QString(),
                            QStringLiteral("区域生长允许的最大曲率阈值")),
            makeIntParam(QStringLiteral("minClusterSize"), QStringLiteral("最小簇点数"), 50, 1,
                         noLimit, 1, QString(),
                         QStringLiteral("簇包含的最少点数，小于该值的簇会被忽略")),
            makeIntParam(QStringLiteral("maxClusterSize"), QStringLiteral("最大簇点数"), 1000000, 1,
                         noLimit, 1, QString(),
                         QStringLiteral("簇包含的最多点数，大于该值的簇会被忽略")),
        };
        s.requiresTargetLayer = false;
        s.supportsPreviewTransform = false;
        specs.regionGrowing = s;
    }

    return specs;
}

} // namespace

const BuiltinSpecs& builtinSpecs()
{
    static const BuiltinSpecs specs = createSpecs();
    return specs;
}

} // namespace pcv::algo::detail

namespace pcv::algo {

void registerBuiltinAlgorithms(AlgorithmRegistry& registry)
{
    const detail::BuiltinSpecs& specs = detail::builtinSpecs();
    registry.registerAlgorithm(specs.normalsEstimate, detail::runNormalsEstimate);
    registry.registerAlgorithm(specs.voxelGrid, detail::runVoxelGrid);
    registry.registerAlgorithm(specs.passthrough, detail::runPassthrough);
    registry.registerAlgorithm(specs.statisticalOutlier, detail::runStatisticalOutlier);
    registry.registerAlgorithm(specs.radiusOutlier, detail::runRadiusOutlier);
    registry.registerAlgorithm(specs.ransac, detail::runRansac);
    registry.registerAlgorithm(specs.euclideanCluster, detail::runEuclideanCluster);
    registry.registerAlgorithm(specs.regionGrowing, detail::runRegionGrowing);
}

} // namespace pcv::algo
