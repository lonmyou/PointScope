#include "algorithm_common.h"

#include "pcv/algorithms/registry.h"
#include "pcv/core/point_cloud.h"

#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/features/normal_3d.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/region_growing.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <vector>

namespace pcv::algo::detail {

namespace {

using PclCloud = pcl::PointCloud<pcl::PointXYZ>;
using PclNormals = pcl::PointCloud<pcl::Normal>;

PclCloud::Ptr makeLocalCloud(const PointCloudData& data)
{
    PclCloud::Ptr cloud(new PclCloud);
    const size_t n = data.size();
    cloud->width = static_cast<uint32_t>(n);
    cloud->height = 1;
    cloud->is_dense = true;
    cloud->points.resize(n);
    const std::vector<Vec3f>& pts = data.points();
    for (size_t i = 0; i < n; ++i) {
        cloud->points[i].x = pts[i].x;
        cloud->points[i].y = pts[i].y;
        cloud->points[i].z = pts[i].z;
    }
    return cloud;
}

PclCloud::Ptr makeWorldCloud(const PointCloudData& data)
{
    PclCloud::Ptr cloud(new PclCloud);
    const size_t n = data.size();
    cloud->width = static_cast<uint32_t>(n);
    cloud->height = 1;
    cloud->is_dense = true;
    cloud->points.resize(n);
    const Vec3d origin = data.origin();
    const std::vector<Vec3f>& pts = data.points();
    for (size_t i = 0; i < n; ++i) {
        cloud->points[i].x = static_cast<float>(origin.x + static_cast<double>(pts[i].x));
        cloud->points[i].y = static_cast<float>(origin.y + static_cast<double>(pts[i].y));
        cloud->points[i].z = static_cast<float>(origin.z + static_cast<double>(pts[i].z));
    }
    return cloud;
}

void cloudViewPoint(const PclCloud& cloud, float& vx, float& vy, float& vz)
{
    if (cloud.points.empty()) {
        vx = 0.0f;
        vy = 0.0f;
        vz = 1.0f;
        return;
    }
    double minX = std::numeric_limits<double>::max();
    double minY = std::numeric_limits<double>::max();
    double minZ = std::numeric_limits<double>::max();
    double maxX = std::numeric_limits<double>::lowest();
    double maxY = std::numeric_limits<double>::lowest();
    double maxZ = std::numeric_limits<double>::lowest();
    for (const auto& p : cloud.points) {
        minX = std::min(minX, static_cast<double>(p.x));
        minY = std::min(minY, static_cast<double>(p.y));
        minZ = std::min(minZ, static_cast<double>(p.z));
        maxX = std::max(maxX, static_cast<double>(p.x));
        maxY = std::max(maxY, static_cast<double>(p.y));
        maxZ = std::max(maxZ, static_cast<double>(p.z));
    }
    const double dx = maxX - minX;
    const double dy = maxY - minY;
    const double dz = maxZ - minZ;
    const double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
    vx = static_cast<float>((minX + maxX) * 0.5);
    vy = static_cast<float>((minY + maxY) * 0.5);
    vz = static_cast<float>(maxZ + std::max(diag, 1.0) + 1.0);
}

AlgorithmResult buildClusterResult(const PointCloudData& input,
                                   const std::vector<pcl::PointIndices>& rawClusters,
                                   const QString& suggestedName, const QStringList& summaryLines,
                                   int minClusterSize, int maxClusterSize,
                                   const ProgressCallback& progress)
{
    std::vector<std::vector<int>> validClusters;
    const size_t inputSize = input.size();
    for (const pcl::PointIndices& raw : rawClusters) {
        std::vector<int> indices;
        indices.reserve(raw.indices.size());
        for (int index : raw.indices) {
            if (index >= 0 && static_cast<size_t>(index) < inputSize)
                indices.push_back(index);
        }
        std::sort(indices.begin(), indices.end());
        indices.erase(std::unique(indices.begin(), indices.end()), indices.end());
        if (indices.empty())
            continue;
        const int size = static_cast<int>(indices.size());
        if (size < minClusterSize || size > maxClusterSize)
            continue;
        validClusters.push_back(std::move(indices));
    }

    const int clusterCount = static_cast<int>(validClusters.size());
    reportProgress(progress, 0.92f, QStringLiteral("整理结果"));

    if (clusterCount == 0) {
        QString error;
        PointCloudData::Ptr empty = buildEmptyCloud(input, &error);
        if (!empty)
            return AlgorithmResult::failure(QStringLiteral("生成分割结果失败：%1").arg(error));
        AlgorithmOutput output;
        output.data = empty;
        output.suggestedName = suggestedName;
        output.kind = LayerKind::Segmented;
        output.warnings << QStringLiteral("未发现有效点簇");
        output.metrics.insert(QStringLiteral("clusterCount"), QString::number(0));
        output.metrics.insert(QStringLiteral("pointCount"), QString::number(0));
        QStringList lines = summaryLines;
        lines << QStringLiteral("有效簇数量：0");
        lines << QStringLiteral("输出点数：0");
        output.summary = lines.join(QLatin1Char('\n'));
        reportProgress(progress, 1.0f, QStringLiteral("完成"));
        return AlgorithmResult::ok(output);
    }

    std::vector<int> combined;
    combined.reserve(inputSize);
    LabelOverride override;
    override.name = QStringLiteral("cluster");
    override.values.reserve(inputSize);
    for (int clusterId = 0; clusterId < clusterCount; ++clusterId) {
        const std::vector<int>& indices = validClusters[static_cast<size_t>(clusterId)];
        combined.insert(combined.end(), indices.begin(), indices.end());
        override.values.insert(override.values.end(), indices.size(),
                               static_cast<qint32>(clusterId));
        override.names.insert(static_cast<qint32>(clusterId),
                              QStringLiteral("实例 %1").arg(clusterId + 1));
    }

    QString buildError;
    PointCloudData::Ptr outputData = buildSubsetCloud(input, combined, {override}, &buildError);
    if (!outputData)
        return AlgorithmResult::failure(QStringLiteral("生成分割结果失败：%1").arg(buildError));

    AlgorithmOutput output;
    output.data = outputData;
    output.suggestedName = suggestedName;
    output.kind = LayerKind::Segmented;
    output.metrics.insert(QStringLiteral("clusterCount"), QString::number(clusterCount));
    output.metrics.insert(QStringLiteral("pointCount"), QString::number(outputData->size()));
    QStringList lines = summaryLines;
    lines << QStringLiteral("有效簇数量：%1").arg(clusterCount);
    lines << QStringLiteral("输出点数：%1").arg(outputData->size());
    const size_t noise = inputSize > outputData->size() ? inputSize - outputData->size() : 0;
    lines << QStringLiteral("排除点数：%1").arg(noise);
    output.summary = lines.join(QLatin1Char('\n'));
    reportProgress(progress, 1.0f, QStringLiteral("完成"));
    return AlgorithmResult::ok(output);
}

} // namespace

AlgorithmResult runRansac(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                          const PointCloudData::Ptr& target, const ProgressCallback& progress,
                          const CancelCallback& cancel)
{
    Q_UNUSED(target);
    const AlgorithmSpec& spec = builtinSpecs().ransac;
    reportProgress(progress, 0.0f, QStringLiteral("准备数据"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    if (!input)
        return AlgorithmResult::failure(QStringLiteral("输入点云为空或不存在"));
    if (input->empty())
        return AlgorithmResult::failure(QStringLiteral("点云为空，无法执行 RANSAC 分割"));
    if (input->size() < 3)
        return AlgorithmResult::failure(QStringLiteral("点数不足：至少需要 3 个点才能执行 RANSAC 分割"));

    const int model = intParam(spec, request.params, QStringLiteral("model"));
    const double distanceThreshold =
        doubleParam(spec, request.params, QStringLiteral("distanceThreshold"));
    const int maxIterations = intParam(spec, request.params, QStringLiteral("maxIterations"));
    if (model < 0 || model > 2)
        return AlgorithmResult::failure(QStringLiteral("几何模型参数无效"));

    // RANSAC runs in world coordinates so reported model coefficients are meaningful in world space.
    PclCloud::Ptr cloud = makeWorldCloud(*input);

    reportProgress(progress, 0.2f, QStringLiteral("RANSAC 分割"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();

    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);

    if (model == 0) {
        // PCL 1.12's plane sample validation divides coordinates component-wise; on
        // axis-aligned grids collinear samples whose differences contain zero components
        // produce 0/0 NaNs, bypass the collinearity check and yield an all-zero "model"
        // that matches every point. Running RANSAC on a deterministically rotated copy
        // avoids the degenerate zero differences; distances/inliers are invariant under the
        // rigid transform and the plane coefficients are rotated back to world space.
        Eigen::Matrix3f rotation =
            (Eigen::AngleAxisf(0.7f, Eigen::Vector3f::UnitZ())
             * Eigen::AngleAxisf(0.3f, Eigen::Vector3f::UnitY())
             * Eigen::AngleAxisf(0.5f, Eigen::Vector3f::UnitX()))
                .toRotationMatrix();
        PclCloud::Ptr rotated(new PclCloud);
        rotated->width = cloud->width;
        rotated->height = 1;
        rotated->is_dense = true;
        rotated->points.resize(cloud->points.size());
        for (size_t i = 0; i < cloud->points.size(); ++i) {
            const Eigen::Vector3f p = rotation * Eigen::Vector3f(cloud->points[i].x,
                                                                 cloud->points[i].y,
                                                                 cloud->points[i].z);
            rotated->points[i].x = p.x();
            rotated->points[i].y = p.y();
            rotated->points[i].z = p.z();
        }

        pcl::SACSegmentation<pcl::PointXYZ> segmentation;
        segmentation.setOptimizeCoefficients(true);
        segmentation.setModelType(pcl::SACMODEL_PLANE);
        segmentation.setMethodType(pcl::SAC_RANSAC);
        segmentation.setDistanceThreshold(distanceThreshold);
        segmentation.setMaxIterations(maxIterations);
        segmentation.setInputCloud(rotated);
        segmentation.segment(*inliers, *coefficients);

        if (coefficients && coefficients->values.size() >= 4) {
            Eigen::Vector3f normal =
                rotation.transpose()
                * Eigen::Vector3f(coefficients->values[0], coefficients->values[1],
                                  coefficients->values[2]);
            const float length = normal.norm();
            if (length > 1e-12f)
                normal /= length;
            coefficients->values[0] = normal.x();
            coefficients->values[1] = normal.y();
            coefficients->values[2] = normal.z();
        }
    } else if (model == 1) {
        pcl::SACSegmentation<pcl::PointXYZ> segmentation;
        segmentation.setOptimizeCoefficients(true);
        segmentation.setModelType(pcl::SACMODEL_SPHERE);
        segmentation.setMethodType(pcl::SAC_RANSAC);
        segmentation.setDistanceThreshold(distanceThreshold);
        segmentation.setMaxIterations(maxIterations);
        segmentation.setInputCloud(cloud);
        segmentation.segment(*inliers, *coefficients);
    } else {
        const size_t n = cloud->points.size();
        const int k = static_cast<int>(std::max<size_t>(3, std::min<size_t>(20, n)));
        PclNormals::Ptr normals(new PclNormals);
        normals->width = static_cast<uint32_t>(n);
        normals->height = 1;
        normals->is_dense = true;
        normals->points.resize(n);

        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(cloud);
        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
        estimator.setInputCloud(cloud);
        estimator.setSearchMethod(tree);
        estimator.setKSearch(k);
        float vx = 0.0f;
        float vy = 0.0f;
        float vz = 1.0f;
        cloudViewPoint(*cloud, vx, vy, vz);
        estimator.setViewPoint(vx, vy, vz);
        estimator.compute(*normals);

        for (size_t i = 0; i < n; ++i) {
            float nx = normals->points[i].normal[0];
            float ny = normals->points[i].normal[1];
            float nz = normals->points[i].normal[2];
            const double len = std::sqrt(static_cast<double>(nx) * nx +
                                         static_cast<double>(ny) * ny +
                                         static_cast<double>(nz) * nz);
            if (!std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz) || len <= 1e-8) {
                nx = 0.0f;
                ny = 0.0f;
                nz = 1.0f;
            } else {
                nx = static_cast<float>(nx / len);
                ny = static_cast<float>(ny / len);
                nz = static_cast<float>(nz / len);
            }
            normals->points[i].normal[0] = nx;
            normals->points[i].normal[1] = ny;
            normals->points[i].normal[2] = nz;
            normals->points[i].curvature = 0.0f;
        }

        pcl::SACSegmentationFromNormals<pcl::PointXYZ, pcl::Normal> segmentation;
        segmentation.setOptimizeCoefficients(true);
        segmentation.setModelType(pcl::SACMODEL_CYLINDER);
        segmentation.setMethodType(pcl::SAC_RANSAC);
        segmentation.setDistanceThreshold(distanceThreshold);
        segmentation.setMaxIterations(maxIterations);
        segmentation.setInputCloud(cloud);
        segmentation.setInputNormals(normals);
        segmentation.segment(*inliers, *coefficients);
    }

    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    reportProgress(progress, 0.85f, QStringLiteral("生成结果"));

    std::vector<int> selected;
    if (inliers) {
        selected.reserve(inliers->indices.size());
        for (int index : inliers->indices) {
            if (index >= 0 && static_cast<size_t>(index) < input->size())
                selected.push_back(index);
        }
    }
    std::sort(selected.begin(), selected.end());
    selected.erase(std::unique(selected.begin(), selected.end()), selected.end());

    const std::vector<float> coeffValues =
        coefficients ? coefficients->values : std::vector<float>();
    const size_t requiredCoeffs = model == 0 ? 4 : (model == 1 ? 4 : 7);
    const QStringList modelNames{QStringLiteral("平面"), QStringLiteral("球体"), QStringLiteral("圆柱")};

    if (selected.empty() || coeffValues.size() < requiredCoeffs) {
        QString error;
        PointCloudData::Ptr empty = buildEmptyCloud(*input, &error);
        if (!empty)
            return AlgorithmResult::failure(QStringLiteral("生成 RANSAC 分割结果失败：%1").arg(error));
        AlgorithmOutput output;
        output.data = empty;
        output.suggestedName = QStringLiteral("RANSAC 分割");
        output.kind = LayerKind::Segmented;
        output.warnings << QStringLiteral("未找到符合条件的模型内点");
        output.metrics.insert(QStringLiteral("inlierCount"), QString::number(0));
        output.metrics.insert(QStringLiteral("pointCount"), QString::number(0));
        QStringList summary;
        summary << QStringLiteral("RANSAC 模型分割完成");
        summary << QStringLiteral("模型：%1").arg(modelNames[model]);
        summary << QStringLiteral("输入点数：%1").arg(input->size());
        summary << QStringLiteral("内点数：0");
        output.summary = summary.join(QLatin1Char('\n'));
        reportProgress(progress, 1.0f, QStringLiteral("完成"));
        return AlgorithmResult::ok(output);
    }

    QString detail;
    if (model == 0) {
        detail = QStringLiteral("模型系数: a=%1 b=%2 c=%3 d=%4")
                     .arg(fixed6(coeffValues[0]), fixed6(coeffValues[1]),
                          fixed6(coeffValues[2]), fixed6(coeffValues[3]));
    } else if (model == 1) {
        detail = QStringLiteral("模型系数: cx=%1 cy=%2 cz=%3 r=%4")
                     .arg(fixed6(coeffValues[0]), fixed6(coeffValues[1]),
                          fixed6(coeffValues[2]), fixed6(coeffValues[3]));
    } else {
        detail = QStringLiteral("模型系数: px=%1 py=%2 pz=%3 ax=%4 ay=%5 az=%6 r=%7")
                     .arg(fixed6(coeffValues[0]), fixed6(coeffValues[1]),
                          fixed6(coeffValues[2]), fixed6(coeffValues[3]),
                          fixed6(coeffValues[4]), fixed6(coeffValues[5]),
                          fixed6(coeffValues[6]));
    }

    QString buildError;
    PointCloudData::Ptr outputData = buildSubsetCloud(*input, selected, &buildError);
    if (!outputData)
        return AlgorithmResult::failure(QStringLiteral("生成 RANSAC 分割结果失败：%1").arg(buildError));

    AlgorithmOutput output;
    output.data = outputData;
    output.suggestedName = QStringLiteral("RANSAC 分割");
    output.kind = LayerKind::Segmented;
    output.details << detail;
    output.metrics.insert(QStringLiteral("inlierCount"), QString::number(outputData->size()));
    output.metrics.insert(QStringLiteral("pointCount"), QString::number(outputData->size()));
    const double ratio =
        input->empty() ? 0.0
                       : static_cast<double>(outputData->size()) / static_cast<double>(input->size());
    output.summary = QStringLiteral("RANSAC 模型分割完成\n模型：%1\n输入点数：%2\n内点数：%3（%4%）\n距离阈值：%5 m\n最大迭代次数：%6\n%7")
                         .arg(modelNames[model], QString::number(input->size()),
                              QString::number(outputData->size()),
                              QString::number(ratio * 100.0, 'f', 2), fixed6(distanceThreshold),
                              QString::number(maxIterations), detail);

    reportProgress(progress, 1.0f, QStringLiteral("完成"));
    return AlgorithmResult::ok(output);
}

AlgorithmResult runEuclideanCluster(const AlgorithmRequest& request,
                                    const PointCloudData::Ptr& input,
                                    const PointCloudData::Ptr& target,
                                    const ProgressCallback& progress, const CancelCallback& cancel)
{
    Q_UNUSED(target);
    const AlgorithmSpec& spec = builtinSpecs().euclideanCluster;
    reportProgress(progress, 0.0f, QStringLiteral("准备数据"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    if (!input)
        return AlgorithmResult::failure(QStringLiteral("输入点云为空或不存在"));
    if (input->empty())
        return AlgorithmResult::failure(QStringLiteral("点云为空，无法执行欧式聚类"));

    const double tolerance = doubleParam(spec, request.params, QStringLiteral("clusterTolerance"));
    const int minClusterSize = intParam(spec, request.params, QStringLiteral("minClusterSize"));
    const int maxClusterSize = intParam(spec, request.params, QStringLiteral("maxClusterSize"));
    if (minClusterSize > maxClusterSize)
        return AlgorithmResult::failure(QStringLiteral("最小簇点数不能大于最大簇点数"));

    reportProgress(progress, 0.3f, QStringLiteral("聚类中"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();

    PclCloud::Ptr cloud = makeLocalCloud(*input);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud);
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> extraction;
    extraction.setInputCloud(cloud);
    extraction.setSearchMethod(tree);
    extraction.setClusterTolerance(tolerance);
    extraction.setMinClusterSize(static_cast<pcl::uindex_t>(minClusterSize));
    extraction.setMaxClusterSize(static_cast<pcl::uindex_t>(maxClusterSize));
    std::vector<pcl::PointIndices> clusters;
    extraction.extract(clusters);

    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();

    QStringList lines;
    lines << QStringLiteral("欧式聚类完成");
    lines << QStringLiteral("输入点数：%1").arg(input->size());
    lines << QStringLiteral("聚类容差：%1 m").arg(fixed6(tolerance));
    lines << QStringLiteral("簇大小范围：[%1, %2]").arg(minClusterSize).arg(maxClusterSize);
    return buildClusterResult(*input, clusters, QStringLiteral("欧式聚类"), lines, minClusterSize,
                              maxClusterSize, progress);
}

AlgorithmResult runRegionGrowing(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                                 const PointCloudData::Ptr& target,
                                 const ProgressCallback& progress, const CancelCallback& cancel)
{
    Q_UNUSED(target);
    const AlgorithmSpec& spec = builtinSpecs().regionGrowing;
    reportProgress(progress, 0.0f, QStringLiteral("准备数据"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    if (!input)
        return AlgorithmResult::failure(QStringLiteral("输入点云为空或不存在"));
    if (input->empty())
        return AlgorithmResult::failure(QStringLiteral("点云为空，无法执行区域生长分割"));
    if (input->size() < 3)
        return AlgorithmResult::failure(QStringLiteral("点数不足：至少需要 3 个点才能执行区域生长分割"));

    const int neighborCount = intParam(spec, request.params, QStringLiteral("neighborCount"));
    const double smoothnessDeg =
        doubleParam(spec, request.params, QStringLiteral("smoothnessThresholdDeg"));
    const double curvatureThreshold =
        doubleParam(spec, request.params, QStringLiteral("curvatureThreshold"));
    const int minClusterSize = intParam(spec, request.params, QStringLiteral("minClusterSize"));
    const int maxClusterSize = intParam(spec, request.params, QStringLiteral("maxClusterSize"));
    if (minClusterSize > maxClusterSize)
        return AlgorithmResult::failure(QStringLiteral("最小簇点数不能大于最大簇点数"));

    const size_t n = input->size();
    const int effectiveNeighbors =
        static_cast<int>(std::max<size_t>(3, std::min<size_t>(static_cast<size_t>(neighborCount), n)));

    std::vector<Vec3f> normalsVec;
    if (input->hasNormals() && input->normals().size() == n) {
        normalsVec = input->normals();
    } else {
        reportProgress(progress, 0.15f, QStringLiteral("估计法线"));
        if (isCanceled(cancel))
            return AlgorithmResult::canceledResult();
        QString error;
        if (!estimateNormalsInternal(*input, 1, 0.0, effectiveNeighbors, normalsVec, &error))
            return AlgorithmResult::failure(error);
        if (isCanceled(cancel))
            return AlgorithmResult::canceledResult();
    }

    reportProgress(progress, 0.45f, QStringLiteral("区域生长分割"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();

    PclCloud::Ptr cloud = makeLocalCloud(*input);
    PclNormals::Ptr normals(new PclNormals);
    normals->width = static_cast<uint32_t>(n);
    normals->height = 1;
    normals->is_dense = true;
    normals->points.resize(n);
    for (size_t i = 0; i < n; ++i) {
        float nx = i < normalsVec.size() ? normalsVec[i].x : 0.0f;
        float ny = i < normalsVec.size() ? normalsVec[i].y : 0.0f;
        float nz = i < normalsVec.size() ? normalsVec[i].z : 1.0f;
        const double len = std::sqrt(static_cast<double>(nx) * nx +
                                     static_cast<double>(ny) * ny +
                                     static_cast<double>(nz) * nz);
        if (!std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz) || len <= 1e-8) {
            nx = 0.0f;
            ny = 0.0f;
            nz = 1.0f;
        } else {
            nx = static_cast<float>(nx / len);
            ny = static_cast<float>(ny / len);
            nz = static_cast<float>(nz / len);
        }
        normals->points[i].normal[0] = nx;
        normals->points[i].normal[1] = ny;
        normals->points[i].normal[2] = nz;
        normals->points[i].curvature = 0.0f;
    }

    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud);
    pcl::RegionGrowing<pcl::PointXYZ, pcl::Normal> regionGrowing;
    regionGrowing.setInputCloud(cloud);
    regionGrowing.setInputNormals(normals);
    regionGrowing.setSearchMethod(tree);
    regionGrowing.setMinClusterSize(static_cast<pcl::uindex_t>(minClusterSize));
    regionGrowing.setMaxClusterSize(static_cast<pcl::uindex_t>(maxClusterSize));
    regionGrowing.setNumberOfNeighbours(static_cast<unsigned int>(effectiveNeighbors));
    constexpr double kPi = 3.14159265358979323846;
    regionGrowing.setSmoothnessThreshold(
        static_cast<float>(smoothnessDeg * kPi / 180.0));
    regionGrowing.setCurvatureThreshold(static_cast<float>(curvatureThreshold));
    std::vector<pcl::PointIndices> clusters;
    regionGrowing.extract(clusters);

    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();

    QStringList lines;
    lines << QStringLiteral("区域生长分割完成");
    lines << QStringLiteral("输入点数：%1").arg(input->size());
    lines << QStringLiteral("邻域点数：%1").arg(effectiveNeighbors);
    lines << QStringLiteral("平滑度阈值：%1°").arg(QString::number(smoothnessDeg, 'f', 2));
    lines << QStringLiteral("曲率阈值：%1").arg(fixed6(curvatureThreshold));
    lines << QStringLiteral("簇大小范围：[%1, %2]").arg(minClusterSize).arg(maxClusterSize);
    return buildClusterResult(*input, clusters, QStringLiteral("区域生长分割"), lines, minClusterSize,
                              maxClusterSize, progress);
}

} // namespace pcv::algo::detail
