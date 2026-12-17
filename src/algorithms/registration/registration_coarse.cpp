#include "registration_internal.h"

#include <pcl/features/fpfh.h>
#include <pcl/features/normal_3d.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/ia_ransac.h>
#include <pcl/search/kdtree.h>

#include <QElapsedTimer>

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace pcv::algo::registration_detail {

namespace {

AlgorithmSpec makeCoarseSpec()
{
    AlgorithmSpec spec;
    spec.id = QStringLiteral("registration.coarse");
    spec.name = QStringLiteral("粗配准（FPFH + SAC-IA）");
    spec.category = QStringLiteral("registration");
    spec.description = QStringLiteral(
        "对源点云与目标点云进行体素降采样并估计法线与 FPFH 特征，使用 SAC-IA 随机采样一致性"
        "估计源点云到目标点云的初始刚体变换。");
    spec.requiresTargetLayer = true;
    spec.supportsPreviewTransform = true;

    ParamSpec voxelLeaf;
    voxelLeaf.id = QStringLiteral("voxelLeafSize");
    voxelLeaf.label = QStringLiteral("体素叶大小");
    voxelLeaf.type = ParamType::Double;
    voxelLeaf.defaultValue = 0.05;
    voxelLeaf.minimum = 1e-6;
    voxelLeaf.step = 0.01;
    voxelLeaf.unit = QStringLiteral("m");
    voxelLeaf.tooltip = QStringLiteral("体素降采样的叶大小，越小保留细节越多但速度越慢");
    spec.params.append(voxelLeaf);

    ParamSpec normalRadius;
    normalRadius.id = QStringLiteral("normalRadius");
    normalRadius.label = QStringLiteral("法线搜索半径");
    normalRadius.type = ParamType::Double;
    normalRadius.defaultValue = 0.1;
    normalRadius.minimum = 1e-6;
    normalRadius.step = 0.01;
    normalRadius.unit = QStringLiteral("m");
    normalRadius.tooltip = QStringLiteral("估计法线时的邻域搜索半径");
    spec.params.append(normalRadius);

    ParamSpec featureRadius;
    featureRadius.id = QStringLiteral("featureRadius");
    featureRadius.label = QStringLiteral("FPFH 特征半径");
    featureRadius.type = ParamType::Double;
    featureRadius.defaultValue = 0.25;
    featureRadius.minimum = 1e-6;
    featureRadius.step = 0.01;
    featureRadius.unit = QStringLiteral("m");
    featureRadius.tooltip = QStringLiteral("计算 FPFH 特征描述子时的邻域搜索半径");
    spec.params.append(featureRadius);

    ParamSpec maxIterations;
    maxIterations.id = QStringLiteral("maxIterations");
    maxIterations.label = QStringLiteral("最大迭代次数");
    maxIterations.type = ParamType::Int;
    maxIterations.defaultValue = 1000;
    maxIterations.minimum = 1;
    maxIterations.maximum = 1000000;
    maxIterations.step = 1;
    maxIterations.unit = QStringLiteral("次");
    maxIterations.tooltip = QStringLiteral("SAC-IA 随机采样一致性的最大迭代（尝试）次数");
    spec.params.append(maxIterations);

    ParamSpec maxCorrespondenceDistance;
    maxCorrespondenceDistance.id = QStringLiteral("maxCorrespondenceDistance");
    maxCorrespondenceDistance.label = QStringLiteral("最大对应点距离");
    maxCorrespondenceDistance.type = ParamType::Double;
    maxCorrespondenceDistance.defaultValue = 0.1;
    maxCorrespondenceDistance.minimum = 1e-6;
    maxCorrespondenceDistance.step = 0.01;
    maxCorrespondenceDistance.unit = QStringLiteral("m");
    maxCorrespondenceDistance.tooltip =
        QStringLiteral("SAC-IA 评估误差时的截断距离，也用于全分辨率适应度评估的内点阈值");
    spec.params.append(maxCorrespondenceDistance);

    return spec;
}

void sanitizeNormal(pcl::Normal& n)
{
    if (!std::isfinite(n.normal_x) || !std::isfinite(n.normal_y) ||
        !std::isfinite(n.normal_z)) {
        n.normal_x = 0.0f;
        n.normal_y = 0.0f;
        n.normal_z = 1.0f;
        n.curvature = 0.0f;
        return;
    }
    const double len = std::sqrt(static_cast<double>(n.normal_x) * n.normal_x +
                                 static_cast<double>(n.normal_y) * n.normal_y +
                                 static_cast<double>(n.normal_z) * n.normal_z);
    if (!std::isfinite(len) || len < 1e-12) {
        n.normal_x = 0.0f;
        n.normal_y = 0.0f;
        n.normal_z = 1.0f;
        n.curvature = 0.0f;
        return;
    }
    n.normal_x = static_cast<float>(n.normal_x / len);
    n.normal_y = static_cast<float>(n.normal_y / len);
    n.normal_z = static_cast<float>(n.normal_z / len);
}

pcl::PointCloud<pcl::Normal>::Ptr estimateFeatureNormals(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, double radius)
{
    // Use the cloud centroid as the viewpoint so normal orientation is consistent
    // under rigid transforms (the default world-origin viewpoint is not rotation
    // invariant when the cloud is translated/rotated).
    double sx = 0.0, sy = 0.0, sz = 0.0;
    for (const auto& p : cloud->points) {
        sx += p.x;
        sy += p.y;
        sz += p.z;
    }
    const double invCount = cloud->empty() ? 0.0 : 1.0 / static_cast<double>(cloud->size());
    const float vpx = static_cast<float>(sx * invCount);
    const float vpy = static_cast<float>(sy * invCount);
    const float vpz = static_cast<float>(sz * invCount);

    auto normals = std::make_shared<pcl::PointCloud<pcl::Normal>>();
    {
        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
        estimator.setInputCloud(cloud);
        auto tree = std::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
        estimator.setSearchMethod(tree);
        estimator.setRadiusSearch(radius);
        estimator.setViewPoint(vpx, vpy, vpz);
        estimator.compute(*normals);
    }

    bool invalid = normals->size() != cloud->size();
    if (!invalid) {
        for (const auto& n : normals->points) {
            const double len2 = static_cast<double>(n.normal_x) * n.normal_x +
                                static_cast<double>(n.normal_y) * n.normal_y +
                                static_cast<double>(n.normal_z) * n.normal_z;
            if (!std::isfinite(n.normal_x) || !std::isfinite(n.normal_y) ||
                !std::isfinite(n.normal_z) || !std::isfinite(len2) || len2 < 1e-20) {
                invalid = true;
                break;
            }
        }
    }

    if (invalid) {
        // Fallback for sparse clouds where the search radius contains too few neighbours.
        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
        estimator.setInputCloud(cloud);
        auto tree = std::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
        estimator.setSearchMethod(tree);
        estimator.setViewPoint(vpx, vpy, vpz);
        const int count = static_cast<int>(cloud->size());
        int k = std::min(20, std::max(3, count - 1));
        k = std::min(k, count);
        estimator.setKSearch(std::max(k, 1));
        normals->clear();
        estimator.compute(*normals);
    }

    if (normals->size() != cloud->size())
        normals->resize(cloud->size());
    for (auto& n : normals->points)
        sanitizeNormal(n);
    normals->width = static_cast<std::uint32_t>(normals->points.size());
    normals->height = 1;
    normals->is_dense = true;
    return normals;
}

pcl::PointCloud<pcl::FPFHSignature33>::Ptr computeFpfh(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    const pcl::PointCloud<pcl::Normal>::Ptr& normals, double featureRadius)
{
    auto features = std::make_shared<pcl::PointCloud<pcl::FPFHSignature33>>();
    pcl::FPFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::FPFHSignature33> estimator;
    estimator.setInputCloud(cloud);
    estimator.setInputNormals(normals);
    auto tree = std::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
    estimator.setSearchMethod(tree);
    estimator.setRadiusSearch(featureRadius);
    estimator.compute(*features);

    if (features->size() != cloud->size())
        features->resize(cloud->size());
    for (auto& f : features->points) {
        for (int i = 0; i < 33; ++i) {
            if (!std::isfinite(f.histogram[i]))
                f.histogram[i] = 0.0f;
        }
    }
    features->width = static_cast<std::uint32_t>(features->points.size());
    features->height = 1;
    features->is_dense = true;
    return features;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr voxelDownsample(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, float leafSize)
{
    auto out = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::VoxelGrid<pcl::PointXYZ> grid;
    grid.setInputCloud(cloud);
    grid.setLeafSize(leafSize, leafSize, leafSize);
    grid.filter(*out);
    out->width = static_cast<std::uint32_t>(out->points.size());
    out->height = 1;
    out->is_dense = true;
    return out;
}

AlgorithmResult runCoarse(const AlgorithmSpec& spec,
                          const AlgorithmRequest& request,
                          const PointCloudData::Ptr& input,
                          const PointCloudData::Ptr& target,
                          const ProgressCallback& progress,
                          const CancelCallback& cancel)
{
    QElapsedTimer timer;
    timer.start();

    reportProgress(progress, 0.0f, QStringLiteral("准备数据"));
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();

    QString error;
    if (!validateInputs(request, input, target, &error))
        return AlgorithmResult::failure(error);

    const double voxelLeafSize = doubleParam(spec, request.params, QStringLiteral("voxelLeafSize"));
    const double normalRadius = doubleParam(spec, request.params, QStringLiteral("normalRadius"));
    const double featureRadius = doubleParam(spec, request.params, QStringLiteral("featureRadius"));
    const int maxIterations = intParam(spec, request.params, QStringLiteral("maxIterations"));
    const double maxCorrespondenceDistance =
        doubleParam(spec, request.params, QStringLiteral("maxCorrespondenceDistance"));

    if (!std::isfinite(voxelLeafSize) || voxelLeafSize <= 0.0 ||
        !std::isfinite(normalRadius) || normalRadius <= 0.0 ||
        !std::isfinite(featureRadius) || featureRadius <= 0.0 ||
        !std::isfinite(maxCorrespondenceDistance) || maxCorrespondenceDistance <= 0.0 ||
        maxIterations < 1) {
        return AlgorithmResult::failure(QStringLiteral("配准参数无效，请检查输入参数"));
    }
    if (voxelLeafSize > 1.0e30 || normalRadius > 1.0e30 || featureRadius > 1.0e30 ||
        maxCorrespondenceDistance > 1.0e30) {
        return AlgorithmResult::failure(QStringLiteral("配准参数超出允许范围"));
    }

    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();

    RelativeClouds clouds;
    if (!buildRelativeClouds(*input, *target, clouds, &error))
        return AlgorithmResult::failure(error);

    reportProgress(progress, 0.1f, QStringLiteral("准备数据"));
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();

    // --- Downsampling ---
    reportProgress(progress, 0.15f, QStringLiteral("降采样"));
    const float leaf = static_cast<float>(voxelLeafSize);
    auto downSource = voxelDownsample(clouds.source, leaf);
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();
    auto downTarget = voxelDownsample(clouds.target, leaf);
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();
    reportProgress(progress, 0.3f, QStringLiteral("降采样"));

    if (downSource->size() < 3 || downTarget->size() < 3)
        return AlgorithmResult::failure(QStringLiteral("点数不足以计算特征"));

    // --- Normals + FPFH features ---
    reportProgress(progress, 0.32f, QStringLiteral("计算特征"));
    auto sourceNormals = estimateFeatureNormals(downSource, normalRadius);
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();
    auto targetNormals = estimateFeatureNormals(downTarget, normalRadius);
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();
    reportProgress(progress, 0.42f, QStringLiteral("计算特征"));

    auto sourceFeatures = computeFpfh(downSource, sourceNormals, featureRadius);
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();
    auto targetFeatures = computeFpfh(downTarget, targetNormals, featureRadius);
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();
    reportProgress(progress, 0.55f, QStringLiteral("计算特征"));

    // --- SAC-IA alignment ---
    reportProgress(progress, 0.58f, QStringLiteral("配准中"));
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();

    pcl::SampleConsensusInitialAlignment<pcl::PointXYZ, pcl::PointXYZ,
                                         pcl::FPFHSignature33>
        sac;
    sac.setInputSource(downSource);
    sac.setInputTarget(downTarget);
    sac.setSourceFeatures(sourceFeatures);
    sac.setTargetFeatures(targetFeatures);
    sac.setMaximumIterations(maxIterations);
    sac.setMaxCorrespondenceDistance(maxCorrespondenceDistance);
    sac.setNumberOfSamples(3);
    sac.setMinSampleDistance(0.0f);

    // PCL's SAC-IA samples correspondences using std::rand(); fix the seed for
    // deterministic results across repeated runs.
    std::srand(12345u);

    pcl::PointCloud<pcl::PointXYZ> aligned;
    sac.align(aligned, Eigen::Matrix4f::Identity());

    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();

    const Eigen::Matrix4f finalTransform = sac.getFinalTransformation();
    if (!isFiniteMatrix4f(finalTransform))
        return AlgorithmResult::failure(QStringLiteral("配准失败：未能估计有效变换"));

    const Mat4d relativeTransform = mat4FromEigen(finalTransform);
    const Mat4d worldTransform = worldFromRelative(clouds.shift, relativeTransform);
    if (!isFiniteMat4d(worldTransform))
        return AlgorithmResult::failure(QStringLiteral("配准失败：未能估计有效变换"));

    const bool converged = sac.hasConverged();
    reportProgress(progress, 0.8f, QStringLiteral("配准中"));

    return finalizeRegistration(QStringLiteral("粗配准（FPFH + SAC-IA）"),
                                QStringLiteral("粗配准"),
                                QStringLiteral("（SAC-IA 最大尝试次数）"), input, target,
                                clouds, worldTransform, maxCorrespondenceDistance,
                                maxIterations, converged, timer.elapsed(), progress, cancel);
}

} // namespace

void registerCoarseAlgorithm(AlgorithmRegistry& registry)
{
    AlgorithmSpec spec = makeCoarseSpec();
    AlgorithmFactory factory =
        [spec](const AlgorithmRequest& request, const PointCloudData::Ptr& input,
               const PointCloudData::Ptr& target, const ProgressCallback& progress,
               const CancelCallback& cancel) {
            return runCoarse(spec, request, input, target, progress, cancel);
        };
    registry.registerAlgorithm(spec, std::move(factory));
}

} // namespace pcv::algo::registration_detail
