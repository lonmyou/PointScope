#include "registration_internal.h"

#include <pcl/features/normal_3d.h>
#include <pcl/registration/icp.h>
#include <pcl/search/kdtree.h>

#include <QElapsedTimer>

#include <algorithm>
#include <cmath>

namespace pcv::algo::registration_detail {

namespace {

/** IterativeClosestPointWithNormals with a public iteration count accessor. */
class IcpRunner
    : public pcl::IterativeClosestPointWithNormals<pcl::PointNormal, pcl::PointNormal, float> {
public:
    int iterationCount() const { return this->nr_iterations_; }
};

AlgorithmSpec makeIcpSpec()
{
    AlgorithmSpec spec;
    spec.id = QStringLiteral("registration.icp");
    spec.name = QStringLiteral("精配准（ICP）");
    spec.category = QStringLiteral("registration");
    spec.description = QStringLiteral(
        "使用点到面 ICP（IterativeClosestPointWithNormals）在初始位姿基础上精细对齐源点云与目标点云。"
        "源点云或目标点云缺少法线时会自动估计法线。");
    spec.requiresTargetLayer = true;
    spec.supportsPreviewTransform = true;

    ParamSpec maxCorrespondenceDistance;
    maxCorrespondenceDistance.id = QStringLiteral("maxCorrespondenceDistance");
    maxCorrespondenceDistance.label = QStringLiteral("最大对应点距离");
    maxCorrespondenceDistance.type = ParamType::Double;
    maxCorrespondenceDistance.defaultValue = 0.1;
    maxCorrespondenceDistance.minimum = 1e-6;
    maxCorrespondenceDistance.step = 0.01;
    maxCorrespondenceDistance.unit = QStringLiteral("m");
    maxCorrespondenceDistance.tooltip =
        QStringLiteral("对应点搜索的最大距离，也用于全分辨率适应度评估的内点阈值");
    spec.params.append(maxCorrespondenceDistance);

    ParamSpec maxIterations;
    maxIterations.id = QStringLiteral("maxIterations");
    maxIterations.label = QStringLiteral("最大迭代次数");
    maxIterations.type = ParamType::Int;
    maxIterations.defaultValue = 50;
    maxIterations.minimum = 1;
    maxIterations.maximum = 100000;
    maxIterations.step = 1;
    maxIterations.unit = QStringLiteral("次");
    maxIterations.tooltip = QStringLiteral("ICP 的最大迭代次数");
    spec.params.append(maxIterations);

    ParamSpec transformationEpsilon;
    transformationEpsilon.id = QStringLiteral("transformationEpsilon");
    transformationEpsilon.label = QStringLiteral("变换收敛阈值");
    transformationEpsilon.type = ParamType::Double;
    transformationEpsilon.defaultValue = 1e-8;
    transformationEpsilon.minimum = 0.0;
    transformationEpsilon.step = 1e-8;
    transformationEpsilon.unit = QString();
    transformationEpsilon.tooltip = QStringLiteral("相邻两次迭代变换变化量低于该阈值时认为收敛");
    spec.params.append(transformationEpsilon);

    ParamSpec euclideanFitnessEpsilon;
    euclideanFitnessEpsilon.id = QStringLiteral("euclideanFitnessEpsilon");
    euclideanFitnessEpsilon.label = QStringLiteral("欧氏适应度阈值");
    euclideanFitnessEpsilon.type = ParamType::Double;
    euclideanFitnessEpsilon.defaultValue = 1e-6;
    euclideanFitnessEpsilon.minimum = 0.0;
    euclideanFitnessEpsilon.step = 1e-6;
    euclideanFitnessEpsilon.unit = QString();
    euclideanFitnessEpsilon.tooltip = QStringLiteral("均方误差变化低于该阈值时认为收敛");
    spec.params.append(euclideanFitnessEpsilon);

    return spec;
}

void sanitizeNormal(float& nx, float& ny, float& nz)
{
    if (!std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz)) {
        nx = 0.0f;
        ny = 0.0f;
        nz = 1.0f;
        return;
    }
    const double len = std::sqrt(static_cast<double>(nx) * nx +
                                 static_cast<double>(ny) * ny +
                                 static_cast<double>(nz) * nz);
    if (!std::isfinite(len) || len < 1e-12) {
        nx = 0.0f;
        ny = 0.0f;
        nz = 1.0f;
        return;
    }
    nx = static_cast<float>(nx / len);
    ny = static_cast<float>(ny / len);
    nz = static_cast<float>(nz / len);
}

pcl::PointCloud<pcl::PointNormal>::Ptr buildPointNormalCloud(
    const PointCloudData& data, const pcl::PointCloud<pcl::PointXYZ>::Ptr& xyz,
    const CancelCallback& cancel, bool& canceled)
{
    canceled = false;
    auto out = std::make_shared<pcl::PointCloud<pcl::PointNormal>>();
    const size_t n = xyz->size();
    out->points.resize(n);

    const bool useExisting = data.hasNormals() && data.normals().size() == n;
    if (useExisting) {
        const auto& normals = data.normals();
        for (size_t i = 0; i < n; ++i) {
            pcl::PointNormal& p = out->points[i];
            p.x = xyz->points[i].x;
            p.y = xyz->points[i].y;
            p.z = xyz->points[i].z;
            p.data[3] = 1.0f;
            float nx = normals[i].x;
            float ny = normals[i].y;
            float nz = normals[i].z;
            sanitizeNormal(nx, ny, nz);
            p.normal_x = nx;
            p.normal_y = ny;
            p.normal_z = nz;
            p.curvature = 0.0f;
        }
    } else {
        auto normals = std::make_shared<pcl::PointCloud<pcl::Normal>>();
        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
        estimator.setInputCloud(xyz);
        auto tree = std::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
        estimator.setSearchMethod(tree);
        const int count = static_cast<int>(n);
        int k = std::min(20, std::max(3, count - 1));
        k = std::min(k, std::max(count, 1));
        estimator.setKSearch(std::max(k, 1));
        estimator.compute(*normals);
        if (isCancelRequested(cancel)) {
            canceled = true;
            return nullptr;
        }
        if (normals->size() != n)
            normals->resize(n);
        for (size_t i = 0; i < n; ++i) {
            pcl::PointNormal& p = out->points[i];
            p.x = xyz->points[i].x;
            p.y = xyz->points[i].y;
            p.z = xyz->points[i].z;
            p.data[3] = 1.0f;
            float nx = (i < normals->size()) ? normals->points[i].normal_x : 0.0f;
            float ny = (i < normals->size()) ? normals->points[i].normal_y : 0.0f;
            float nz = (i < normals->size()) ? normals->points[i].normal_z : 0.0f;
            sanitizeNormal(nx, ny, nz);
            p.normal_x = nx;
            p.normal_y = ny;
            p.normal_z = nz;
            p.curvature = 0.0f;
        }
    }

    out->width = static_cast<std::uint32_t>(n);
    out->height = 1;
    out->is_dense = true;
    return out;
}

AlgorithmResult runIcp(const AlgorithmSpec& spec,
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

    const double maxCorrespondenceDistance =
        doubleParam(spec, request.params, QStringLiteral("maxCorrespondenceDistance"));
    const int maxIterations = intParam(spec, request.params, QStringLiteral("maxIterations"));
    const double transformationEpsilon =
        doubleParam(spec, request.params, QStringLiteral("transformationEpsilon"));
    const double euclideanFitnessEpsilon =
        doubleParam(spec, request.params, QStringLiteral("euclideanFitnessEpsilon"));

    if (!std::isfinite(maxCorrespondenceDistance) || maxCorrespondenceDistance <= 0.0 ||
        maxIterations < 1 || !std::isfinite(transformationEpsilon) || transformationEpsilon < 0.0 ||
        !std::isfinite(euclideanFitnessEpsilon) || euclideanFitnessEpsilon < 0.0) {
        return AlgorithmResult::failure(QStringLiteral("配准参数无效，请检查输入参数"));
    }
    if (maxCorrespondenceDistance > 1.0e30)
        return AlgorithmResult::failure(QStringLiteral("配准参数超出允许范围"));

    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();

    RelativeClouds clouds;
    if (!buildRelativeClouds(*input, *target, clouds, &error))
        return AlgorithmResult::failure(error);

    reportProgress(progress, 0.1f, QStringLiteral("准备数据"));
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();

    // Convert world initial transform to relative shift coordinates:
    // T0_rel = T(-shift) * M_world * T(shift).
    Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
    if (request.hasInitialTransform) {
        if (!isFiniteMat4d(request.initialTransform))
            return AlgorithmResult::failure(QStringLiteral("初始变换包含无效数值"));
        const Mat4d relativeInitial = relativeFromWorld(clouds.shift, request.initialTransform);
        guess = eigenFloatFromMat4d(relativeInitial);
        if (!isFiniteMatrix4f(guess))
            return AlgorithmResult::failure(QStringLiteral("初始变换超出有效数值范围"));
    }

    reportProgress(progress, 0.15f, QStringLiteral("估计法线"));
    bool canceled = false;
    auto sourceNormals = buildPointNormalCloud(*input, clouds.source, cancel, canceled);
    if (canceled || isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();
    auto targetNormals = buildPointNormalCloud(*target, clouds.target, cancel, canceled);
    if (canceled || isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();
    reportProgress(progress, 0.4f, QStringLiteral("估计法线"));

    if (!sourceNormals || !targetNormals)
        return AlgorithmResult::failure(QStringLiteral("估计法线失败"));
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();

    reportProgress(progress, 0.45f, QStringLiteral("配准中"));
    IcpRunner icp;
    icp.setInputSource(sourceNormals);
    icp.setInputTarget(targetNormals);
    icp.setMaximumIterations(maxIterations);
    icp.setMaxCorrespondenceDistance(maxCorrespondenceDistance);
    icp.setTransformationEpsilon(transformationEpsilon);
    icp.setEuclideanFitnessEpsilon(euclideanFitnessEpsilon);

    pcl::PointCloud<pcl::PointNormal> aligned;
    icp.align(aligned, guess);

    // PCL's single align() call cannot be interrupted; discard the result if canceled.
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();

    const Eigen::Matrix4f finalTransform = icp.getFinalTransformation();
    if (!isFiniteMatrix4f(finalTransform))
        return AlgorithmResult::failure(QStringLiteral("配准失败：未能估计有效变换"));

    const Mat4d relativeTransform = mat4FromEigen(finalTransform);
    const Mat4d worldTransform = worldFromRelative(clouds.shift, relativeTransform);
    if (!isFiniteMat4d(worldTransform))
        return AlgorithmResult::failure(QStringLiteral("配准失败：未能估计有效变换"));

    const bool converged = icp.hasConverged();
    const int iterations = icp.iterationCount();
    reportProgress(progress, 0.8f, QStringLiteral("配准中"));

    return finalizeRegistration(QStringLiteral("精配准（ICP）"), QStringLiteral("ICP 精配准"),
                                QString(), input, target, clouds, worldTransform,
                                maxCorrespondenceDistance, iterations, converged,
                                timer.elapsed(), progress, cancel);
}

} // namespace

void registerIcpAlgorithm(AlgorithmRegistry& registry)
{
    AlgorithmSpec spec = makeIcpSpec();
    AlgorithmFactory factory =
        [spec](const AlgorithmRequest& request, const PointCloudData::Ptr& input,
               const PointCloudData::Ptr& target, const ProgressCallback& progress,
               const CancelCallback& cancel) {
            return runIcp(spec, request, input, target, progress, cancel);
        };
    registry.registerAlgorithm(spec, std::move(factory));
}

} // namespace pcv::algo::registration_detail
