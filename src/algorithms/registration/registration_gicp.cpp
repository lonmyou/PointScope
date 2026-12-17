#include "registration_internal.h"

#include <pcl/registration/gicp.h>

#include <QElapsedTimer>

#include <algorithm>
#include <cmath>

namespace pcv::algo::registration_detail {

namespace {

/** GeneralizedIterativeClosestPoint with a public iteration count accessor. */
class GicpRunner : public pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> {
public:
    int iterationCount() const { return this->nr_iterations_; }
};

AlgorithmSpec makeGicpSpec()
{
    AlgorithmSpec spec;
    spec.id = QStringLiteral("registration.gicp");
    spec.name = QStringLiteral("精配准（GICP）");
    spec.category = QStringLiteral("registration");
    spec.description = QStringLiteral(
        "使用广义 ICP（GeneralizedIterativeClosestPoint）在初始位姿基础上精细对齐源点云与目标点云，"
        "利用局部协方差构建概率配对模型。");
    spec.requiresTargetLayer = true;
    spec.supportsPreviewTransform = true;

    ParamSpec correspondenceRandomness;
    correspondenceRandomness.id = QStringLiteral("correspondenceRandomness");
    correspondenceRandomness.label = QStringLiteral("协方差近邻数");
    correspondenceRandomness.type = ParamType::Int;
    correspondenceRandomness.defaultValue = 20;
    correspondenceRandomness.minimum = 2;
    correspondenceRandomness.maximum = 1000;
    correspondenceRandomness.step = 1;
    correspondenceRandomness.unit = QStringLiteral("个");
    correspondenceRandomness.tooltip = QStringLiteral("估计每个点局部协方差时使用的最近邻数量");
    spec.params.append(correspondenceRandomness);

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
    maxIterations.tooltip = QStringLiteral("GICP 的最大迭代次数");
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

AlgorithmResult runGicp(const AlgorithmSpec& spec,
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

    const int correspondenceRandomness =
        intParam(spec, request.params, QStringLiteral("correspondenceRandomness"));
    const double maxCorrespondenceDistance =
        doubleParam(spec, request.params, QStringLiteral("maxCorrespondenceDistance"));
    const int maxIterations = intParam(spec, request.params, QStringLiteral("maxIterations"));
    const double transformationEpsilon =
        doubleParam(spec, request.params, QStringLiteral("transformationEpsilon"));
    const double euclideanFitnessEpsilon =
        doubleParam(spec, request.params, QStringLiteral("euclideanFitnessEpsilon"));

    if (correspondenceRandomness < 2 || !std::isfinite(maxCorrespondenceDistance) ||
        maxCorrespondenceDistance <= 0.0 || maxIterations < 1 ||
        !std::isfinite(transformationEpsilon) || transformationEpsilon < 0.0 ||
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

    reportProgress(progress, 0.15f, QStringLiteral("准备数据"));
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();

    Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
    if (request.hasInitialTransform) {
        if (!isFiniteMat4d(request.initialTransform))
            return AlgorithmResult::failure(QStringLiteral("初始变换包含无效数值"));
        const Mat4d relativeInitial = relativeFromWorld(clouds.shift, request.initialTransform);
        guess = eigenFloatFromMat4d(relativeInitial);
        if (!isFiniteMatrix4f(guess))
            return AlgorithmResult::failure(QStringLiteral("初始变换超出有效数值范围"));
    }

    const int minPoints = static_cast<int>(
        std::min(clouds.source->size(), clouds.target->size()));
    const int effectiveRandomness = std::max(2, std::min(correspondenceRandomness, minPoints));

    reportProgress(progress, 0.4f, QStringLiteral("配准中"));
    GicpRunner gicp;
    gicp.setInputSource(clouds.source);
    gicp.setInputTarget(clouds.target);
    gicp.setCorrespondenceRandomness(effectiveRandomness);
    gicp.setMaximumIterations(maxIterations);
    gicp.setMaxCorrespondenceDistance(maxCorrespondenceDistance);
    gicp.setTransformationEpsilon(transformationEpsilon);
    gicp.setEuclideanFitnessEpsilon(euclideanFitnessEpsilon);

    pcl::PointCloud<pcl::PointXYZ> aligned;
    gicp.align(aligned, guess);

    // PCL's single align() call cannot be interrupted; discard the result if canceled.
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();

    const Eigen::Matrix4f finalTransform = gicp.getFinalTransformation();
    if (!isFiniteMatrix4f(finalTransform))
        return AlgorithmResult::failure(QStringLiteral("配准失败：未能估计有效变换"));

    const Mat4d relativeTransform = mat4FromEigen(finalTransform);
    const Mat4d worldTransform = worldFromRelative(clouds.shift, relativeTransform);
    if (!isFiniteMat4d(worldTransform))
        return AlgorithmResult::failure(QStringLiteral("配准失败：未能估计有效变换"));

    const bool converged = gicp.hasConverged();
    const int iterations = gicp.iterationCount();
    reportProgress(progress, 0.8f, QStringLiteral("配准中"));

    return finalizeRegistration(QStringLiteral("精配准（GICP）"), QStringLiteral("GICP 精配准"),
                                QString(), input, target, clouds, worldTransform,
                                maxCorrespondenceDistance, iterations, converged,
                                timer.elapsed(), progress, cancel);
}

} // namespace

void registerGicpAlgorithm(AlgorithmRegistry& registry)
{
    AlgorithmSpec spec = makeGicpSpec();
    AlgorithmFactory factory =
        [spec](const AlgorithmRequest& request, const PointCloudData::Ptr& input,
               const PointCloudData::Ptr& target, const ProgressCallback& progress,
               const CancelCallback& cancel) {
            return runGicp(spec, request, input, target, progress, cancel);
        };
    registry.registerAlgorithm(spec, std::move(factory));
}

} // namespace pcv::algo::registration_detail
