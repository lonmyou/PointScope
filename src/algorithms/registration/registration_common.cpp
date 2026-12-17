#include "registration_internal.h"

#include <pcl/kdtree/kdtree_flann.h>

#include <algorithm>
#include <cmath>

namespace pcv::algo::registration_detail {

namespace {

constexpr double kFloatLimit = 3.0e38;

QString formatFixed(double value)
{
    if (std::abs(value) < 0.5e-6)
        value = 0.0;
    return QString::number(value, 'f', 6);
}

bool hasNonFiniteLocalPoints(const PointCloudData& cloud)
{
    const auto& pts = cloud.points();
    for (const Vec3f& p : pts) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            return true;
    }
    return false;
}

bool buildForShift(const PointCloudData& input,
                   const PointCloudData& target,
                   const Vec3d& shift,
                   RelativeClouds& out)
{
    const Vec3d inputOrigin = input.origin();
    const Vec3d targetOrigin = target.origin();
    const Vec3d inputDelta{inputOrigin.x - shift.x, inputOrigin.y - shift.y,
                           inputOrigin.z - shift.z};
    const Vec3d targetDelta{targetOrigin.x - shift.x, targetOrigin.y - shift.y,
                            targetOrigin.z - shift.z};
    const bool inputLocal = (inputDelta.x == 0.0 && inputDelta.y == 0.0 && inputDelta.z == 0.0);
    const bool targetLocal = (targetDelta.x == 0.0 && targetDelta.y == 0.0 && targetDelta.z == 0.0);

    auto source = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    auto targetCloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    const auto& inputPoints = input.points();
    const auto& targetPoints = target.points();

    source->points.resize(inputPoints.size());
    for (size_t i = 0; i < inputPoints.size(); ++i) {
        const double x = inputLocal ? static_cast<double>(inputPoints[i].x)
                                    : inputDelta.x + static_cast<double>(inputPoints[i].x);
        const double y = inputLocal ? static_cast<double>(inputPoints[i].y)
                                    : inputDelta.y + static_cast<double>(inputPoints[i].y);
        const double z = inputLocal ? static_cast<double>(inputPoints[i].z)
                                    : inputDelta.z + static_cast<double>(inputPoints[i].z);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || std::abs(x) > kFloatLimit ||
            std::abs(y) > kFloatLimit || std::abs(z) > kFloatLimit) {
            return false;
        }
        pcl::PointXYZ& p = source->points[i];
        p.x = static_cast<float>(x);
        p.y = static_cast<float>(y);
        p.z = static_cast<float>(z);
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            return false;
    }

    targetCloud->points.resize(targetPoints.size());
    for (size_t i = 0; i < targetPoints.size(); ++i) {
        const double x = targetLocal ? static_cast<double>(targetPoints[i].x)
                                     : targetDelta.x + static_cast<double>(targetPoints[i].x);
        const double y = targetLocal ? static_cast<double>(targetPoints[i].y)
                                     : targetDelta.y + static_cast<double>(targetPoints[i].y);
        const double z = targetLocal ? static_cast<double>(targetPoints[i].z)
                                     : targetDelta.z + static_cast<double>(targetPoints[i].z);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || std::abs(x) > kFloatLimit ||
            std::abs(y) > kFloatLimit || std::abs(z) > kFloatLimit) {
            return false;
        }
        pcl::PointXYZ& p = targetCloud->points[i];
        p.x = static_cast<float>(x);
        p.y = static_cast<float>(y);
        p.z = static_cast<float>(z);
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            return false;
    }

    source->width = static_cast<std::uint32_t>(source->points.size());
    source->height = 1;
    source->is_dense = true;
    targetCloud->width = static_cast<std::uint32_t>(targetCloud->points.size());
    targetCloud->height = 1;
    targetCloud->is_dense = true;

    out.shift = shift;
    out.source = std::move(source);
    out.target = std::move(targetCloud);
    return true;
}

} // namespace

bool isCancelRequested(const CancelCallback& cancel)
{
    return cancel && cancel();
}

void reportProgress(const ProgressCallback& progress, float fraction, const QString& stage)
{
    if (!progress)
        return;
    const float clamped = std::max(0.0f, std::min(1.0f, fraction));
    progress(clamped, stage);
}

bool validateInputs(const AlgorithmRequest& request,
                    const PointCloudData::Ptr& input,
                    const PointCloudData::Ptr& target,
                    QString* error)
{
    if (request.inputLayer != kInvalidLayerId && request.inputLayer == request.targetLayer) {
        if (error)
            *error = QStringLiteral("源图层与目标图层不能相同");
        return false;
    }
    if (!input || input->empty()) {
        if (error)
            *error = QStringLiteral("输入点云为空");
        return false;
    }
    if (input->size() < 3) {
        if (error)
            *error = QStringLiteral("输入点云点数不足（至少需要 3 个点）");
        return false;
    }
    if (!target || target->empty()) {
        if (error)
            *error = QStringLiteral("目标点云为空");
        return false;
    }
    if (target->size() < 3) {
        if (error)
            *error = QStringLiteral("目标点云点数不足（至少需要 3 个点）");
        return false;
    }
    return true;
}

bool buildRelativeClouds(const PointCloudData& input,
                         const PointCloudData& target,
                         RelativeClouds& out,
                         QString* error)
{
    if (hasNonFiniteLocalPoints(input)) {
        if (error)
            *error = QStringLiteral("输入点云包含无效坐标");
        return false;
    }
    if (hasNonFiniteLocalPoints(target)) {
        if (error)
            *error = QStringLiteral("目标点云包含无效坐标");
        return false;
    }

    const Vec3d inputOrigin = input.origin();
    if (buildForShift(input, target, inputOrigin, out))
        return true;

    const Vec3d targetOrigin = target.origin();
    if (buildForShift(input, target, targetOrigin, out))
        return true;

    if (error)
        *error = QStringLiteral("源点云与目标点云距离过远，超出浮点坐标范围");
    return false;
}

Mat4d translateMatrix(const Vec3d& t)
{
    Mat4d m;
    m(0, 3) = t.x;
    m(1, 3) = t.y;
    m(2, 3) = t.z;
    return m;
}

Mat4d worldFromRelative(const Vec3d& shift, const Mat4d& relative)
{
    const Vec3d negShift{-shift.x, -shift.y, -shift.z};
    return translateMatrix(shift) * relative * translateMatrix(negShift);
}

Mat4d relativeFromWorld(const Vec3d& shift, const Mat4d& world)
{
    const Vec3d negShift{-shift.x, -shift.y, -shift.z};
    return translateMatrix(negShift) * world * translateMatrix(shift);
}

Mat4d mat4FromEigen(const Eigen::Matrix4f& m)
{
    Mat4d out;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c)
            out(r, c) = static_cast<double>(m(r, c));
    }
    return out;
}

Eigen::Matrix4f eigenFloatFromMat4d(const Mat4d& m)
{
    Eigen::Matrix4f out;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c)
            out(r, c) = static_cast<float>(m(r, c));
    }
    return out;
}

bool isFiniteMat4d(const Mat4d& m)
{
    for (double v : m.m) {
        if (!std::isfinite(v))
            return false;
    }
    return true;
}

bool isFiniteMatrix4f(const Eigen::Matrix4f& m)
{
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (!std::isfinite(m(r, c)))
                return false;
        }
    }
    return true;
}

bool evaluateFullResolution(const PointCloudData::Ptr& input,
                            const RelativeClouds& clouds,
                            const Mat4d& worldTransform,
                            double maxCorrespondenceDistance,
                            const ProgressCallback& progress,
                            const CancelCallback& cancel,
                            float progressStart,
                            float progressEnd,
                            EvaluationResult& out,
                            bool& canceled,
                            QString* error)
{
    canceled = false;
    out = EvaluationResult{};
    if (!input || !clouds.source || !clouds.target) {
        if (error)
            *error = QStringLiteral("配准数据未准备完成");
        return false;
    }

    const Mat4d rel = relativeFromWorld(clouds.shift, worldTransform);
    if (!isFiniteMat4d(rel)) {
        if (error)
            *error = QStringLiteral("配准变换包含无效数值");
        return false;
    }

    reportProgress(progress, progressStart, QStringLiteral("评估精度"));
    if (isCancelRequested(cancel)) {
        canceled = true;
        return false;
    }

    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    kdtree.setInputCloud(clouds.target);

    if (isCancelRequested(cancel)) {
        canceled = true;
        return false;
    }

    const auto& srcPoints = clouds.source->points;
    const auto& tgtPoints = clouds.target->points;
    const size_t n = srcPoints.size();
    const size_t tgtN = tgtPoints.size();
    out.sourceCount = static_cast<quint64>(n);
    if (n == 0 || tgtN == 0) {
        if (error)
            *error = QStringLiteral("配准点云为空");
        return false;
    }

    const double thresholdSq = maxCorrespondenceDistance * maxCorrespondenceDistance;
    quint64 inliers = 0;
    double sumSq = 0.0;

    pcl::Indices indices(1);
    std::vector<float> distances(1);

    const size_t progressInterval = std::max<size_t>(1, n / 50);
    const size_t cancelInterval = std::max<size_t>(1, std::min<size_t>(4096, n));
    const double r00 = rel(0, 0), r01 = rel(0, 1), r02 = rel(0, 2), r03 = rel(0, 3);
    const double r10 = rel(1, 0), r11 = rel(1, 1), r12 = rel(1, 2), r13 = rel(1, 3);
    const double r20 = rel(2, 0), r21 = rel(2, 1), r22 = rel(2, 2), r23 = rel(2, 3);

    for (size_t i = 0; i < n; ++i) {
        if (i % cancelInterval == 0) {
            if (isCancelRequested(cancel)) {
                canceled = true;
                return false;
            }
        }
        if (i % progressInterval == 0 && progress) {
            const float frac = progressStart +
                               (progressEnd - progressStart) *
                                   (static_cast<float>(i) / static_cast<float>(n));
            reportProgress(progress, frac, QStringLiteral("评估精度"));
        }

        const double px = static_cast<double>(srcPoints[i].x);
        const double py = static_cast<double>(srcPoints[i].y);
        const double pz = static_cast<double>(srcPoints[i].z);
        const double qx = r00 * px + r01 * py + r02 * pz + r03;
        const double qy = r10 * px + r11 * py + r12 * pz + r13;
        const double qz = r20 * px + r21 * py + r22 * pz + r23;

        pcl::PointXYZ query;
        query.x = static_cast<float>(qx);
        query.y = static_cast<float>(qy);
        query.z = static_cast<float>(qz);
        if (!std::isfinite(query.x) || !std::isfinite(query.y) || !std::isfinite(query.z))
            continue;

        const int found = kdtree.nearestKSearch(query, 1, indices, distances);
        if (found <= 0 || indices.empty())
            continue;
        const int ti = indices[0];
        if (ti < 0 || static_cast<size_t>(ti) >= tgtN)
            continue;
        const pcl::PointXYZ& tp = tgtPoints[static_cast<size_t>(ti)];
        const double dx = qx - static_cast<double>(tp.x);
        const double dy = qy - static_cast<double>(tp.y);
        const double dz = qz - static_cast<double>(tp.z);
        const double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 <= thresholdSq) {
            ++inliers;
            sumSq += d2;
        }
    }

    out.inliers = inliers;
    out.fitness = (n > 0) ? static_cast<double>(inliers) / static_cast<double>(n) : 0.0;
    out.rmse = (inliers > 0) ? std::sqrt(sumSq / static_cast<double>(inliers)) : 0.0;
    reportProgress(progress, progressEnd, QStringLiteral("评估精度"));
    return true;
}

AlgorithmResult finalizeRegistration(const QString& methodName,
                                     const QString& suggestedName,
                                     const QString& iterationNote,
                                     const PointCloudData::Ptr& input,
                                     const PointCloudData::Ptr& target,
                                     const RelativeClouds& clouds,
                                     const Mat4d& worldTransform,
                                     double maxCorrespondenceDistance,
                                     int iterations,
                                     bool converged,
                                     qint64 elapsedMs,
                                     const ProgressCallback& progress,
                                     const CancelCallback& cancel)
{
    if (isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();
    if (!input || !target)
        return AlgorithmResult::failure(QStringLiteral("配准点云为空"));
    if (!isFiniteMat4d(worldTransform))
        return AlgorithmResult::failure(QStringLiteral("配准失败：未能估计有效变换"));

    EvaluationResult eval;
    bool canceled = false;
    QString error;
    const bool evaluated = evaluateFullResolution(
        input, clouds, worldTransform, maxCorrespondenceDistance, progress, cancel,
        0.8f, 0.98f, eval, canceled, &error);
    if (canceled || isCancelRequested(cancel))
        return AlgorithmResult::canceledResult();
    if (!evaluated)
        return AlgorithmResult::failure(error.isEmpty() ? QStringLiteral("评估配准精度失败") : error);

    PointCloudData::Ptr resultData = transformPointCloud(*input, worldTransform);
    if (!resultData)
        return AlgorithmResult::failure(QStringLiteral("生成配准结果失败"));

    AlgorithmOutput out;
    out.data = resultData;
    out.kind = LayerKind::Registered;
    out.hasTransform = true;
    out.transform = worldTransform;
    out.suggestedName = suggestedName;

    out.metrics.insert(QStringLiteral("fitness"), formatFixed(eval.fitness));
    out.metrics.insert(QStringLiteral("rmse"), formatFixed(eval.rmse));
    out.metrics.insert(QStringLiteral("iterations"), QString::number(iterations));
    out.metrics.insert(QStringLiteral("converged"),
                       converged ? QStringLiteral("true") : QStringLiteral("false"));
    out.metrics.insert(QStringLiteral("pointCount"),
                       QString::number(static_cast<qulonglong>(input->size())));

    if (!converged)
        out.warnings.append(QStringLiteral("配准未收敛，请检查初始位置或参数"));
    if (eval.fitness < 0.3)
        out.warnings.append(QStringLiteral("配准适应度较低，建议调整参数或初始位置"));
    if (eval.inliers == 0)
        out.warnings.append(QStringLiteral("未找到有效对应点，无法评估配准精度"));

    QStringList lines;
    lines << QStringLiteral("源点数: %1").arg(static_cast<qulonglong>(input->size()))
          << QStringLiteral("目标点数: %1").arg(static_cast<qulonglong>(target->size()))
          << QStringLiteral("配准方法: %1").arg(methodName)
          << QStringLiteral("适应度 (fitness): %1").arg(formatFixed(eval.fitness))
          << QStringLiteral("均方根误差 (rmse): %1").arg(formatFixed(eval.rmse))
          << QStringLiteral("内点数: %1").arg(static_cast<qulonglong>(eval.inliers))
          << QStringLiteral("迭代次数: %1%2").arg(iterations).arg(iterationNote)
          << QStringLiteral("是否收敛: %1").arg(converged ? QStringLiteral("是") : QStringLiteral("否"))
          << QStringLiteral("耗时: %1 ms").arg(elapsedMs)
          << QStringLiteral("变换矩阵:");
    for (int r = 0; r < 4; ++r) {
        const QString row = QStringLiteral("[%1 %2 %3 %4]")
                                .arg(formatFixed(worldTransform(r, 0)),
                                     formatFixed(worldTransform(r, 1)),
                                     formatFixed(worldTransform(r, 2)),
                                     formatFixed(worldTransform(r, 3)));
        lines << row;
    }
    out.summary = lines.join(QLatin1Char('\n'));

    reportProgress(progress, 1.0f, QStringLiteral("完成"));
    return AlgorithmResult::ok(std::move(out));
}

} // namespace pcv::algo::registration_detail
