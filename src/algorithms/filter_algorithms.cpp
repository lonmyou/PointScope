#include "algorithm_common.h"

#include "pcv/algorithms/registry.h"
#include "pcv/core/point_cloud.h"

#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>
#include <vector>

namespace pcv::algo::detail {

namespace {

using PclCloud = pcl::PointCloud<pcl::PointXYZ>;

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

qint64 binIndex(double worldValue, double leafSize)
{
    double q = std::floor(worldValue / leafSize);
    if (!std::isfinite(q))
        return 0;
    constexpr double limit = 9.0e18;
    if (q > limit)
        q = limit;
    if (q < -limit)
        q = -limit;
    return static_cast<qint64>(q);
}

quint8 clampColor(double value)
{
    const long rounded = std::lround(value);
    if (rounded < 0)
        return 0;
    if (rounded > 255)
        return 255;
    return static_cast<quint8>(rounded);
}

struct VoxelAccum {
    double sumX = 0.0;
    double sumY = 0.0;
    double sumZ = 0.0;
    double sumNx = 0.0;
    double sumNy = 0.0;
    double sumNz = 0.0;
    quint64 sumR = 0;
    quint64 sumG = 0;
    quint64 sumB = 0;
    int count = 0;
    std::vector<double> scalarSums;
    std::vector<int> scalarCounts;
    std::vector<std::map<qint32, int>> labelCounts;

    void init(size_t scalarFieldCount, size_t labelFieldCount)
    {
        scalarSums.assign(scalarFieldCount, 0.0);
        scalarCounts.assign(scalarFieldCount, 0);
        labelCounts.resize(labelFieldCount);
    }
};

} // namespace

AlgorithmResult runVoxelGrid(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                             const PointCloudData::Ptr& target, const ProgressCallback& progress,
                             const CancelCallback& cancel)
{
    Q_UNUSED(target);
    const AlgorithmSpec& spec = builtinSpecs().voxelGrid;
    reportProgress(progress, 0.0f, QStringLiteral("准备数据"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    if (!input)
        return AlgorithmResult::failure(QStringLiteral("输入点云为空或不存在"));
    if (input->empty())
        return AlgorithmResult::failure(QStringLiteral("点云为空，无法执行体素降采样"));

    const double leafSize = doubleParam(spec, request.params, QStringLiteral("leafSize"));
    if (!(leafSize > 0.0))
        return AlgorithmResult::failure(QStringLiteral("体素边长必须大于 0"));

    const size_t n = input->size();
    const Vec3d origin = input->origin();
    const std::vector<Vec3f>& localPoints = input->points();
    const bool hasColors = input->hasColors() && input->colors().size() == n;
    const std::vector<Color3u8>& colors = input->colors();
    const bool hasNormals = input->hasNormals() && input->normals().size() == n;
    const std::vector<Vec3f>& normals = input->normals();
    const QStringList scalarFields = input->scalarFields();
    const QStringList labelFields = input->labelFields();

    std::vector<std::vector<float>> scalarData;
    scalarData.reserve(static_cast<size_t>(scalarFields.size()));
    for (const QString& field : scalarFields)
        scalarData.push_back(input->scalars(field));
    std::vector<std::vector<qint32>> labelData;
    labelData.reserve(static_cast<size_t>(labelFields.size()));
    for (const QString& field : labelFields)
        labelData.push_back(input->labels(field));

    std::map<std::tuple<qint64, qint64, qint64>, VoxelAccum> voxels;
    int lastProgressPermille = -1;
    for (size_t i = 0; i < n; ++i) {
        if ((i & 0xFFFu) == 0) {
            if (isCanceled(cancel))
                return AlgorithmResult::canceledResult();
            const int permille = static_cast<int>(100.0f + 750.0f * static_cast<float>(i) /
                                                             static_cast<float>(n));
            if (permille != lastProgressPermille) {
                lastProgressPermille = permille;
                reportProgress(progress, static_cast<float>(permille) / 1000.0f,
                               QStringLiteral("分箱统计"));
            }
        }
        const double wx = origin.x + static_cast<double>(localPoints[i].x);
        const double wy = origin.y + static_cast<double>(localPoints[i].y);
        const double wz = origin.z + static_cast<double>(localPoints[i].z);
        const std::tuple<qint64, qint64, qint64> key{
            binIndex(wx, leafSize), binIndex(wy, leafSize), binIndex(wz, leafSize)};
        auto result = voxels.try_emplace(key);
        VoxelAccum& acc = result.first->second;
        if (result.second)
            acc.init(scalarFields.size(), labelFields.size());
        acc.sumX += wx;
        acc.sumY += wy;
        acc.sumZ += wz;
        ++acc.count;
        if (hasColors) {
            acc.sumR += colors[i].r;
            acc.sumG += colors[i].g;
            acc.sumB += colors[i].b;
        }
        if (hasNormals) {
            acc.sumNx += normals[i].x;
            acc.sumNy += normals[i].y;
            acc.sumNz += normals[i].z;
        }
        for (size_t f = 0; f < scalarData.size(); ++f) {
            if (f >= acc.scalarCounts.size() || i >= scalarData[f].size())
                continue;
            const float value = scalarData[f][i];
            if (std::isfinite(value)) {
                acc.scalarSums[f] += static_cast<double>(value);
                ++acc.scalarCounts[f];
            }
        }
        for (size_t f = 0; f < labelData.size(); ++f) {
            if (i >= labelData[f].size())
                continue;
            ++acc.labelCounts[f][labelData[f][i]];
        }
    }
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    reportProgress(progress, 0.85f, QStringLiteral("生成点云"));

    const size_t voxelCount = voxels.size();
    std::vector<Vec3f> outPoints;
    outPoints.reserve(voxelCount);
    std::vector<Vec3f> outNormals;
    if (hasNormals)
        outNormals.reserve(voxelCount);
    std::vector<Color3u8> outColors;
    if (hasColors)
        outColors.reserve(voxelCount);
    std::vector<std::vector<float>> outScalars(scalarData.size());
    for (auto& field : outScalars)
        field.reserve(voxelCount);
    std::vector<std::vector<qint32>> outLabels(labelData.size());
    for (auto& field : outLabels)
        field.reserve(voxelCount);

    size_t done = 0;
    for (const auto& entry : voxels) {
        if ((done & 0xFFFu) == 0 && isCanceled(cancel))
            return AlgorithmResult::canceledResult();
        const VoxelAccum& acc = entry.second;
        const double inv = acc.count > 0 ? 1.0 / static_cast<double>(acc.count) : 0.0;
        const double cx = acc.sumX * inv;
        const double cy = acc.sumY * inv;
        const double cz = acc.sumZ * inv;
        outPoints.push_back(Vec3f{static_cast<float>(cx - origin.x),
                                  static_cast<float>(cy - origin.y),
                                  static_cast<float>(cz - origin.z)});
        if (hasColors) {
            outColors.push_back(Color3u8{clampColor(acc.sumR * inv), clampColor(acc.sumG * inv),
                                         clampColor(acc.sumB * inv)});
        }
        if (hasNormals) {
            double nx = acc.sumNx;
            double ny = acc.sumNy;
            double nz = acc.sumNz;
            const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (len > 1e-12) {
                nx /= len;
                ny /= len;
                nz /= len;
            } else {
                nx = 0.0;
                ny = 0.0;
                nz = 1.0;
            }
            outNormals.push_back(
                Vec3f{static_cast<float>(nx), static_cast<float>(ny), static_cast<float>(nz)});
        }
        for (size_t f = 0; f < outScalars.size(); ++f) {
            float mean = 0.0f;
            if (f < acc.scalarCounts.size() && acc.scalarCounts[f] > 0)
                mean = static_cast<float>(acc.scalarSums[f] / acc.scalarCounts[f]);
            outScalars[f].push_back(mean);
        }
        for (size_t f = 0; f < outLabels.size(); ++f) {
            qint32 bestLabel = 0;
            int bestCount = -1;
            if (f < acc.labelCounts.size()) {
                for (const auto& lab : acc.labelCounts[f]) {
                    if (lab.second > bestCount) {
                        bestCount = lab.second;
                        bestLabel = lab.first;
                    }
                }
            }
            outLabels[f].push_back(bestLabel);
        }
        ++done;
        if ((done & 0xFFFu) == 0) {
            const float fraction =
                0.85f + 0.1f * static_cast<float>(done) / static_cast<float>(voxelCount);
            reportProgress(progress, fraction, QStringLiteral("生成点云"));
        }
    }

    PointCloudBuilder builder;
    builder.setOrigin(origin);
    builder.setPoints(std::move(outPoints));
    if (hasNormals)
        builder.setNormals(std::move(outNormals));
    if (hasColors)
        builder.setColors(std::move(outColors));
    for (size_t f = 0; f < scalarFields.size(); ++f)
        builder.setScalar(scalarFields[static_cast<int>(f)], std::move(outScalars[f]));
    for (size_t f = 0; f < labelFields.size(); ++f) {
        const QString& field = labelFields[static_cast<int>(f)];
        builder.setLabels(field, std::move(outLabels[f]), input->labelNames(field));
    }

    QString buildError;
    PointCloudData::Ptr outputData = builder.build(&buildError);
    if (!outputData)
        return AlgorithmResult::failure(QStringLiteral("生成体素降采样结果失败：%1").arg(buildError));

    AlgorithmOutput output;
    output.data = outputData;
    output.suggestedName = QStringLiteral("体素降采样");
    output.kind = LayerKind::Filtered;
    output.metrics.insert(QStringLiteral("pointCount"), QString::number(outputData->size()));
    output.metrics.insert(QStringLiteral("removedCount"),
                          QString::number(static_cast<qulonglong>(n - outputData->size())));
    if (outputData->empty())
        output.warnings << QStringLiteral("过滤后没有保留任何点");
    output.summary = QStringLiteral("体素降采样完成\n输入点数：%1\n输出点数：%2\n移除点数：%3\n体素边长：%4 m")
                         .arg(QString::number(n), QString::number(outputData->size()),
                              QString::number(static_cast<qulonglong>(n - outputData->size())),
                              fixed6(leafSize));

    reportProgress(progress, 1.0f, QStringLiteral("完成"));
    return AlgorithmResult::ok(output);
}

AlgorithmResult runPassthrough(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                               const PointCloudData::Ptr& target, const ProgressCallback& progress,
                               const CancelCallback& cancel)
{
    Q_UNUSED(target);
    const AlgorithmSpec& spec = builtinSpecs().passthrough;
    reportProgress(progress, 0.0f, QStringLiteral("准备数据"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    if (!input)
        return AlgorithmResult::failure(QStringLiteral("输入点云为空或不存在"));
    if (input->empty())
        return AlgorithmResult::failure(QStringLiteral("点云为空，无法执行直通滤波"));

    const int axis = intParam(spec, request.params, QStringLiteral("axis"));
    const double lower = doubleParam(spec, request.params, QStringLiteral("lower"));
    const double upper = doubleParam(spec, request.params, QStringLiteral("upper"));
    if (axis < 0 || axis > 2)
        return AlgorithmResult::failure(QStringLiteral("坐标轴参数无效"));
    if (lower > upper)
        return AlgorithmResult::failure(QStringLiteral("下限不能大于上限"));

    const size_t n = input->size();
    const Vec3d origin = input->origin();
    const std::vector<Vec3f>& pts = input->points();
    std::vector<int> kept;
    kept.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        if ((i & 0xFFFu) == 0) {
            if (isCanceled(cancel))
                return AlgorithmResult::canceledResult();
            reportProgress(progress,
                           0.05f + 0.85f * static_cast<float>(i) / static_cast<float>(n),
                           QStringLiteral("筛选点云"));
        }
        const double wx = origin.x + static_cast<double>(pts[i].x);
        const double wy = origin.y + static_cast<double>(pts[i].y);
        const double wz = origin.z + static_cast<double>(pts[i].z);
        const double coord = axis == 0 ? wx : (axis == 1 ? wy : wz);
        if (coord >= lower && coord <= upper)
            kept.push_back(static_cast<int>(i));
    }
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    reportProgress(progress, 0.92f, QStringLiteral("生成点云"));

    QString buildError;
    PointCloudData::Ptr outputData = buildSubsetCloud(*input, kept, &buildError);
    if (!outputData)
        return AlgorithmResult::failure(QStringLiteral("生成直通滤波结果失败：%1").arg(buildError));

    AlgorithmOutput output;
    output.data = outputData;
    output.suggestedName = QStringLiteral("直通滤波");
    output.kind = LayerKind::Filtered;
    output.metrics.insert(QStringLiteral("pointCount"), QString::number(outputData->size()));
    if (outputData->empty())
        output.warnings << QStringLiteral("过滤后没有保留任何点");

    const QStringList axisNames{QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z")};
    output.summary = QStringLiteral("直通滤波完成\n输入点数：%1\n输出点数：%2\n筛选轴：%3\n区间：[%4, %5]")
                         .arg(QString::number(n), QString::number(outputData->size()),
                              axisNames[axis], fixed6(lower), fixed6(upper));

    reportProgress(progress, 1.0f, QStringLiteral("完成"));
    return AlgorithmResult::ok(output);
}

AlgorithmResult runStatisticalOutlier(const AlgorithmRequest& request,
                                      const PointCloudData::Ptr& input,
                                      const PointCloudData::Ptr& target,
                                      const ProgressCallback& progress,
                                      const CancelCallback& cancel)
{
    Q_UNUSED(target);
    const AlgorithmSpec& spec = builtinSpecs().statisticalOutlier;
    reportProgress(progress, 0.0f, QStringLiteral("准备数据"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    if (!input)
        return AlgorithmResult::failure(QStringLiteral("输入点云为空或不存在"));
    if (input->empty())
        return AlgorithmResult::failure(QStringLiteral("点云为空，无法执行统计离群滤波"));

    const int meanK = intParam(spec, request.params, QStringLiteral("meanK"));
    const double stdDevMulThresh = doubleParam(spec, request.params, QStringLiteral("stdDevMulThresh"));
    const size_t n = input->size();
    if (n < 3)
        return AlgorithmResult::failure(QStringLiteral("点数不足：至少需要 3 个点才能执行统计离群滤波"));
    if (n <= static_cast<size_t>(meanK)) {
        return AlgorithmResult::failure(
            QStringLiteral("点数不足：点数（%1）必须大于邻域点数（%2）").arg(n).arg(meanK));
    }

    reportProgress(progress, 0.2f, QStringLiteral("计算邻域距离"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();

    PclCloud::Ptr cloud = makeLocalCloud(*input);
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud);
    sor.setMeanK(meanK);
    sor.setStddevMulThresh(stdDevMulThresh);
    sor.setNegative(false);
    pcl::Indices keptIndices;
    sor.filter(keptIndices);

    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    reportProgress(progress, 0.9f, QStringLiteral("生成点云"));

    std::vector<int> kept;
    kept.reserve(keptIndices.size());
    for (int index : keptIndices) {
        if (index >= 0 && static_cast<size_t>(index) < n)
            kept.push_back(index);
    }
    std::sort(kept.begin(), kept.end());
    kept.erase(std::unique(kept.begin(), kept.end()), kept.end());

    QString buildError;
    PointCloudData::Ptr outputData = buildSubsetCloud(*input, kept, &buildError);
    if (!outputData)
        return AlgorithmResult::failure(QStringLiteral("生成统计离群滤波结果失败：%1").arg(buildError));

    AlgorithmOutput output;
    output.data = outputData;
    output.suggestedName = QStringLiteral("统计离群滤波");
    output.kind = LayerKind::Filtered;
    output.metrics.insert(QStringLiteral("pointCount"), QString::number(outputData->size()));
    output.metrics.insert(QStringLiteral("removedCount"),
                          QString::number(static_cast<qulonglong>(n - outputData->size())));
    if (outputData->empty())
        output.warnings << QStringLiteral("过滤后没有保留任何点");
    output.summary = QStringLiteral("统计离群滤波完成\n输入点数：%1\n输出点数：%2\n移除点数：%3\n邻域点数：%4\n标准差倍数：%5")
                         .arg(QString::number(n), QString::number(outputData->size()),
                              QString::number(static_cast<qulonglong>(n - outputData->size())),
                              QString::number(meanK), fixed6(stdDevMulThresh));

    reportProgress(progress, 1.0f, QStringLiteral("完成"));
    return AlgorithmResult::ok(output);
}

AlgorithmResult runRadiusOutlier(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                                 const PointCloudData::Ptr& target,
                                 const ProgressCallback& progress, const CancelCallback& cancel)
{
    Q_UNUSED(target);
    const AlgorithmSpec& spec = builtinSpecs().radiusOutlier;
    reportProgress(progress, 0.0f, QStringLiteral("准备数据"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    if (!input)
        return AlgorithmResult::failure(QStringLiteral("输入点云为空或不存在"));
    if (input->empty())
        return AlgorithmResult::failure(QStringLiteral("点云为空，无法执行半径离群滤波"));

    const double radius = doubleParam(spec, request.params, QStringLiteral("radius"));
    const int minNeighbors = intParam(spec, request.params, QStringLiteral("minNeighbors"));
    const size_t n = input->size();

    reportProgress(progress, 0.05f, QStringLiteral("构建索引"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    PclCloud::Ptr cloud = makeLocalCloud(*input);
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(cloud);

    std::vector<int> kept;
    kept.reserve(n);
    pcl::Indices neighborIndices;
    std::vector<float> neighborDistances;
    for (size_t i = 0; i < n; ++i) {
        if ((i & 0xFFu) == 0) {
            if (isCanceled(cancel))
                return AlgorithmResult::canceledResult();
            reportProgress(progress,
                           0.1f + 0.8f * static_cast<float>(i) / static_cast<float>(n),
                           QStringLiteral("半径搜索"));
        }
        neighborIndices.clear();
        neighborDistances.clear();
        const int found = tree.radiusSearch(cloud->points[i], radius, neighborIndices,
                                            neighborDistances);
        int count = 0;
        if (found > 0) {
            for (int index : neighborIndices) {
                if (index != static_cast<int>(i))
                    ++count;
            }
        }
        if (count >= minNeighbors)
            kept.push_back(static_cast<int>(i));
    }
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    reportProgress(progress, 0.92f, QStringLiteral("生成点云"));

    QString buildError;
    PointCloudData::Ptr outputData = buildSubsetCloud(*input, kept, &buildError);
    if (!outputData)
        return AlgorithmResult::failure(QStringLiteral("生成半径离群滤波结果失败：%1").arg(buildError));

    AlgorithmOutput output;
    output.data = outputData;
    output.suggestedName = QStringLiteral("半径离群滤波");
    output.kind = LayerKind::Filtered;
    output.metrics.insert(QStringLiteral("pointCount"), QString::number(outputData->size()));
    output.metrics.insert(QStringLiteral("removedCount"),
                          QString::number(static_cast<qulonglong>(n - outputData->size())));
    if (outputData->empty())
        output.warnings << QStringLiteral("过滤后没有保留任何点");
    output.summary = QStringLiteral("半径离群滤波完成\n输入点数：%1\n输出点数：%2\n移除点数：%3\n搜索半径：%4 m\n最少近邻数：%5")
                         .arg(QString::number(n), QString::number(outputData->size()),
                              QString::number(static_cast<qulonglong>(n - outputData->size())),
                              fixed6(radius), QString::number(minNeighbors));

    reportProgress(progress, 1.0f, QStringLiteral("完成"));
    return AlgorithmResult::ok(output);
}

} // namespace pcv::algo::detail
