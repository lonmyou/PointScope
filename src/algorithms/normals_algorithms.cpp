#include "algorithm_common.h"

#include "pcv/algorithms/registry.h"
#include "pcv/core/point_cloud.h"

#include <pcl/features/normal_3d.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>

#include <algorithm>
#include <cmath>
#include <limits>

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

} // namespace

bool estimateNormalsInternal(const PointCloudData& input, int mode, double radius, int knn,
                             std::vector<Vec3f>& outNormals, QString* error)
{
    const size_t n = input.size();
    if (n == 0) {
        if (error)
            *error = QStringLiteral("点云为空，无法估计法线");
        return false;
    }
    if (n < 3) {
        if (error)
            *error = QStringLiteral("点数不足：至少需要 3 个点才能估计法线");
        return false;
    }

    PclCloud::Ptr cloud = makeLocalCloud(input);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(cloud);

    float vx = 0.0f;
    float vy = 0.0f;
    float vz = 1.0f;
    cloudViewPoint(*cloud, vx, vy, vz);

    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
    estimator.setInputCloud(cloud);
    estimator.setSearchMethod(tree);
    estimator.setViewPoint(vx, vy, vz);
    if (mode == 0) {
        estimator.setRadiusSearch(radius > 0.0 ? radius : 1e-6);
    } else {
        const int effectiveK = std::max(3, std::min(knn, static_cast<int>(n)));
        estimator.setKSearch(effectiveK);
    }

    PclNormals::Ptr pclNormals(new PclNormals);
    estimator.compute(*pclNormals);

    outNormals.resize(n);
    for (size_t i = 0; i < n; ++i) {
        float nx = 0.0f;
        float ny = 0.0f;
        float nz = 0.0f;
        bool valid = false;
        if (i < pclNormals->points.size()) {
            nx = pclNormals->points[i].normal[0];
            ny = pclNormals->points[i].normal[1];
            nz = pclNormals->points[i].normal[2];
            const double len = std::sqrt(static_cast<double>(nx) * nx +
                                         static_cast<double>(ny) * ny +
                                         static_cast<double>(nz) * nz);
            valid = std::isfinite(nx) && std::isfinite(ny) && std::isfinite(nz) && len > 1e-8;
            if (valid) {
                nx = static_cast<float>(nx / len);
                ny = static_cast<float>(ny / len);
                nz = static_cast<float>(nz / len);
            }
        }
        if (!valid) {
            // Fallback: compute from the 3 nearest neighbours when radius search was too small.
            pcl::Indices indices;
            std::vector<float> sqDistances;
            if (tree->nearestKSearch(cloud->points[i], 3, indices, sqDistances) >= 3) {
                Eigen::Vector4f planeParameters;
                float curvature = 0.0f;
                if (pcl::computePointNormal(*cloud, indices, planeParameters, curvature)) {
                    float fx = planeParameters[0];
                    float fy = planeParameters[1];
                    float fz = planeParameters[2];
                    const double len = std::sqrt(static_cast<double>(fx) * fx +
                                                 static_cast<double>(fy) * fy +
                                                 static_cast<double>(fz) * fz);
                    if (std::isfinite(fx) && std::isfinite(fy) && std::isfinite(fz) && len > 1e-8) {
                        nx = static_cast<float>(fx / len);
                        ny = static_cast<float>(fy / len);
                        nz = static_cast<float>(fz / len);
                        valid = true;
                    }
                }
            }
        }
        if (!valid) {
            nx = 0.0f;
            ny = 0.0f;
            nz = 1.0f;
        }
        // Orient consistently toward the elevated viewpoint.
        const float px = cloud->points[i].x;
        const float py = cloud->points[i].y;
        const float pz = cloud->points[i].z;
        const double dot = static_cast<double>(vx - px) * nx +
                           static_cast<double>(vy - py) * ny +
                           static_cast<double>(vz - pz) * nz;
        if (dot < 0.0) {
            nx = -nx;
            ny = -ny;
            nz = -nz;
        }
        outNormals[i] = Vec3f{nx, ny, nz};
    }
    return true;
}

AlgorithmResult runNormalsEstimate(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                                   const PointCloudData::Ptr& target, const ProgressCallback& progress,
                                   const CancelCallback& cancel)
{
    Q_UNUSED(target);
    const AlgorithmSpec& spec = builtinSpecs().normalsEstimate;
    reportProgress(progress, 0.0f, QStringLiteral("准备数据"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    if (!input)
        return AlgorithmResult::failure(QStringLiteral("输入点云为空或不存在"));
    if (input->empty())
        return AlgorithmResult::failure(QStringLiteral("点云为空，无法估计法线"));
    if (input->size() < 3)
        return AlgorithmResult::failure(QStringLiteral("点数不足：至少需要 3 个点才能估计法线"));

    const int mode = intParam(spec, request.params, QStringLiteral("mode"));
    const double radius = doubleParam(spec, request.params, QStringLiteral("radius"));
    const int knn = intParam(spec, request.params, QStringLiteral("knn"));

    reportProgress(progress, 0.2f, QStringLiteral("估计法线"));
    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();

    std::vector<Vec3f> normals;
    QString error;
    if (!estimateNormalsInternal(*input, mode, radius, knn, normals, &error))
        return AlgorithmResult::failure(error);

    if (isCanceled(cancel))
        return AlgorithmResult::canceledResult();
    reportProgress(progress, 0.9f, QStringLiteral("生成结果"));

    PointCloudBuilder builder(*input);
    builder.setNormals(std::move(normals));
    QString buildError;
    PointCloudData::Ptr outputData = builder.build(&buildError);
    if (!outputData)
        return AlgorithmResult::failure(QStringLiteral("生成法线结果失败：%1").arg(buildError));

    AlgorithmOutput output;
    output.data = outputData;
    output.suggestedName = QStringLiteral("法线估计");
    output.kind = LayerKind::Derived;
    output.metrics.insert(QStringLiteral("pointCount"), QString::number(outputData->size()));

    const QString modeText = (mode == 0) ? QStringLiteral("半径搜索") : QStringLiteral("近邻数");
    QStringList summary;
    summary << QStringLiteral("法线估计完成");
    summary << QStringLiteral("点数：%1").arg(outputData->size());
    summary << QStringLiteral("搜索模式：%1").arg(modeText);
    if (mode == 0)
        summary << QStringLiteral("搜索半径：%1 m").arg(fixed6(radius));
    else
        summary << QStringLiteral("近邻数：%1").arg(knn);
    output.summary = summary.join(QLatin1Char('\n'));

    reportProgress(progress, 1.0f, QStringLiteral("完成"));
    return AlgorithmResult::ok(output);
}

} // namespace pcv::algo::detail
