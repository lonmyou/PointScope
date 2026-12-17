#pragma once

#include "pcv/core/point_cloud.h"
#include "pcv/algorithms/algorithm.h"

#include <QList>
#include <QMap>
#include <QString>
#include <QStringList>
#include <vector>

namespace pcv::algo::detail {

struct LabelOverride {
    QString name;
    std::vector<qint32> values;
    QMap<qint32, QString> names;
};

struct BuiltinSpecs {
    AlgorithmSpec normalsEstimate;
    AlgorithmSpec voxelGrid;
    AlgorithmSpec passthrough;
    AlgorithmSpec statisticalOutlier;
    AlgorithmSpec radiusOutlier;
    AlgorithmSpec ransac;
    AlgorithmSpec euclideanCluster;
    AlgorithmSpec regionGrowing;
};

/** Returns the canonical built-in algorithm specifications (thread-safe, stable). */
const BuiltinSpecs& builtinSpecs();

bool isCanceled(const CancelCallback& cancel);
void reportProgress(const ProgressCallback& progress, float fraction, const QString& stage);
QString fixed6(double value);

/** Builds an empty result cloud (zero points, no fields) carrying the input origin. */
PointCloudData::Ptr buildEmptyCloud(const PointCloudData& input, QString* error);

/**
 * Reorders/selects points from input while preserving all present fields, field order and
 * label name mappings. Label overrides replace values/names of matching fields or append
 * new fields. Empty indices yield a valid empty cloud.
 */
PointCloudData::Ptr buildSubsetCloud(const PointCloudData& input, const std::vector<int>& indices,
                                     const QList<LabelOverride>& overrides, QString* error);

PointCloudData::Ptr buildSubsetCloud(const PointCloudData& input, const std::vector<int>& indices,
                                     QString* error);

/**
 * Internal normal estimation shared by normals.estimate and region growing.
 * mode: 0 = radius search, 1 = k nearest neighbours.
 * Output normals are unit length, finite and oriented towards a viewpoint above the cloud.
 */
bool estimateNormalsInternal(const PointCloudData& input, int mode, double radius, int knn,
                             std::vector<Vec3f>& outNormals, QString* error);

// ---- Algorithm runner entry points (implemented in normals/filter/segmentation .cpp) ----
AlgorithmResult runNormalsEstimate(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                                   const PointCloudData::Ptr& target,
                                   const ProgressCallback& progress, const CancelCallback& cancel);
AlgorithmResult runVoxelGrid(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                             const PointCloudData::Ptr& target, const ProgressCallback& progress,
                             const CancelCallback& cancel);
AlgorithmResult runPassthrough(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                               const PointCloudData::Ptr& target, const ProgressCallback& progress,
                               const CancelCallback& cancel);
AlgorithmResult runStatisticalOutlier(const AlgorithmRequest& request,
                                      const PointCloudData::Ptr& input,
                                      const PointCloudData::Ptr& target,
                                      const ProgressCallback& progress,
                                      const CancelCallback& cancel);
AlgorithmResult runRadiusOutlier(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                                 const PointCloudData::Ptr& target,
                                 const ProgressCallback& progress, const CancelCallback& cancel);
AlgorithmResult runRansac(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                          const PointCloudData::Ptr& target, const ProgressCallback& progress,
                          const CancelCallback& cancel);
AlgorithmResult runEuclideanCluster(const AlgorithmRequest& request,
                                    const PointCloudData::Ptr& input,
                                    const PointCloudData::Ptr& target,
                                    const ProgressCallback& progress, const CancelCallback& cancel);
AlgorithmResult runRegionGrowing(const AlgorithmRequest& request, const PointCloudData::Ptr& input,
                                 const PointCloudData::Ptr& target,
                                 const ProgressCallback& progress, const CancelCallback& cancel);

} // namespace pcv::algo::detail
