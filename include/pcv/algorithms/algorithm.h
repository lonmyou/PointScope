#pragma once

#include "pcv/core/point_cloud.h"
#include "pcv/core/types.h"

#include <QList>
#include <QMap>
#include <QMetaType>
#include <QString>
#include <QStringList>
#include <QVariant>
#include <QVariantMap>
#include <functional>

namespace pcv::algo {

enum class ParamType {
    Double,
    Int,
    Bool,
    Enum, // value stored as int index into AlgorithmSpec::enumLabels
};

struct ParamSpec {
    QString id;
    QString label;
    ParamType type = ParamType::Double;
    QVariant defaultValue;
    QVariant minimum; // invalid QVariant when unbounded
    QVariant maximum; // invalid QVariant when unbounded
    double step = 0.0;
    QString unit;
    QString tooltip;
    QStringList enumLabels; // Enum only
};

struct AlgorithmSpec {
    QString id; // stable unique id, e.g. "filter.voxel_grid"
    QString name; // Chinese display name
    /** UI groups algorithms by category; known values: "normals", "filter", "segmentation",
     *  "registration". */
    QString category;
    QString description;
    QList<ParamSpec> params;
    /** True when the algorithm needs a second layer (registration target). */
    bool requiresTargetLayer = false;
    /** True when AlgorithmOutput::transform can be previewed before applying. */
    bool supportsPreviewTransform = false;
};

struct AlgorithmRequest {
    LayerId inputLayer = kInvalidLayerId;
    LayerId targetLayer = kInvalidLayerId;
    QVariantMap params; // keys are ParamSpec::id; values convertible to the param type
    bool hasInitialTransform = false;
    Mat4d initialTransform;
};

struct AlgorithmOutput {
    /** Result cloud. For registration this is the input cloud transformed by transform. */
    PointCloudData::Ptr data;
    QString suggestedName;
    LayerKind kind = LayerKind::Derived;
    bool hasTransform = false;
    /** World-space transform applied to the input cloud (registration only). */
    Mat4d transform;
    /** Human-readable multi-line result summary shown in the result panel and log. */
    QString summary;
    /**
     * Canonical metric keys (values formatted as display strings):
     * - "fitness": registration inlier ratio in [0,1]
     * - "rmse": registration RMSE over inlier correspondences (same units as coordinates)
     * - "iterations": optimizer iterations
     * - "converged": "true"/"false"
     * - "inlierCount": RANSAC inlier count
     * - "clusterCount": cluster count
     * - "pointCount": result point count
     */
    QMap<QString, QString> metrics;
    QStringList warnings;
    /** Optional model coefficients for RANSAC (model-specific, for summary display). */
    QStringList details;
};

struct AlgorithmResult {
    bool success = false;
    bool canceled = false;
    AlgorithmOutput output;
    QString error;

    static AlgorithmResult ok(AlgorithmOutput out)
    {
        AlgorithmResult r;
        r.success = true;
        r.output = std::move(out);
        return r;
    }
    static AlgorithmResult failure(const QString& message)
    {
        AlgorithmResult r;
        r.success = false;
        r.error = message;
        return r;
    }
    static AlgorithmResult canceledResult()
    {
        AlgorithmResult r;
        r.canceled = true;
        return r;
    }
};

/**
 * Factory contract:
 * - Runs on a worker thread. Must not touch GUI, Document, VTK or Layer objects.
 * - input (and target when requiresTargetLayer) are immutable snapshots owned by the caller.
 * - Must not mutate input/target.
 * - Must not include VTK types in any public header; PCL/Eigen stay in .cpp files.
 * - Polls cancel regularly; on cancellation returns AlgorithmResult::canceledResult().
 * - Random seeds are fixed so identical inputs/params yield identical results.
 * - Empty/insufficient inputs either return failure with a Chinese message or a successful
 *   empty output with a warning where documented per algorithm.
 */
using AlgorithmFactory = std::function<AlgorithmResult(const AlgorithmRequest& request,
                                                       const PointCloudData::Ptr& input,
                                                       const PointCloudData::Ptr& target,
                                                       const ProgressCallback& progress,
                                                       const CancelCallback& cancel)>;

} // namespace pcv::algo

Q_DECLARE_METATYPE(pcv::algo::AlgorithmRequest)
Q_DECLARE_METATYPE(pcv::algo::AlgorithmOutput)
Q_DECLARE_METATYPE(pcv::algo::AlgorithmResult)
