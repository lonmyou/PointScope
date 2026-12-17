#pragma once

#include "pcv/core/point_cloud.h"
#include "pcv/algorithms/algorithm.h"
#include "pcv/algorithms/registry.h"

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <QString>

namespace pcv::algo::registration_detail {

/** Float relative coordinate clouds used by all PCL registration stages. */
struct RelativeClouds {
    Vec3d shift; // world coordinate subtracted from all points
    pcl::PointCloud<pcl::PointXYZ>::Ptr source;
    pcl::PointCloud<pcl::PointXYZ>::Ptr target;
};

struct EvaluationResult {
    double fitness = 0.0;
    double rmse = 0.0;
    quint64 inliers = 0;
    quint64 sourceCount = 0;
};

/** Returns true when the cancel callback is set and requests cancellation. */
bool isCancelRequested(const CancelCallback& cancel);

/** Reports progress if the callback is set; fraction is clamped to [0, 1]. */
void reportProgress(const ProgressCallback& progress, float fraction, const QString& stage);

/** Validates raw request/cloud preconditions shared by all registration algorithms. */
bool validateInputs(const AlgorithmRequest& request,
                    const PointCloudData::Ptr& input,
                    const PointCloudData::Ptr& target,
                    QString* error);

/**
 * Converts source and target points into float coordinates relative to a common shift.
 * Uses input.origin() as shift; if the target cannot be represented relative to it
 * (float overflow) falls back to target.origin(); fails when neither works.
 */
bool buildRelativeClouds(const PointCloudData& input,
                         const PointCloudData& target,
                         RelativeClouds& out,
                         QString* error);

/** Translation-only world transform. */
Mat4d translateMatrix(const Vec3d& t);
/** M_world = T(shift) * T_relative * T(-shift). */
Mat4d worldFromRelative(const Vec3d& shift, const Mat4d& relative);
/** T_relative = T(-shift) * M_world * T(shift). */
Mat4d relativeFromWorld(const Vec3d& shift, const Mat4d& world);

Mat4d mat4FromEigen(const Eigen::Matrix4f& m);
Eigen::Matrix4f eigenFloatFromMat4d(const Mat4d& m);
bool isFiniteMat4d(const Mat4d& m);
bool isFiniteMatrix4f(const Eigen::Matrix4f& m);

/**
 * Computes full-resolution fitness / RMSE in the relative shift frame.
 * Returns false on cancellation (canceled=true) or error.
 */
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
                            QString* error);

/**
 * Shared finishing stage: evaluates fitness/rmse, builds output cloud, metrics,
 * summary and warnings, reports progress to 1.0 and returns the algorithm result.
 */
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
                                     const CancelCallback& cancel);

void registerCoarseAlgorithm(AlgorithmRegistry& registry);
void registerIcpAlgorithm(AlgorithmRegistry& registry);
void registerGicpAlgorithm(AlgorithmRegistry& registry);

} // namespace pcv::algo::registration_detail
