#pragma once

#include "pcv/core/types.h"

#include <QMap>
#include <QStringList>
#include <memory>
#include <vector>

namespace pcv {

/** Name of the virtual color scalar computed from world-space Z (origin.z + local z). */
inline constexpr char kElevationField[] = "elevation";

inline bool isElevationField(const QString& field)
{
    return field == QLatin1String(kElevationField);
}

class PointCloudBuilder;

/**
 * Immutable point cloud payload shared between layers, rendering and algorithms.
 *
 * Coordinates are stored as float local coordinates plus a double world origin:
 *     world = origin + local
 * Normals, colors, scalar fields and label fields always have either size 0 (absent)
 * or the same size as points(). Point indices are stable and follow storage order.
 */
class PointCloudData {
public:
    using Ptr = std::shared_ptr<const PointCloudData>;

    PointCloudData();
    ~PointCloudData();
    PointCloudData(const PointCloudData&) = delete;
    PointCloudData& operator=(const PointCloudData&) = delete;

    size_t size() const;
    bool empty() const;

    const std::vector<Vec3f>& points() const;
    const std::vector<Vec3f>& normals() const;
    const std::vector<Color3u8>& colors() const;
    bool hasNormals() const;
    bool hasColors() const;

    Vec3d origin() const;
    /** World position of point i: origin + local point i. Returns {0,0,0} if out of range. */
    Vec3d worldPoint(size_t index) const;
    /** World-space axis-aligned bounds of all points. Invalid when empty. */
    Bounds bounds() const;

    QStringList scalarFields() const;
    /** Returns "elevation" first, followed by all stored scalar fields (no duplicates). */
    QStringList colorScalarFields() const;
    bool hasScalar(const QString& name) const;
    /** Empty vector when the field does not exist. */
    const std::vector<float>& scalars(const QString& name) const;

    QStringList labelFields() const;
    bool hasLabels(const QString& name) const;
    /** Empty vector when the field does not exist. */
    const std::vector<qint32>& labels(const QString& name) const;
    /** Optional map from label id to display name. Missing ids have no name. */
    QMap<qint32, QString> labelNames(const QString& field) const;
    /** Sorted unique label ids present in the field. */
    QList<qint32> uniqueLabels(const QString& field) const;

    /**
     * Scalar value of a point for coloring.
     * - "elevation": world-space z of the point.
     * - stored scalar field: its value.
     * - missing field or out-of-range index: NaN.
     */
    float scalarValue(const QString& field, size_t index) const;

private:
    friend class PointCloudBuilder;
    struct Private;
    std::unique_ptr<Private> d;
};

/** Builder for immutable PointCloudData. All set* methods replace the corresponding field. */
class PointCloudBuilder {
public:
    PointCloudBuilder();
    explicit PointCloudBuilder(const PointCloudData& copyFrom);
    ~PointCloudBuilder();
    PointCloudBuilder(const PointCloudBuilder&) = delete;
    PointCloudBuilder& operator=(const PointCloudBuilder&) = delete;

    void setOrigin(const Vec3d& origin);
    Vec3d origin() const;

    /** Replaces local points; origin is unchanged. */
    void setPoints(std::vector<Vec3f> localPoints);
    /**
     * Replaces points from world coordinates.
     * recomputeOrigin == true: origin becomes the first world point (zero when empty),
     *   local = world - origin.
     * recomputeOrigin == false: local = world - current origin().
     */
    void setWorldPoints(const std::vector<Vec3d>& worldPoints, bool recomputeOrigin = true);
    /** Appends a point by converting world coordinates with the current origin. */
    void addWorldPoint(const Vec3d& worldPoint);

    void setNormals(std::vector<Vec3f> normals);
    void setColors(std::vector<Color3u8> colors);
    void setScalar(const QString& name, std::vector<float> values);
    void setLabels(const QString& name, std::vector<qint32> values,
                   const QMap<qint32, QString>& names = {});

    size_t pointCount() const;
    const std::vector<Vec3f>& points() const;
    const std::vector<Vec3f>& normals() const;
    const std::vector<Color3u8>& colors() const;
    QStringList scalarFields() const;
    const std::vector<float>& scalars(const QString& name) const;
    QStringList labelFields() const;
    const std::vector<qint32>& labels(const QString& name) const;
    QMap<qint32, QString> labelNames(const QString& field) const;

    /**
     * Validates: every present attribute has size == pointCount(); no non-finite point or
     * normal values; field names are non-empty. On failure returns false and sets *error.
     */
    bool validate(QString* error = nullptr) const;
    /** Returns nullptr on validation failure (sets *error). */
    PointCloudData::Ptr build(QString* error = nullptr) const;

private:
    struct Private;
    std::unique_ptr<Private> d;
};

/**
 * Returns a new cloud with worldTransform applied in world coordinates.
 * Fields are preserved; normals are rotated and normalized; origin becomes
 * worldTransform.mapPoint(input.origin()); local coordinates are linearly transformed.
 */
PointCloudData::Ptr transformPointCloud(const PointCloudData& input, const Mat4d& worldTransform);

} // namespace pcv
