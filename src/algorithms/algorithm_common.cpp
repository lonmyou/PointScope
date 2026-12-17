#include "algorithm_common.h"

#include "pcv/core/point_cloud.h"

#include <QMetaType>

#include <algorithm>

namespace pcv::algo::detail {

bool isCanceled(const CancelCallback& cancel)
{
    return cancel && cancel();
}

void reportProgress(const ProgressCallback& progress, float fraction, const QString& stage)
{
    if (!progress)
        return;
    if (!(fraction >= 0.0f))
        fraction = 0.0f;
    if (fraction > 1.0f)
        fraction = 1.0f;
    progress(fraction, stage);
}

QString fixed6(double value)
{
    return QString::number(value, 'f', 6);
}

PointCloudData::Ptr buildEmptyCloud(const PointCloudData& input, QString* error)
{
    PointCloudBuilder builder;
    builder.setOrigin(input.origin());
    return builder.build(error);
}

PointCloudData::Ptr buildSubsetCloud(const PointCloudData& input, const std::vector<int>& indices,
                                     const QList<LabelOverride>& overrides, QString* error)
{
    if (indices.empty())
        return buildEmptyCloud(input, error);

    const size_t inputSize = input.size();
    const size_t count = indices.size();

    PointCloudBuilder builder;
    builder.setOrigin(input.origin());

    const std::vector<Vec3f>& sourcePoints = input.points();
    std::vector<Vec3f> points(count);
    for (size_t i = 0; i < count; ++i) {
        const size_t src = static_cast<size_t>(indices[i]);
        if (src >= inputSize) {
            if (error)
                *error = QStringLiteral("索引超出点云范围");
            return nullptr;
        }
        points[i] = sourcePoints[src];
    }
    builder.setPoints(std::move(points));

    if (input.hasNormals() && input.normals().size() == inputSize) {
        std::vector<Vec3f> normals(count);
        const std::vector<Vec3f>& source = input.normals();
        for (size_t i = 0; i < count; ++i)
            normals[i] = source[static_cast<size_t>(indices[i])];
        builder.setNormals(std::move(normals));
    }

    if (input.hasColors() && input.colors().size() == inputSize) {
        std::vector<Color3u8> colors(count);
        const std::vector<Color3u8>& source = input.colors();
        for (size_t i = 0; i < count; ++i)
            colors[i] = source[static_cast<size_t>(indices[i])];
        builder.setColors(std::move(colors));
    }

    const QStringList scalarFields = input.scalarFields();
    for (const QString& field : scalarFields) {
        const std::vector<float>& source = input.scalars(field);
        if (source.size() != inputSize)
            continue;
        std::vector<float> values(count);
        for (size_t i = 0; i < count; ++i)
            values[i] = source[static_cast<size_t>(indices[i])];
        builder.setScalar(field, std::move(values));
    }

    const QStringList inputLabelFields = input.labelFields();
    for (const QString& field : inputLabelFields) {
        const LabelOverride* override = nullptr;
        for (const LabelOverride& candidate : overrides) {
            if (candidate.name == field) {
                override = &candidate;
                break;
            }
        }
        if (override) {
            builder.setLabels(field, override->values, override->names);
            continue;
        }
        const std::vector<qint32>& source = input.labels(field);
        if (source.size() != inputSize)
            continue;
        std::vector<qint32> values(count);
        for (size_t i = 0; i < count; ++i)
            values[i] = source[static_cast<size_t>(indices[i])];
        builder.setLabels(field, std::move(values), input.labelNames(field));
    }

    for (const LabelOverride& override : overrides) {
        if (!inputLabelFields.contains(override.name))
            builder.setLabels(override.name, override.values, override.names);
    }

    return builder.build(error);
}

PointCloudData::Ptr buildSubsetCloud(const PointCloudData& input, const std::vector<int>& indices,
                                     QString* error)
{
    return buildSubsetCloud(input, indices, {}, error);
}

} // namespace pcv::algo::detail
