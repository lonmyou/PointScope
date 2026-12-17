#include "pcv/core/point_cloud.h"

#include <QHash>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace pcv {

namespace {

const std::vector<float>& emptyScalars()
{
    static const std::vector<float> kEmpty;
    return kEmpty;
}

const std::vector<qint32>& emptyLabels()
{
    static const std::vector<qint32> kEmpty;
    return kEmpty;
}

bool isFiniteVec(const Vec3f& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool isFiniteVec(const Vec3d& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

} // namespace

struct PointCloudData::Private {
    Vec3d origin;
    std::vector<Vec3f> points;
    std::vector<Vec3f> normals;
    std::vector<Color3u8> colors;
    QStringList scalarOrder;
    QHash<QString, std::vector<float>> scalarValues;
    QStringList labelOrder;
    QHash<QString, std::vector<qint32>> labelValues;
    QHash<QString, QMap<qint32, QString>> labelNameMap;
};

PointCloudData::PointCloudData()
    : d(std::make_unique<Private>())
{
}

PointCloudData::~PointCloudData() = default;

size_t PointCloudData::size() const
{
    return d->points.size();
}

bool PointCloudData::empty() const
{
    return d->points.empty();
}

const std::vector<Vec3f>& PointCloudData::points() const
{
    return d->points;
}

const std::vector<Vec3f>& PointCloudData::normals() const
{
    return d->normals;
}

const std::vector<Color3u8>& PointCloudData::colors() const
{
    return d->colors;
}

bool PointCloudData::hasNormals() const
{
    return !d->normals.empty();
}

bool PointCloudData::hasColors() const
{
    return !d->colors.empty();
}

Vec3d PointCloudData::origin() const
{
    return d->origin;
}

Vec3d PointCloudData::worldPoint(size_t index) const
{
    if (index >= d->points.size())
        return Vec3d{0.0, 0.0, 0.0};
    const Vec3f& p = d->points[index];
    return Vec3d{d->origin.x + static_cast<double>(p.x), d->origin.y + static_cast<double>(p.y),
                 d->origin.z + static_cast<double>(p.z)};
}

Bounds PointCloudData::bounds() const
{
    Bounds b;
    if (d->points.empty()) {
        b.valid = false;
        return b;
    }
    const Vec3d first = worldPoint(0);
    b.min = first;
    b.max = first;
    b.valid = true;
    for (size_t i = 1; i < d->points.size(); ++i) {
        const Vec3d p = worldPoint(i);
        b.min.x = std::min(b.min.x, p.x);
        b.min.y = std::min(b.min.y, p.y);
        b.min.z = std::min(b.min.z, p.z);
        b.max.x = std::max(b.max.x, p.x);
        b.max.y = std::max(b.max.y, p.y);
        b.max.z = std::max(b.max.z, p.z);
    }
    return b;
}

QStringList PointCloudData::scalarFields() const
{
    return d->scalarOrder;
}

QStringList PointCloudData::colorScalarFields() const
{
    QStringList out;
    out.append(QString::fromLatin1(kElevationField));
    for (const QString& name : d->scalarOrder) {
        if (isElevationField(name))
            continue;
        if (!out.contains(name))
            out.append(name);
    }
    return out;
}

bool PointCloudData::hasScalar(const QString& name) const
{
    return d->scalarValues.contains(name);
}

const std::vector<float>& PointCloudData::scalars(const QString& name) const
{
    const auto it = d->scalarValues.constFind(name);
    if (it == d->scalarValues.constEnd())
        return emptyScalars();
    return it.value();
}

QStringList PointCloudData::labelFields() const
{
    return d->labelOrder;
}

bool PointCloudData::hasLabels(const QString& name) const
{
    return d->labelValues.contains(name);
}

const std::vector<qint32>& PointCloudData::labels(const QString& name) const
{
    const auto it = d->labelValues.constFind(name);
    if (it == d->labelValues.constEnd())
        return emptyLabels();
    return it.value();
}

QMap<qint32, QString> PointCloudData::labelNames(const QString& field) const
{
    const auto it = d->labelNameMap.constFind(field);
    if (it == d->labelNameMap.constEnd())
        return QMap<qint32, QString>();
    return it.value();
}

QList<qint32> PointCloudData::uniqueLabels(const QString& field) const
{
    const auto it = d->labelValues.constFind(field);
    if (it == d->labelValues.constEnd())
        return QList<qint32>();
    std::vector<qint32> values = it.value();
    std::sort(values.begin(), values.end());
    values.erase(std::unique(values.begin(), values.end()), values.end());
    QList<qint32> out;
    out.reserve(static_cast<int>(values.size()));
    for (qint32 v : values)
        out.append(v);
    return out;
}

float PointCloudData::scalarValue(const QString& field, size_t index) const
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    if (index >= d->points.size())
        return nan;
    if (isElevationField(field)) {
        const Vec3f& p = d->points[index];
        return static_cast<float>(d->origin.z + static_cast<double>(p.z));
    }
    const auto it = d->scalarValues.constFind(field);
    if (it == d->scalarValues.constEnd())
        return nan;
    if (index >= it.value().size())
        return nan;
    return it.value()[index];
}

struct PointCloudBuilder::Private {
    Vec3d origin;
    std::vector<Vec3f> points;
    std::vector<Vec3f> normals;
    std::vector<Color3u8> colors;
    QStringList scalarOrder;
    QHash<QString, std::vector<float>> scalarValues;
    QStringList labelOrder;
    QHash<QString, std::vector<qint32>> labelValues;
    QHash<QString, QMap<qint32, QString>> labelNameMap;
};

PointCloudBuilder::PointCloudBuilder()
    : d(std::make_unique<Private>())
{
}

PointCloudBuilder::PointCloudBuilder(const PointCloudData& copyFrom)
    : d(std::make_unique<Private>())
{
    d->origin = copyFrom.d->origin;
    d->points = copyFrom.d->points;
    d->normals = copyFrom.d->normals;
    d->colors = copyFrom.d->colors;
    d->scalarOrder = copyFrom.d->scalarOrder;
    d->scalarValues = copyFrom.d->scalarValues;
    d->labelOrder = copyFrom.d->labelOrder;
    d->labelValues = copyFrom.d->labelValues;
    d->labelNameMap = copyFrom.d->labelNameMap;
}

PointCloudBuilder::~PointCloudBuilder() = default;

void PointCloudBuilder::setOrigin(const Vec3d& origin)
{
    d->origin = origin;
}

Vec3d PointCloudBuilder::origin() const
{
    return d->origin;
}

void PointCloudBuilder::setPoints(std::vector<Vec3f> localPoints)
{
    d->points = std::move(localPoints);
}

void PointCloudBuilder::setWorldPoints(const std::vector<Vec3d>& worldPoints, bool recomputeOrigin)
{
    if (recomputeOrigin) {
        if (worldPoints.empty()) {
            d->origin = Vec3d{0.0, 0.0, 0.0};
            d->points.clear();
            return;
        }
        d->origin = worldPoints.front();
    }
    const Vec3d org = d->origin;
    std::vector<Vec3f> local;
    local.reserve(worldPoints.size());
    for (const Vec3d& w : worldPoints) {
        local.push_back(Vec3f{static_cast<float>(w.x - org.x), static_cast<float>(w.y - org.y),
                              static_cast<float>(w.z - org.z)});
    }
    d->points = std::move(local);
}

void PointCloudBuilder::addWorldPoint(const Vec3d& worldPoint)
{
    const Vec3d org = d->origin;
    d->points.push_back(Vec3f{static_cast<float>(worldPoint.x - org.x),
                              static_cast<float>(worldPoint.y - org.y),
                              static_cast<float>(worldPoint.z - org.z)});
}

void PointCloudBuilder::setNormals(std::vector<Vec3f> normals)
{
    d->normals = std::move(normals);
}

void PointCloudBuilder::setColors(std::vector<Color3u8> colors)
{
    d->colors = std::move(colors);
}

void PointCloudBuilder::setScalar(const QString& name, std::vector<float> values)
{
    if (!d->scalarValues.contains(name))
        d->scalarOrder.append(name);
    d->scalarValues.insert(name, std::move(values));
}

void PointCloudBuilder::setLabels(const QString& name, std::vector<qint32> values,
                                  const QMap<qint32, QString>& names)
{
    if (!d->labelValues.contains(name))
        d->labelOrder.append(name);
    d->labelValues.insert(name, std::move(values));
    if (names.isEmpty())
        d->labelNameMap.remove(name);
    else
        d->labelNameMap.insert(name, names);
}

size_t PointCloudBuilder::pointCount() const
{
    return d->points.size();
}

const std::vector<Vec3f>& PointCloudBuilder::points() const
{
    return d->points;
}

const std::vector<Vec3f>& PointCloudBuilder::normals() const
{
    return d->normals;
}

const std::vector<Color3u8>& PointCloudBuilder::colors() const
{
    return d->colors;
}

QStringList PointCloudBuilder::scalarFields() const
{
    return d->scalarOrder;
}

const std::vector<float>& PointCloudBuilder::scalars(const QString& name) const
{
    const auto it = d->scalarValues.constFind(name);
    if (it == d->scalarValues.constEnd())
        return emptyScalars();
    return it.value();
}

QStringList PointCloudBuilder::labelFields() const
{
    return d->labelOrder;
}

const std::vector<qint32>& PointCloudBuilder::labels(const QString& name) const
{
    const auto it = d->labelValues.constFind(name);
    if (it == d->labelValues.constEnd())
        return emptyLabels();
    return it.value();
}

QMap<qint32, QString> PointCloudBuilder::labelNames(const QString& field) const
{
    return d->labelNameMap.value(field);
}

bool PointCloudBuilder::validate(QString* error) const
{
    auto fail = [error](const QString& msg) {
        if (error)
            *error = msg;
        return false;
    };

    const size_t n = d->points.size();
    if (!isFiniteVec(d->origin))
        return fail(QStringLiteral("原点包含非有限数值"));
    for (size_t i = 0; i < n; ++i) {
        if (!isFiniteVec(d->points[i]))
            return fail(QStringLiteral("点 %1 包含非有限坐标").arg(i));
    }
    if (!d->normals.empty()) {
        if (d->normals.size() != n)
            return fail(QStringLiteral("法线数量(%1)与点数(%2)不一致").arg(d->normals.size()).arg(n));
        for (size_t i = 0; i < d->normals.size(); ++i) {
            if (!isFiniteVec(d->normals[i]))
                return fail(QStringLiteral("法线 %1 包含非有限数值").arg(i));
        }
    }
    if (!d->colors.empty() && d->colors.size() != n)
        return fail(QStringLiteral("颜色数量(%1)与点数(%2)不一致").arg(d->colors.size()).arg(n));

    for (const QString& name : d->scalarOrder) {
        if (name.trimmed().isEmpty())
            return fail(QStringLiteral("标量字段名不能为空"));
    }
    for (const QString& name : d->labelOrder) {
        if (name.trimmed().isEmpty())
            return fail(QStringLiteral("标签字段名不能为空"));
    }
    for (auto it = d->scalarValues.constBegin(); it != d->scalarValues.constEnd(); ++it) {
        if (it.key().trimmed().isEmpty())
            return fail(QStringLiteral("标量字段名不能为空"));
        if (it.value().size() != n) {
            return fail(QStringLiteral("标量字段 \"%1\" 的数量(%2)与点数(%3)不一致")
                            .arg(it.key())
                            .arg(it.value().size())
                            .arg(n));
        }
    }
    for (auto it = d->labelValues.constBegin(); it != d->labelValues.constEnd(); ++it) {
        if (it.key().trimmed().isEmpty())
            return fail(QStringLiteral("标签字段名不能为空"));
        if (it.value().size() != n) {
            return fail(QStringLiteral("标签字段 \"%1\" 的数量(%2)与点数(%3)不一致")
                            .arg(it.key())
                            .arg(it.value().size())
                            .arg(n));
        }
    }

    if (error)
        error->clear();
    return true;
}

PointCloudData::Ptr PointCloudBuilder::build(QString* error) const
{
    if (!validate(error))
        return nullptr;
    auto cloud = std::make_shared<PointCloudData>();
    cloud->d->origin = d->origin;
    cloud->d->points = d->points;
    cloud->d->normals = d->normals;
    cloud->d->colors = d->colors;
    cloud->d->scalarOrder = d->scalarOrder;
    cloud->d->scalarValues = d->scalarValues;
    cloud->d->labelOrder = d->labelOrder;
    cloud->d->labelValues = d->labelValues;
    cloud->d->labelNameMap = d->labelNameMap;
    return cloud;
}

PointCloudData::Ptr transformPointCloud(const PointCloudData& input, const Mat4d& worldTransform)
{
    for (double v : worldTransform.m) {
        if (!std::isfinite(v))
            return nullptr;
    }

    const Vec3d newOrigin = worldTransform.mapPoint(input.origin());
    if (!isFiniteVec(newOrigin))
        return nullptr;

    PointCloudBuilder builder;
    builder.setOrigin(newOrigin);
    builder.setPoints(std::vector<Vec3f>());
    builder.setNormals(std::vector<Vec3f>());
    builder.setColors(std::vector<Color3u8>());

    const auto& srcPoints = input.points();
    std::vector<Vec3f> newPoints;
    newPoints.reserve(srcPoints.size());
    for (const Vec3f& p : srcPoints) {
        const Vec3d local = worldTransform.mapDirection(Vec3d{p.x, p.y, p.z});
        if (!isFiniteVec(local))
            return nullptr;
        newPoints.push_back(Vec3f{static_cast<float>(local.x), static_cast<float>(local.y),
                                  static_cast<float>(local.z)});
    }
    builder.setPoints(std::move(newPoints));

    if (input.hasNormals()) {
        const auto& srcNormals = input.normals();
        std::vector<Vec3f> newNormals;
        newNormals.reserve(srcNormals.size());
        for (const Vec3f& n : srcNormals) {
            const Vec3d dir = worldTransform.mapDirection(Vec3d{n.x, n.y, n.z});
            const double len = std::sqrt(dir.x * dir.x + dir.y * dir.y + dir.z * dir.z);
            if (!std::isfinite(len) || len <= 0.0) {
                newNormals.push_back(Vec3f{0.0f, 0.0f, 0.0f});
                continue;
            }
            const Vec3d unit{dir.x / len, dir.y / len, dir.z / len};
            if (!isFiniteVec(unit)) {
                newNormals.push_back(Vec3f{0.0f, 0.0f, 0.0f});
                continue;
            }
            newNormals.push_back(Vec3f{static_cast<float>(unit.x), static_cast<float>(unit.y),
                                       static_cast<float>(unit.z)});
        }
        builder.setNormals(std::move(newNormals));
    }
    if (input.hasColors())
        builder.setColors(input.colors());

    for (const QString& name : input.scalarFields())
        builder.setScalar(name, input.scalars(name));
    for (const QString& name : input.labelFields())
        builder.setLabels(name, input.labels(name), input.labelNames(name));

    return builder.build();
}

} // namespace pcv
