#pragma once

#include "pcv/core/point_cloud.h"
#include "pcv/algorithms/registry.h"

#include <QtTest>

#include <cmath>
#include <vector>

namespace testutil {

using namespace pcv;
using namespace pcv::algo;

inline PointCloudData::Ptr buildCloud(const std::vector<Vec3d>& worldPoints, bool withColors = true,
                                      bool withFields = true, bool withNormals = false,
                                      const Vec3d& explicitOrigin = {},
                                      bool hasExplicitOrigin = false)
{
    PointCloudBuilder builder;
    if (hasExplicitOrigin) {
        builder.setOrigin(explicitOrigin);
        std::vector<Vec3f> local;
        local.reserve(worldPoints.size());
        for (const Vec3d& p : worldPoints) {
            local.push_back(Vec3f{static_cast<float>(p.x - explicitOrigin.x),
                                  static_cast<float>(p.y - explicitOrigin.y),
                                  static_cast<float>(p.z - explicitOrigin.z)});
        }
        builder.setPoints(std::move(local));
    } else {
        builder.setWorldPoints(worldPoints, true);
    }
    if (withColors) {
        std::vector<Color3u8> colors;
        colors.reserve(worldPoints.size());
        for (size_t i = 0; i < worldPoints.size(); ++i) {
            colors.push_back(Color3u8{static_cast<quint8>(i % 256),
                                      static_cast<quint8>((i * 7) % 256),
                                      static_cast<quint8>((i * 13) % 256)});
        }
        builder.setColors(std::move(colors));
    }
    if (withNormals) {
        std::vector<Vec3f> normals(worldPoints.size(), Vec3f{0.0f, 0.0f, 1.0f});
        builder.setNormals(std::move(normals));
    }
    if (withFields) {
        std::vector<float> intensity;
        std::vector<qint32> cls;
        intensity.reserve(worldPoints.size());
        cls.reserve(worldPoints.size());
        for (size_t i = 0; i < worldPoints.size(); ++i) {
            intensity.push_back(static_cast<float>(i));
            cls.push_back(static_cast<qint32>(i % 2 + 1));
        }
        builder.setScalar(QStringLiteral("intensity"), std::move(intensity));
        builder.setLabels(QStringLiteral("classification"), std::move(cls),
                          {{1, QStringLiteral("地面")}, {2, QStringLiteral("植被")}});
    }
    QString error;
    PointCloudData::Ptr data = builder.build(&error);
    if (!data)
        qFatal("cloud build failed: %s", qPrintable(error));
    return data;
}

inline std::vector<Vec3d> planeGrid(int nx, int ny, double spacing, double z = 0.0, double x0 = 0.0,
                                    double y0 = 0.0)
{
    std::vector<Vec3d> pts;
    pts.reserve(static_cast<size_t>(nx * ny));
    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            pts.push_back({x0 + i * spacing, y0 + j * spacing, z});
        }
    }
    return pts;
}

inline QVariantMap makeParams(std::initializer_list<std::pair<QString, QVariant>> items)
{
    QVariantMap map;
    for (const auto& item : items)
        map.insert(item.first, item.second);
    return map;
}

inline AlgorithmResult runAlgorithm(const QString& id, const QVariantMap& params,
                                    const PointCloudData::Ptr& input,
                                    const PointCloudData::Ptr& target = nullptr)
{
    AlgorithmRequest request;
    request.inputLayer = 1;
    request.targetLayer = target ? 2 : kInvalidLayerId;
    request.params = params;
    return AlgorithmRegistry::instance().execute(id, request, input, target);
}

inline bool near(double a, double b, double eps = 1e-3)
{
    return std::abs(a - b) <= eps;
}

inline bool nearPoint(const Vec3d& p, double x, double y, double z, double eps = 1e-3)
{
    return near(p.x, x, eps) && near(p.y, y, eps) && near(p.z, z, eps);
}

} // namespace testutil
