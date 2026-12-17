#pragma once

#include <QMetaType>
#include <QString>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>

namespace pcv {

using LayerId = quint64;
inline constexpr LayerId kInvalidLayerId = 0;

struct Vec3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Vec3f {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct Color3u8 {
    quint8 r = 255;
    quint8 g = 255;
    quint8 b = 255;
};

/** Axis-aligned bounding box in world coordinates. */
struct Bounds {
    Vec3d min;
    Vec3d max;
    bool valid = false;

    bool isValid() const { return valid; }

    Vec3d center() const
    {
        return {(min.x + max.x) * 0.5, (min.y + max.y) * 0.5, (min.z + max.z) * 0.5};
    }

    Vec3d extents() const
    {
        return {(max.x - min.x), (max.y - min.y), (max.z - min.z)};
    }

    double diagonal() const
    {
        if (!valid)
            return 0.0;
        const Vec3d e = extents();
        return std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z);
    }

    bool contains(const Vec3d& p) const
    {
        if (!valid)
            return false;
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y && p.z >= min.z &&
               p.z <= max.z;
    }

    bool operator==(const Bounds& o) const
    {
        return valid == o.valid && min.x == o.min.x && min.y == o.min.y && min.z == o.min.z &&
               max.x == o.max.x && max.y == o.max.y && max.z == o.max.z;
    }
};

/**
 * Column-major 4x4 double matrix compatible with Eigen and VTK conventions.
 * m[col * 4 + row]. A point is transformed as p' = M * p (with p.w = 1).
 */
struct Mat4d {
    std::array<double, 16> m;

    Mat4d()
        : m{1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0}
    {
    }

    explicit Mat4d(const std::array<double, 16>& columnMajor)
        : m(columnMajor)
    {
    }

    static Mat4d identity() { return Mat4d(); }

    double operator()(int row, int col) const { return m[static_cast<size_t>(col) * 4 + static_cast<size_t>(row)]; }

    double& operator()(int row, int col) { return m[static_cast<size_t>(col) * 4 + static_cast<size_t>(row)]; }

    Vec3d mapPoint(const Vec3d& p) const
    {
        return {m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12],
                m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13],
                m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14]};
    }

    Vec3d mapDirection(const Vec3d& v) const
    {
        return {m[0] * v.x + m[4] * v.y + m[8] * v.z, m[1] * v.x + m[5] * v.y + m[9] * v.z,
                m[2] * v.x + m[6] * v.y + m[10] * v.z};
    }

    Mat4d operator*(const Mat4d& rhs) const
    {
        Mat4d out;
        for (int col = 0; col < 4; ++col) {
            for (int row = 0; row < 4; ++row) {
                double sum = 0.0;
                for (int k = 0; k < 4; ++k)
                    sum += (*this)(row, k) * rhs(k, col);
                out(row, col) = sum;
            }
        }
        return out;
    }

    bool isApprox(const Mat4d& o, double eps = 1e-6) const
    {
        for (size_t i = 0; i < 16; ++i) {
            if (std::abs(m[i] - o.m[i]) > eps)
                return false;
        }
        return true;
    }

    Mat4d inverse(bool* ok = nullptr) const
    {
        double a[4][8] = {};
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                a[r][c] = (*this)(r, c);
                a[r][4 + c] = (r == c) ? 1.0 : 0.0;
            }
        }
        for (int col = 0; col < 4; ++col) {
            int pivot = col;
            for (int r = col + 1; r < 4; ++r) {
                if (std::abs(a[r][col]) > std::abs(a[pivot][col]))
                    pivot = r;
            }
            if (std::abs(a[pivot][col]) < 1e-15) {
                if (ok)
                    *ok = false;
                return Mat4d();
            }
            if (pivot != col) {
                for (int c = 0; c < 8; ++c)
                    std::swap(a[col][c], a[pivot][c]);
            }
            const double div = a[col][col];
            for (int c = 0; c < 8; ++c)
                a[col][c] /= div;
            for (int r = 0; r < 4; ++r) {
                if (r == col)
                    continue;
                const double factor = a[r][col];
                for (int c = 0; c < 8; ++c)
                    a[r][c] -= factor * a[col][c];
            }
        }
        Mat4d inv;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c)
                inv(r, c) = a[r][4 + c];
        }
        if (ok)
            *ok = true;
        return inv;
    }

    static Mat4d fromRowMajor(const std::array<double, 16>& rowMajor)
    {
        Mat4d out;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c)
                out(r, c) = rowMajor[static_cast<size_t>(r) * 4 + static_cast<size_t>(c)];
        }
        return out;
    }

    std::array<double, 16> toRowMajor() const
    {
        std::array<double, 16> out{};
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c)
                out[static_cast<size_t>(r) * 4 + static_cast<size_t>(c)] = (*this)(r, c);
        }
        return out;
    }
};

/** Long-running operations report progress as fraction in [0, 1] plus a human-readable stage. */
using ProgressCallback = std::function<void(float fraction, const QString& stage)>;
/** Returns true when the operation should abort as soon as practical. */
using CancelCallback = std::function<bool()>;

enum class LayerKind {
    Imported,
    Cropped,
    Filtered,
    Segmented,
    Registered,
    Derived,
};

inline QString layerKindDisplayName(LayerKind kind)
{
    switch (kind) {
    case LayerKind::Imported:
        return QStringLiteral("原始");
    case LayerKind::Cropped:
        return QStringLiteral("裁剪");
    case LayerKind::Filtered:
        return QStringLiteral("滤波");
    case LayerKind::Segmented:
        return QStringLiteral("分割");
    case LayerKind::Registered:
        return QStringLiteral("配准");
    case LayerKind::Derived:
        return QStringLiteral("派生");
    }
    return QStringLiteral("图层");
}

} // namespace pcv

Q_DECLARE_METATYPE(pcv::Bounds)
Q_DECLARE_METATYPE(pcv::Mat4d)
