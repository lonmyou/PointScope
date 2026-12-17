#include "io_internal.h"

#ifndef LASZIP_API_VERSION
#define LASZIP_API_VERSION
#endif
#include <laszip/laszip_api.h>

#include <QByteArray>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QMap>
#include <QUuid>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

namespace pcv::io::detail {
namespace {

struct LasReaderGuard {
    laszip_POINTER handle = nullptr;
    bool opened = false;

    ~LasReaderGuard()
    {
        if (handle) {
            if (opened)
                laszip_close_reader(handle);
            laszip_destroy(handle);
        }
    }
};

QString lasErrorString(laszip_POINTER handle, const QString& fallback)
{
    if (handle) {
        laszip_CHAR* msg = nullptr;
        if (laszip_get_error(handle, &msg) == 0 && msg && msg[0] != '\0')
            return QString::fromUtf8(msg);
    }
    return fallback;
}

const QMap<qint32, QString>& lasLabelNames()
{
    static const QMap<qint32, QString> names = {
        {1, QStringLiteral("未分类")}, {2, QStringLiteral("地面")},
        {3, QStringLiteral("低植被")}, {4, QStringLiteral("中植被")},
        {5, QStringLiteral("高植被")}, {6, QStringLiteral("建筑")},
        {7, QStringLiteral("低点/噪声")}, {9, QStringLiteral("水体")},
        {17, QStringLiteral("桥梁")},
    };
    return names;
}

inline quint8 colorFrom16(quint16 v)
{
    const quint32 r = (static_cast<quint32>(v) + 128u) / 257u;
    return static_cast<quint8>(std::min<quint32>(255u, r));
}

/** liblaszip_api.so is a thin loader that resolves liblaszip.so on demand. */
bool ensureLaszipLoaded()
{
    static const bool loaded = (laszip_load_dll() == 0);
    return loaded;
}

} // namespace

LoadResult loadLas(const QString& path, const ProgressCallback& progress,
                   const CancelCallback& cancel)
{
    Reporter rep(progress, cancel);
    if (rep.canceled())
        return {nullptr, QString(), true};
    rep.report(0.0f, QStringLiteral("读取 LAS/LAZ 文件"));

    // Validate the fixed LAS header eagerly so unsupported versions / point
    // formats always yield clear Chinese messages.
    {
        QFile rawFile(path);
        if (!rawFile.open(QIODevice::ReadOnly)) {
            return {nullptr,
                    QStringLiteral("无法打开 LAS/LAZ 文件：%1（%2）")
                        .arg(path, rawFile.errorString()),
                    false};
        }
        const QByteArray rawHeader = rawFile.read(111);
        if (rawHeader.size() < 111) {
            return {nullptr, QStringLiteral("LAS 文件头部不完整（文件过小）：%1").arg(path), false};
        }
        if (!rawHeader.startsWith("LASF")) {
            return {nullptr, QStringLiteral("不是有效的 LAS 文件（缺少 LASF 标识）：%1").arg(path),
                    false};
        }
        const int major = static_cast<unsigned char>(rawHeader.at(24));
        const int minor = static_cast<unsigned char>(rawHeader.at(25));
        if (major != 1) {
            return {nullptr,
                    QStringLiteral("不支持的 LAS 版本：%1.%2（仅支持 LAS 1.x，文件：%3）")
                        .arg(major)
                        .arg(minor)
                        .arg(path),
                    false};
        }
        const int formatByte = static_cast<unsigned char>(rawHeader.at(104));
        const int rawFormat = formatByte & 0x3F;
        if (rawFormat > 3) {
            return {nullptr,
                    QStringLiteral("不支持的点格式（仅支持 0–3）：%1（文件：%2）")
                        .arg(rawFormat)
                        .arg(path),
                    false};
        }
    }

    if (!ensureLaszipLoaded()) {
        return {nullptr, QStringLiteral("初始化 LASzip 库失败（无法加载 liblaszip.so，文件：%1）")
                             .arg(path),
                false};
    }

    LasReaderGuard guard;
    if (laszip_create(&guard.handle) != 0 || guard.handle == nullptr) {
        return {nullptr, QStringLiteral("初始化 LASzip 读取器失败（%1）").arg(path), false};
    }

    const QByteArray pathBytes = path.toUtf8();
    laszip_BOOL isCompressed = 0;
    if (laszip_open_reader(guard.handle, pathBytes.constData(), &isCompressed) != 0) {
        return {nullptr,
                QStringLiteral("无法打开 LAS/LAZ 文件：%1（%2）")
                    .arg(path, lasErrorString(guard.handle, QStringLiteral("文件损坏或格式不受支持"))),
                false};
    }
    guard.opened = true;

    laszip_header_struct* header = nullptr;
    if (laszip_get_header_pointer(guard.handle, &header) != 0 || header == nullptr) {
        return {nullptr,
                QStringLiteral("读取 LAS/LAZ 文件头失败：%1（%2）")
                    .arg(path, lasErrorString(guard.handle, QStringLiteral("头部无效"))),
                false};
    }

    const int major = static_cast<int>(header->version_major);
    const int minor = static_cast<int>(header->version_minor);
    if (major != 1 || minor > 5) {
        return {nullptr,
                QStringLiteral("不支持的 LAS 版本：%1.%2（仅支持 LAS 1.x，文件：%3）")
                    .arg(major)
                    .arg(minor)
                    .arg(path),
                false};
    }

    const int pointFormat = static_cast<int>(header->point_data_format & 0x3F);
    if (pointFormat > 3) {
        return {nullptr,
                QStringLiteral("不支持的点格式（仅支持 0–3）：%1（文件：%2）")
                    .arg(pointFormat)
                    .arg(path),
                false};
    }

    if (!std::isfinite(header->x_scale_factor) || header->x_scale_factor == 0.0 ||
        !std::isfinite(header->y_scale_factor) || header->y_scale_factor == 0.0 ||
        !std::isfinite(header->z_scale_factor) || header->z_scale_factor == 0.0) {
        return {nullptr, QStringLiteral("LAS 文件坐标比例因子无效（不能为 0）：%1").arg(path),
                false};
    }
    if (!std::isfinite(header->x_offset) || !std::isfinite(header->y_offset) ||
        !std::isfinite(header->z_offset)) {
        return {nullptr, QStringLiteral("LAS 文件坐标偏移量无效：%1").arg(path), false};
    }

    // Note: laszip_get_point_count() returns the *current read cursor* rather
    // than the total number of points, so read the totals from the header.
    laszip_I64 pointCount = static_cast<laszip_I64>(header->number_of_point_records);
    if (pointCount == 0 && (major > 1 || minor >= 4) &&
        header->extended_number_of_point_records > 0) {
        pointCount = static_cast<laszip_I64>(header->extended_number_of_point_records);
    }
    if (pointCount < 0) {
        return {nullptr, QStringLiteral("LAS 文件点数无效：%1").arg(path), false};
    }
    if (static_cast<quint64>(pointCount) > kMaxPoints) {
        return {nullptr,
                QStringLiteral("LAS 文件点数（%1）超过上限 %2：%3")
                    .arg(pointCount)
                    .arg(kMaxPoints)
                    .arg(path),
                false};
    }

    laszip_point_struct* point = nullptr;
    if (laszip_get_point_pointer(guard.handle, &point) != 0 || point == nullptr) {
        return {nullptr,
                QStringLiteral("获取 LAS 点数据指针失败：%1（%2）")
                    .arg(path, lasErrorString(guard.handle, QStringLiteral("内部错误"))),
                false};
    }

    const bool hasRgb = (pointFormat == 2 || pointFormat == 3);
    const quint64 reserveEstimate =
        static_cast<quint64>(std::min<laszip_I64>(pointCount, 1000000));
    std::vector<Vec3d> worldPoints;
    std::vector<Color3u8> colors;
    std::vector<float> intensities;
    std::vector<qint32> classifications;
    worldPoints.reserve(static_cast<size_t>(reserveEstimate));
    intensities.reserve(static_cast<size_t>(reserveEstimate));
    classifications.reserve(static_cast<size_t>(reserveEstimate));
    if (hasRgb)
        colors.reserve(static_cast<size_t>(reserveEstimate));

    const double sx = header->x_scale_factor;
    const double sy = header->y_scale_factor;
    const double sz = header->z_scale_factor;
    const double ox = header->x_offset;
    const double oy = header->y_offset;
    const double oz = header->z_offset;

    for (laszip_I64 i = 0; i < pointCount; ++i) {
        if (rep.canceled())
            return {nullptr, QString(), true};
        if ((i & 0xFFF) == 0 && pointCount > 0) {
            const float frac =
                0.05f +
                0.9f * static_cast<float>(static_cast<double>(i) /
                                          static_cast<double>(pointCount));
            rep.report(frac, QStringLiteral("读取 LAS 点数据"));
        }
        if (laszip_read_point(guard.handle) != 0) {
            return {nullptr,
                    QStringLiteral("读取 LAS 点数据失败（第 %1 个点）：%2（%3）")
                        .arg(i + 1)
                        .arg(lasErrorString(guard.handle, QStringLiteral("数据损坏")), path),
                    false};
        }
        const double wx = static_cast<double>(point->X) * sx + ox;
        const double wy = static_cast<double>(point->Y) * sy + oy;
        const double wz = static_cast<double>(point->Z) * sz + oz;
        if (!std::isfinite(wx) || !std::isfinite(wy) || !std::isfinite(wz)) {
            return {nullptr,
                    QStringLiteral("LAS 第 %1 个点的坐标包含非有限值：%2").arg(i + 1).arg(path),
                    false};
        }
        worldPoints.push_back({wx, wy, wz});
        intensities.push_back(static_cast<float>(point->intensity));
        classifications.push_back(static_cast<qint32>(point->classification & 0x1F));
        if (hasRgb) {
            colors.push_back({colorFrom16(point->rgb[0]), colorFrom16(point->rgb[1]),
                              colorFrom16(point->rgb[2])});
        }
    }

    if (rep.canceled())
        return {nullptr, QString(), true};

    PointCloudBuilder builder;
    builder.setWorldPoints(worldPoints, true);
    if (hasRgb)
        builder.setColors(colors);
    builder.setScalar(QStringLiteral("intensity"), intensities);
    builder.setLabels(QStringLiteral("classification"), classifications, lasLabelNames());

    QString err;
    PointCloudData::Ptr data = builder.build(&err);
    if (!data) {
        if (err.isEmpty())
            err = QStringLiteral("构建点云数据失败");
        return {nullptr, QStringLiteral("LAS/LAZ 文件 %1：%2").arg(path, err), false};
    }
    rep.report(1.0f, QStringLiteral("读取完成"));
    return {data, QString(), false};
}

bool saveLas(const QString& path, const PointCloudData& data, bool compress, QString* error,
             const ProgressCallback& progress, const CancelCallback& cancel)
{
    Reporter rep(progress, cancel);
    if (rep.canceled()) {
        setError(error, QStringLiteral("已取消"));
        return false;
    }
    rep.report(0.0f, compress ? QStringLiteral("写入 LAZ 文件") : QStringLiteral("写入 LAS 文件"));

    const QFileInfo fi(path);
    if (!fi.absoluteDir().exists()) {
        setError(error, QStringLiteral("目标目录不存在：%1").arg(fi.absolutePath()));
        return false;
    }

    const size_t n = data.size();
    if (static_cast<quint64>(n) > kMaxPoints) {
        setError(error, QStringLiteral("点数超过上限 %1").arg(kMaxPoints));
        return false;
    }

    const bool hasColors = data.hasColors() && data.colors().size() == n && n > 0;
    const std::vector<float>* intensityVec = nullptr;
    if (data.hasScalar(QStringLiteral("intensity"))) {
        const std::vector<float>& v = data.scalars(QStringLiteral("intensity"));
        if (v.size() == n)
            intensityVec = &v;
    }
    const std::vector<qint32>* classVec = nullptr;
    if (data.hasLabels(QStringLiteral("classification"))) {
        const std::vector<qint32>& v = data.labels(QStringLiteral("classification"));
        if (v.size() == n)
            classVec = &v;
    }

    const Vec3d origin = data.origin();
    const std::vector<Vec3f>& pts = data.points();

    Vec3d offset{0.0, 0.0, 0.0};
    Bounds bounds;
    if (n > 0) {
        offset = {origin.x + static_cast<double>(pts[0].x),
                  origin.y + static_cast<double>(pts[0].y),
                  origin.z + static_cast<double>(pts[0].z)};
        bounds.min = offset;
        bounds.max = offset;
        bounds.valid = true;
        for (size_t i = 1; i < n; ++i) {
            if ((i & 0xFFFFu) == 0 && rep.canceled()) {
                setError(error, QStringLiteral("已取消"));
                return false;
            }
            const double wx = origin.x + static_cast<double>(pts[i].x);
            const double wy = origin.y + static_cast<double>(pts[i].y);
            const double wz = origin.z + static_cast<double>(pts[i].z);
            if (!std::isfinite(wx) || !std::isfinite(wy) || !std::isfinite(wz)) {
                setError(error, QStringLiteral("第 %1 个点的坐标包含非有限值").arg(i + 1));
                return false;
            }
            bounds.min.x = std::min(bounds.min.x, wx);
            bounds.min.y = std::min(bounds.min.y, wy);
            bounds.min.z = std::min(bounds.min.z, wz);
            bounds.max.x = std::max(bounds.max.x, wx);
            bounds.max.y = std::max(bounds.max.y, wy);
            bounds.max.z = std::max(bounds.max.z, wz);
        }
    }

    const int pointFormat = hasColors ? 3 : 1;
    const int recordLength = hasColors ? 34 : 28;

    if (!ensureLaszipLoaded()) {
        setError(error, QStringLiteral("初始化 LASzip 库失败（无法加载 liblaszip.so）"));
        return false;
    }

    laszip_POINTER writer = nullptr;
    if (laszip_create(&writer) != 0 || writer == nullptr) {
        setError(error, QStringLiteral("初始化 LASzip 写入器失败"));
        return false;
    }
    auto destroyWriter = [&]() {
        if (writer) {
            laszip_destroy(writer);
            writer = nullptr;
        }
    };

    QString tempPath = fi.absolutePath() + QLatin1Char('/') +
                       QStringLiteral(".%1.tmp-%2")
                           .arg(fi.fileName(),
                                QUuid::createUuid().toString(QUuid::WithoutBraces));
    const QByteArray tempBytes = tempPath.toUtf8();
    bool writerOpened = false;

    auto cleanupFailure = [&](const QString& message) {
        if (writer) {
            if (writerOpened) {
                laszip_close_writer(writer);
                writerOpened = false;
            }
            destroyWriter();
        }
        if (QFile::exists(tempPath))
            QFile::remove(tempPath);
        setError(error, message);
        return false;
    };

    laszip_header_struct header{};
    header.version_major = 1;
    header.version_minor = 2;
    std::strncpy(header.system_identifier, "PCViewer", 31);
    std::strncpy(header.generating_software, "PCViewer", 31);
    header.header_size = 227;
    header.offset_to_point_data = 227;
    header.point_data_format = static_cast<laszip_U8>(pointFormat);
    header.point_data_record_length = static_cast<laszip_U16>(recordLength);
    header.number_of_point_records = static_cast<laszip_U32>(n);
    header.x_scale_factor = 0.001;
    header.y_scale_factor = 0.001;
    header.z_scale_factor = 0.001;
    header.x_offset = offset.x;
    header.y_offset = offset.y;
    header.z_offset = offset.z;
    if (n > 0) {
        header.max_x = bounds.max.x;
        header.min_x = bounds.min.x;
        header.max_y = bounds.max.y;
        header.min_y = bounds.min.y;
        header.max_z = bounds.max.z;
        header.min_z = bounds.min.z;
    } else {
        header.max_x = header.min_x = 0.0;
        header.max_y = header.min_y = 0.0;
        header.max_z = header.min_z = 0.0;
    }

    if (laszip_set_header(writer, &header) != 0) {
        const QString msg = lasErrorString(writer, QStringLiteral("头部信息无效"));
        destroyWriter();
        setError(error, QStringLiteral("设置 LAS 文件头失败：%1").arg(msg));
        return false;
    }

    if (laszip_open_writer(writer, tempBytes.constData(), compress ? 1 : 0) != 0) {
        const QString msg = lasErrorString(writer, QStringLiteral("无法创建文件"));
        destroyWriter();
        if (QFile::exists(tempPath))
            QFile::remove(tempPath);
        setError(error,
                 QStringLiteral("无法写入 %1 文件：%2（%3）")
                     .arg(compress ? QStringLiteral("LAZ") : QStringLiteral("LAS"), path, msg));
        return false;
    }
    writerOpened = true;

    laszip_point_struct* point = nullptr;
    if (laszip_get_point_pointer(writer, &point) != 0 || point == nullptr) {
        const QString msg = lasErrorString(writer, QStringLiteral("内部错误"));
        return cleanupFailure(QStringLiteral("获取 LAS 写入点数据指针失败：%1").arg(msg));
    }

    const std::vector<Color3u8>* colors = hasColors ? &data.colors() : nullptr;

    for (size_t i = 0; i < n; ++i) {
        if (rep.canceled())
            return cleanupFailure(QStringLiteral("已取消"));
        if ((i & 0xFFFu) == 0 && n > 0) {
            const float frac =
                0.05f +
                0.9f * static_cast<float>(static_cast<double>(i) / static_cast<double>(n));
            rep.report(frac, compress ? QStringLiteral("压缩写入 LAZ 数据")
                                      : QStringLiteral("写入 LAS 数据"));
        }
        const Vec3f& p = pts[i];
        const double wx = origin.x + static_cast<double>(p.x);
        const double wy = origin.y + static_cast<double>(p.y);
        const double wz = origin.z + static_cast<double>(p.z);

        auto quantize = [&](double world, double off, int axis, qint64* out) -> bool {
            const double scaled = (world - off) / 0.001;
            constexpr double kGuard = 2147483649.0;
            if (!std::isfinite(scaled) || scaled <= -kGuard || scaled >= kGuard) {
                setError(error,
                         QStringLiteral("坐标超出 LAS 格式可表示范围（点 %1，轴 %2）")
                             .arg(i + 1)
                             .arg(axis == 0 ? QStringLiteral("X")
                                            : axis == 1 ? QStringLiteral("Y")
                                                        : QStringLiteral("Z")));
                return false;
            }
            const qint64 q = static_cast<qint64>(std::llround(scaled));
            if (q < std::numeric_limits<qint32>::min() ||
                q > std::numeric_limits<qint32>::max()) {
                setError(error,
                         QStringLiteral("坐标超出 LAS 格式可表示范围（点 %1，轴 %2）")
                             .arg(i + 1)
                             .arg(axis == 0 ? QStringLiteral("X")
                                            : axis == 1 ? QStringLiteral("Y")
                                                        : QStringLiteral("Z")));
                return false;
            }
            *out = q;
            return true;
        };

        qint64 qx = 0, qy = 0, qz = 0;
        if (!quantize(wx, offset.x, 0, &qx) || !quantize(wy, offset.y, 1, &qy) ||
            !quantize(wz, offset.z, 2, &qz)) {
            return cleanupFailure(error && !error->isEmpty()
                                      ? *error
                                      : QStringLiteral("坐标超出 LAS 格式可表示范围"));
        }

        int intensity = 0;
        if (intensityVec) {
            const float v = (*intensityVec)[i];
            if (std::isfinite(v)) {
                const double c = clampDouble(static_cast<double>(v), 0.0, 65535.0);
                intensity = static_cast<int>(std::floor(c + 0.5));
                intensity = std::clamp(intensity, 0, 65535);
            }
        }
        int classification = 0;
        if (classVec)
            classification = std::clamp<int>(static_cast<int>((*classVec)[i]), 0, 31);

        point->X = static_cast<laszip_I32>(qx);
        point->Y = static_cast<laszip_I32>(qy);
        point->Z = static_cast<laszip_I32>(qz);
        point->intensity = static_cast<laszip_U16>(intensity);
        point->return_number = 1;
        point->number_of_returns = 1;
        point->scan_direction_flag = 0;
        point->edge_of_flight_line = 0;
        point->classification = static_cast<laszip_U8>(classification);
        point->synthetic_flag = 0;
        point->keypoint_flag = 0;
        point->withheld_flag = 0;
        point->scan_angle_rank = 0;
        point->user_data = 0;
        point->point_source_ID = 0;
        point->extended_scan_angle = 0;
        point->extended_point_type = 0;
        point->extended_scanner_channel = 0;
        point->extended_classification_flags = 0;
        point->extended_classification = 0;
        point->extended_return_number = 0;
        point->extended_number_of_returns = 0;
        point->gps_time = 0.0;
        point->rgb[0] = 0;
        point->rgb[1] = 0;
        point->rgb[2] = 0;
        point->rgb[3] = 0;
        if (hasColors) {
            const Color3u8& c = (*colors)[i];
            point->rgb[0] = static_cast<laszip_U16>(static_cast<quint32>(c.r) * 257u);
            point->rgb[1] = static_cast<laszip_U16>(static_cast<quint32>(c.g) * 257u);
            point->rgb[2] = static_cast<laszip_U16>(static_cast<quint32>(c.b) * 257u);
        }

        if (laszip_write_point(writer) != 0) {
            const QString msg = lasErrorString(writer, QStringLiteral("写入失败"));
            return cleanupFailure(QStringLiteral("写入 %1 文件失败（第 %2 个点）：%3")
                                      .arg(compress ? QStringLiteral("LAZ") : QStringLiteral("LAS"))
                                      .arg(i + 1)
                                      .arg(msg));
        }
    }

    if (rep.canceled())
        return cleanupFailure(QStringLiteral("已取消"));

    if (laszip_close_writer(writer) != 0) {
        const QString msg = lasErrorString(writer, QStringLiteral("关闭文件失败"));
        return cleanupFailure(QStringLiteral("关闭 %1 文件失败：%2（%3）")
                                  .arg(compress ? QStringLiteral("LAZ") : QStringLiteral("LAS"),
                                       path, msg));
    }
    writerOpened = false;
    destroyWriter();

    const QByteArray finalBytes = path.toUtf8();
    if (std::rename(tempBytes.constData(), finalBytes.constData()) != 0) {
        if (QFile::exists(tempPath))
            QFile::remove(tempPath);
        setError(error, QStringLiteral("无法保存 %1 文件（重命名临时文件失败）：%2")
                            .arg(compress ? QStringLiteral("LAZ") : QStringLiteral("LAS"), path));
        return false;
    }

    rep.report(1.0f, QStringLiteral("写入完成"));
    return true;
}

} // namespace pcv::io::detail
