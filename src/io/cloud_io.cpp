#include "pcv/io/cloud_io.h"

#include "io_internal.h"

#include <QFileInfo>

#include <exception>
#include <new>

namespace pcv::io {

FileFormat formatFromPath(const QString& path)
{
    const QString suffix = QFileInfo(path).suffix().toLower();
    if (suffix == QLatin1String("pcd"))
        return FileFormat::Pcd;
    if (suffix == QLatin1String("ply"))
        return FileFormat::Ply;
    if (suffix == QLatin1String("xyz") || suffix == QLatin1String("txt"))
        return FileFormat::Xyz;
    if (suffix == QLatin1String("csv"))
        return FileFormat::Csv;
    if (suffix == QLatin1String("las"))
        return FileFormat::Las;
    if (suffix == QLatin1String("laz"))
        return FileFormat::Laz;
    return FileFormat::Unknown;
}

QString formatName(FileFormat format)
{
    switch (format) {
    case FileFormat::Pcd:
        return QStringLiteral("PCD");
    case FileFormat::Ply:
        return QStringLiteral("PLY");
    case FileFormat::Xyz:
        return QStringLiteral("XYZ/TXT");
    case FileFormat::Csv:
        return QStringLiteral("CSV");
    case FileFormat::Las:
        return QStringLiteral("LAS");
    case FileFormat::Laz:
        return QStringLiteral("LAZ");
    case FileFormat::Unknown:
        break;
    }
    return QStringLiteral("未知格式");
}

QStringList importNameFilters()
{
    return {
        QStringLiteral("点云文件 (*.pcd *.ply *.csv *.txt *.xyz *.las *.laz)"),
        QStringLiteral("PCD 点云 (*.pcd)"),
        QStringLiteral("PLY 点云 (*.ply)"),
        QStringLiteral("CSV 文件 (*.csv)"),
        QStringLiteral("XYZ/TXT 文本点云 (*.xyz *.txt)"),
        QStringLiteral("LAS 点云 (*.las)"),
        QStringLiteral("LAZ 压缩点云 (*.laz)"),
        QStringLiteral("所有文件 (*)"),
    };
}

QStringList exportNameFilters()
{
    return {
        QStringLiteral("PLY 点云 (*.ply)"),
        QStringLiteral("PCD 点云 (*.pcd)"),
        QStringLiteral("LAS 点云 (*.las)"),
        QStringLiteral("LAZ 压缩点云 (*.laz)"),
        QStringLiteral("CSV 文件 (*.csv)"),
        QStringLiteral("XYZ 文本点云 (*.xyz)"),
        QStringLiteral("TXT 文本点云 (*.txt)"),
        QStringLiteral("所有文件 (*)"),
    };
}

CsvPreview CloudIO::previewCsv(const QString& path, QString* error)
{
    if (error)
        error->clear();
    try {
        return detail::previewCsvImpl(path, error);
    } catch (const std::bad_alloc&) {
        detail::setError(error, QStringLiteral("读取 CSV 预览失败：内存不足"));
    } catch (const std::exception& e) {
        detail::setError(error, QStringLiteral("读取 CSV 预览失败：%1").arg(QString::fromLocal8Bit(e.what())));
    } catch (...) {
        detail::setError(error, QStringLiteral("读取 CSV 预览失败：未知错误"));
    }
    return {};
}

LoadResult CloudIO::load(const QString& path, const LoadOptions& options,
                         const ProgressCallback& progress, const CancelCallback& cancel)
{
    if (path.trimmed().isEmpty())
        return {nullptr, QStringLiteral("文件路径为空"), false};

    const FileFormat format = formatFromPath(path);
    if (format == FileFormat::Unknown) {
        return {nullptr,
                QStringLiteral("不支持的文件格式：%1（支持的格式：PCD、PLY、CSV、XYZ/TXT、LAS、LAZ）").arg(path),
                false};
    }

    if (cancel && cancel())
        return {nullptr, QString(), true};

    const QFileInfo info(path);
    if (!info.exists())
        return {nullptr, QStringLiteral("文件不存在：%1").arg(path), false};
    if (!info.isFile())
        return {nullptr, QStringLiteral("路径不是文件：%1").arg(path), false};
    if (!info.isReadable())
        return {nullptr, QStringLiteral("文件不可读：%1").arg(path), false};

    try {
        switch (format) {
        case FileFormat::Pcd:
            return detail::loadPcd(path, progress, cancel);
        case FileFormat::Ply:
            return detail::loadPly(path, progress, cancel);
        case FileFormat::Csv:
        case FileFormat::Xyz:
            return detail::loadDelimited(path, format, options, progress, cancel);
        case FileFormat::Las:
        case FileFormat::Laz:
            return detail::loadLas(path, progress, cancel);
        case FileFormat::Unknown:
            break;
        }
    } catch (const std::bad_alloc&) {
        return {nullptr, QStringLiteral("读取文件失败：内存不足（%1）").arg(path), false};
    } catch (const std::exception& e) {
        return {nullptr, QStringLiteral("读取文件失败：%1（%2）").arg(QString::fromLocal8Bit(e.what()), path),
                false};
    } catch (...) {
        return {nullptr, QStringLiteral("读取文件失败：未知错误（%1）").arg(path), false};
    }
    return {nullptr, QStringLiteral("不支持的文件格式：%1").arg(path), false};
}

bool CloudIO::save(const QString& path, const PointCloudData& data, QString* error,
                   const ProgressCallback& progress, const CancelCallback& cancel)
{
    if (error)
        error->clear();

    if (path.trimmed().isEmpty()) {
        detail::setError(error, QStringLiteral("保存路径为空"));
        return false;
    }

    const FileFormat format = formatFromPath(path);
    if (format == FileFormat::Unknown) {
        detail::setError(error,
                         QStringLiteral("不支持的导出格式：%1（可导出的格式：PCD、PLY、CSV、XYZ/TXT、LAS、LAZ）")
                             .arg(path));
        return false;
    }

    if (cancel && cancel()) {
        detail::setError(error, QStringLiteral("已取消"));
        return false;
    }

    try {
        switch (format) {
        case FileFormat::Pcd:
            return detail::savePcd(path, data, error, progress, cancel);
        case FileFormat::Ply:
            return detail::savePly(path, data, error, progress, cancel);
        case FileFormat::Csv:
            return detail::saveCsv(path, data, error, progress, cancel);
        case FileFormat::Xyz:
            return detail::saveXyz(path, data, error, progress, cancel);
        case FileFormat::Las:
            return detail::saveLas(path, data, false, error, progress, cancel);
        case FileFormat::Laz:
            return detail::saveLas(path, data, true, error, progress, cancel);
        case FileFormat::Unknown:
            break;
        }
    } catch (const std::bad_alloc&) {
        detail::setError(error, QStringLiteral("写入文件失败：内存不足（%1）").arg(path));
        return false;
    } catch (const std::exception& e) {
        detail::setError(error, QStringLiteral("写入文件失败：%1（%2）")
                                    .arg(QString::fromLocal8Bit(e.what()), path));
        return false;
    } catch (...) {
        detail::setError(error, QStringLiteral("写入文件失败：未知错误（%1）").arg(path));
        return false;
    }
    detail::setError(error, QStringLiteral("不支持的导出格式：%1").arg(path));
    return false;
}

} // namespace pcv::io
