#pragma once

#include "pcv/core/point_cloud.h"

#include <QString>
#include <QStringList>
#include <vector>

namespace pcv::io {

enum class FileFormat {
    Unknown,
    Pcd,
    Ply,
    Xyz,
    Csv,
    Las,
    Laz,
};

/** Case-insensitive suffix based format detection (.xyz/.txt -> Xyz, .las -> Las, ...). */
FileFormat formatFromPath(const QString& path);
QString formatName(FileFormat format);
/** Dialog filters, e.g. "点云文件 (*.pcd *.ply *.csv *.txt *.xyz *.las *.laz);;所有文件 (*)". */
QStringList importNameFilters();
QStringList exportNameFilters();

struct CsvPreview {
    QString delimiter = QStringLiteral(",");
    bool hasHeader = false;
    /** Column display names: header names when hasHeader, otherwise "列 1", "列 2", ... */
    QStringList columns;
    int sampleRowCount = 0;
};

struct CsvColumnMapping {
    QString delimiter = QStringLiteral(",");
    bool hasHeader = true;
    int xColumn = -1;
    int yColumn = -1;
    int zColumn = -1;
    int redColumn = -1;
    int greenColumn = -1;
    int blueColumn = -1;
    int intensityColumn = -1;
    int classificationColumn = -1;
};

struct LoadOptions {
    /** Used for Csv and Xyz/Txt files. If xColumn < 0 the loader auto-detects columns
     *  (header names first, otherwise first three numeric columns). */
    CsvColumnMapping csv;
};

struct LoadResult {
    PointCloudData::Ptr data;
    QString error;
    bool canceled = false;

    bool ok() const { return data != nullptr && error.isEmpty() && !canceled; }
};

/**
 * Shared IO contract:
 * - Pure library: no dialogs, widgets or UI calls.
 * - Error strings are non-empty, human-readable Chinese messages (may include filename/line).
 * - progress: fraction in [0, 1] plus stage text, called from the calling thread.
 * - cancel: polled regularly; when it returns true the operation stops and sets canceled=true.
 * - Imported coordinates are world coordinates; PointCloudBuilder::setWorldPoints handles
 *   double precision -> local float + origin.
 * - CSV/Xyz loader field conventions: mapped intensity -> scalar "intensity";
 *   mapped classification -> label field "classification".
 * - Supported save formats: Pcd, Ply, Xyz/Txt, Csv, Las, Laz.
 */
class CloudIO {
public:
    /** Reads header/first rows of a delimited text file for the column mapping dialog. */
    static CsvPreview previewCsv(const QString& path, QString* error = nullptr);

    static LoadResult load(const QString& path, const LoadOptions& options = {},
                           const ProgressCallback& progress = {},
                           const CancelCallback& cancel = {});
    static bool save(const QString& path, const PointCloudData& data, QString* error = nullptr,
                     const ProgressCallback& progress = {},
                     const CancelCallback& cancel = {});
};

} // namespace pcv::io
