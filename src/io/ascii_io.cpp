#include "io_internal.h"

#include <QByteArray>
#include <QFile>
#include <QHash>
#include <QRegularExpression>
#include <QSet>
#include <QStringList>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

namespace pcv::io::detail {
namespace {

QString normalizeDelimiter(const QString& raw)
{
    QString d = raw;
    if (d == QLatin1String("\\t") || d.toLower() == QLatin1String("tab"))
        d = QStringLiteral("\t");
    if (d.isEmpty())
        d = QStringLiteral(",");
    return d;
}

QString detectDelimiter(const QString& line)
{
    if (line.contains(QLatin1Char('\t')))
        return QStringLiteral("\t");
    if (line.contains(QLatin1Char(',')))
        return QStringLiteral(",");
    if (line.contains(QLatin1Char(';')))
        return QStringLiteral(";");
    return QStringLiteral(" ");
}

QStringList splitLine(const QString& line, const QString& delimiter)
{
    if (delimiter == QLatin1String(" ")) {
        const QString trimmed = line.trimmed();
        if (trimmed.isEmpty())
            return {};
        static const QRegularExpression wsRe(QStringLiteral("\\s+"));
        return trimmed.split(wsRe, Qt::SkipEmptyParts);
    }
    const QString trimmed = line.trimmed();
    if (trimmed.isEmpty())
        return {};
    QStringList parts = line.split(delimiter, Qt::KeepEmptyParts);
    for (QString& p : parts)
        p = p.trimmed();
    return parts;
}

bool isNumericToken(const QString& raw)
{
    const QString t = raw.trimmed();
    if (t.isEmpty())
        return false;
    return parseDoubleToken(t, nullptr);
}

bool readContentLine(QFile& file, int* lineNo, QString* out)
{
    while (!file.atEnd()) {
        const QByteArray raw = file.readLine();
        ++(*lineNo);
        QString line = QString::fromUtf8(raw);
        if (*lineNo == 1 && line.startsWith(QChar(0xFEFF)))
            line.remove(0, 1);
        line.remove(QLatin1Char('\r'));
        line.remove(QLatin1Char('\n'));
        const QString trimmed = line.trimmed();
        if (trimmed.isEmpty())
            continue;
        if (trimmed.startsWith(QLatin1Char('#')))
            continue;
        *out = line;
        return true;
    }
    return false;
}

quint8 clampColorValue(double v)
{
    if (!std::isfinite(v))
        return 0;
    const double r = std::floor(v + 0.5);
    if (r <= 0.0)
        return 0;
    if (r >= 255.0)
        return 255;
    return static_cast<quint8>(r);
}

qint32 clampLabelValue(double v)
{
    const double r = std::floor(v + 0.5);
    if (r <= static_cast<double>(std::numeric_limits<qint32>::min()))
        return std::numeric_limits<qint32>::min();
    if (r >= static_cast<double>(std::numeric_limits<qint32>::max()))
        return std::numeric_limits<qint32>::max();
    return static_cast<qint32>(r);
}

int findHeaderIndex(const QHash<QString, int>& map, std::initializer_list<const char*> names)
{
    for (const char* name : names) {
        const auto it = map.constFind(QString::fromLatin1(name));
        if (it != map.constEnd())
            return it.value();
    }
    return -1;
}

struct ColumnConfig {
    QString delimiter = QStringLiteral(",");
    bool hasHeader = false;
    int x = -1;
    int y = -1;
    int z = -1;
    int r = -1;
    int g = -1;
    int b = -1;
    int nx = -1;
    int ny = -1;
    int nz = -1;
    int intensity = -1;
    int classification = -1;

    bool colorsEnabled() const { return r >= 0 || g >= 0 || b >= 0; }
    bool normalsEnabled() const { return nx >= 0 && ny >= 0 && nz >= 0; }
};

bool saveDelimitedText(const QString& path, const PointCloudData& data, bool csv,
                       QString* error, const ProgressCallback& progress,
                       const CancelCallback& cancel)
{
    Reporter rep(progress, cancel);
    if (rep.canceled()) {
        setError(error, QStringLiteral("已取消"));
        return false;
    }
    rep.report(0.0f, csv ? QStringLiteral("写入 CSV 文件") : QStringLiteral("写入 XYZ 文本文件"));

    const size_t n = data.size();
    const bool hasNormals = data.hasNormals() && data.normals().size() == n && n > 0;
    const bool hasColors = data.hasColors() && data.colors().size() == n && n > 0;
    QStringList scalarNames;
    for (const QString& f : data.scalarFields()) {
        if (data.scalars(f).size() == n)
            scalarNames.push_back(f);
    }
    QStringList labelNames;
    for (const QString& f : data.labelFields()) {
        if (data.labels(f).size() == n)
            labelNames.push_back(f);
    }

    AtomicFileWriter out(path);
    if (!out.open()) {
        setError(error, QStringLiteral("无法写入文件：%1（%2）").arg(path, out.errorString()));
        return false;
    }

    if (csv) {
        QStringList headerCols;
        headerCols << QStringLiteral("x") << QStringLiteral("y") << QStringLiteral("z");
        if (hasNormals)
            headerCols << QStringLiteral("nx") << QStringLiteral("ny") << QStringLiteral("nz");
        if (hasColors)
            headerCols << QStringLiteral("r") << QStringLiteral("g") << QStringLiteral("b");
        headerCols << scalarNames << labelNames;
        const QByteArray headerBytes = (headerCols.join(QLatin1Char(',')) + QLatin1Char('\n')).toUtf8();
        if (!writeBytes(out.device(), headerBytes.constData(), headerBytes.size(), error)) {
            out.cancelWriting();
            return false;
        }
    }

    const Vec3d origin = data.origin();
    const std::vector<Vec3f>& pts = data.points();
    const std::vector<Vec3f>* normals = hasNormals ? &data.normals() : nullptr;
    const std::vector<Color3u8>* colors = hasColors ? &data.colors() : nullptr;
    std::vector<const std::vector<float>*> scalarVecs;
    for (const QString& f : scalarNames)
        scalarVecs.push_back(&data.scalars(f));
    std::vector<const std::vector<qint32>*> labelVecs;
    for (const QString& f : labelNames)
        labelVecs.push_back(&data.labels(f));

    QByteArray chunk;
    chunk.reserve(65536);
    auto flushChunk = [&]() -> bool {
        if (chunk.isEmpty())
            return true;
        if (!writeBytes(out.device(), chunk.constData(), chunk.size(), error))
            return false;
        chunk.clear();
        return true;
    };

    for (size_t i = 0; i < n; ++i) {
        if (rep.canceled()) {
            out.cancelWriting();
            setError(error, QStringLiteral("已取消"));
            return false;
        }
        const Vec3f& p = pts[i];
        const double wx = origin.x + static_cast<double>(p.x);
        const double wy = origin.y + static_cast<double>(p.y);
        const double wz = origin.z + static_cast<double>(p.z);

        chunk += QByteArray::number(wx, 'f', 6);
        chunk += csv ? ',' : ' ';
        chunk += QByteArray::number(wy, 'f', 6);
        chunk += csv ? ',' : ' ';
        chunk += QByteArray::number(wz, 'f', 6);

        if (csv) {
            if (hasNormals) {
                const Vec3f& nrm = (*normals)[i];
                chunk += ',';
                chunk += QByteArray::number(static_cast<double>(nrm.x), 'f', 6);
                chunk += ',';
                chunk += QByteArray::number(static_cast<double>(nrm.y), 'f', 6);
                chunk += ',';
                chunk += QByteArray::number(static_cast<double>(nrm.z), 'f', 6);
            }
            if (hasColors) {
                const Color3u8& c = (*colors)[i];
                chunk += ',';
                chunk += QByteArray::number(static_cast<int>(c.r));
                chunk += ',';
                chunk += QByteArray::number(static_cast<int>(c.g));
                chunk += ',';
                chunk += QByteArray::number(static_cast<int>(c.b));
            }
            for (const std::vector<float>* vec : scalarVecs) {
                const float v = i < vec->size() ? (*vec)[i] : 0.0f;
                chunk += ',';
                chunk += QByteArray::number(static_cast<double>(v), 'f', 6);
            }
            for (const std::vector<qint32>* vec : labelVecs) {
                const qint32 v = i < vec->size() ? (*vec)[i] : 0;
                chunk += ',';
                chunk += QByteArray::number(static_cast<qlonglong>(v));
            }
        }
        chunk += '\n';

        if (chunk.size() >= 65536) {
            if (!flushChunk()) {
                out.cancelWriting();
                return false;
            }
            if (n > 0) {
                const float frac = 0.05f + 0.9f * static_cast<float>(
                                                       static_cast<double>(i + 1) /
                                                       static_cast<double>(n));
                rep.report(frac, csv ? QStringLiteral("写入 CSV 数据")
                                     : QStringLiteral("写入 XYZ 数据"));
            }
        }
    }
    if (!flushChunk()) {
        out.cancelWriting();
        return false;
    }
    if (rep.canceled()) {
        out.cancelWriting();
        setError(error, QStringLiteral("已取消"));
        return false;
    }
    if (!out.commit()) {
        setError(error, QStringLiteral("无法写入文件：%1（%2）").arg(path, out.errorString()));
        return false;
    }
    rep.report(1.0f, QStringLiteral("写入完成"));
    return true;
}

} // namespace

CsvPreview previewCsvImpl(const QString& path, QString* error)
{
    CsvPreview preview;
    preview.delimiter = QStringLiteral(",");

    QFile file(path);
    if (path.trimmed().isEmpty() || !file.open(QIODevice::ReadOnly)) {
        setError(error, QStringLiteral("无法打开 CSV 文件：%1（%2）")
                            .arg(path, path.trimmed().isEmpty() ? QStringLiteral("路径为空")
                                                                : file.errorString()));
        return preview;
    }

    int lineNo = 0;
    QString firstLine;
    if (!readContentLine(file, &lineNo, &firstLine)) {
        if (error)
            error->clear();
        return preview;
    }

    preview.delimiter = detectDelimiter(firstLine);
    const QStringList firstTokens = splitLine(firstLine, preview.delimiter);

    bool hasHeader = false;
    for (const QString& token : firstTokens) {
        const QString t = token.trimmed();
        if (!t.isEmpty() && !isNumericToken(t)) {
            hasHeader = true;
            break;
        }
    }
    preview.hasHeader = hasHeader;

    if (hasHeader) {
        for (int i = 0; i < firstTokens.size(); ++i) {
            QString name = firstTokens.at(i).trimmed();
            if (name.isEmpty())
                name = QStringLiteral("列 %1").arg(i + 1);
            preview.columns.push_back(name);
        }
    } else {
        for (int i = 0; i < firstTokens.size(); ++i)
            preview.columns.push_back(QStringLiteral("列 %1").arg(i + 1));
    }

    int sample = hasHeader ? 0 : 1;
    QString line;
    while (sample < 10 && file.atEnd() == false) {
        const qint64 before = file.pos();
        if (!readContentLine(file, &lineNo, &line)) {
            break;
        }
        Q_UNUSED(before);
        ++sample;
    }
    preview.sampleRowCount = sample;
    if (error)
        error->clear();
    return preview;
}

LoadResult loadDelimited(const QString& path, FileFormat format, const LoadOptions& options,
                         const ProgressCallback& progress, const CancelCallback& cancel)
{
    Q_UNUSED(format);
    Reporter rep(progress, cancel);
    if (rep.canceled())
        return {nullptr, QString(), true};
    rep.report(0.0f, QStringLiteral("读取文本点云文件"));

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        return {nullptr,
                QStringLiteral("无法打开文本文件：%1（%2）").arg(path, file.errorString()), false};
    }
    const qint64 fileSize = file.size();

    ColumnConfig cfg;
    bool colorsEnabled = false;
    bool normalsEnabled = false;
    bool hasIntensity = false;
    bool hasClassification = false;

    if (options.csv.xColumn >= 0) {
        cfg.delimiter = normalizeDelimiter(options.csv.delimiter);
        cfg.hasHeader = options.csv.hasHeader;
        cfg.x = options.csv.xColumn;
        cfg.y = options.csv.yColumn;
        cfg.z = options.csv.zColumn;
        cfg.r = options.csv.redColumn;
        cfg.g = options.csv.greenColumn;
        cfg.b = options.csv.blueColumn;
        cfg.intensity = options.csv.intensityColumn;
        cfg.classification = options.csv.classificationColumn;
        cfg.nx = cfg.ny = cfg.nz = -1;
        if (cfg.x < 0 || cfg.y < 0 || cfg.z < 0) {
            return {nullptr,
                    QStringLiteral("CSV 列映射不完整：必须指定 X、Y、Z 列（文件：%1）").arg(path),
                    false};
        }
        if (cfg.x == cfg.y || cfg.x == cfg.z || cfg.y == cfg.z) {
            return {nullptr,
                    QStringLiteral("CSV 列映射无效：X、Y、Z 列不能映射到同一列（文件：%1）").arg(path),
                    false};
        }
    } else {
        int lineNo = 0;
        QString firstLine;
        if (!readContentLine(file, &lineNo, &firstLine)) {
            return {nullptr,
                    QStringLiteral("文件为空，未找到有效的点数据（文件：%1）").arg(path), false};
        }
        cfg.delimiter = detectDelimiter(firstLine);
        const QStringList firstTokens = splitLine(firstLine, cfg.delimiter);
        bool hasHeader = false;
        for (const QString& token : firstTokens) {
            if (!token.trimmed().isEmpty() && !isNumericToken(token)) {
                hasHeader = true;
                break;
            }
        }
        cfg.hasHeader = hasHeader;

        if (hasHeader) {
            QHash<QString, int> headerMap;
            for (int i = 0; i < firstTokens.size(); ++i) {
                const QString name = firstTokens.at(i).trimmed().toLower();
                if (!name.isEmpty() && !headerMap.contains(name))
                    headerMap.insert(name, i);
            }
            cfg.x = findHeaderIndex(headerMap, {"x"});
            cfg.y = findHeaderIndex(headerMap, {"y"});
            cfg.z = findHeaderIndex(headerMap, {"z"});
            cfg.nx = findHeaderIndex(headerMap, {"nx", "normal_x"});
            cfg.ny = findHeaderIndex(headerMap, {"ny", "normal_y"});
            cfg.nz = findHeaderIndex(headerMap, {"nz", "normal_z"});
            cfg.r = findHeaderIndex(headerMap, {"r", "red"});
            cfg.g = findHeaderIndex(headerMap, {"g", "green"});
            cfg.b = findHeaderIndex(headerMap, {"b", "blue"});
            cfg.intensity = findHeaderIndex(headerMap, {"intensity", "i"});
            cfg.classification =
                findHeaderIndex(headerMap, {"classification", "class", "cls"});

            if (cfg.x < 0 || cfg.y < 0 || cfg.z < 0) {
                QSet<int> excluded;
                for (int idx : {cfg.x, cfg.y, cfg.z, cfg.nx, cfg.ny, cfg.nz, cfg.r, cfg.g,
                                cfg.b, cfg.intensity, cfg.classification}) {
                    if (idx >= 0)
                        excluded.insert(idx);
                }
                // Scan following rows to find numeric columns.
                int scanLine = lineNo;
                int maxCols = firstTokens.size();
                std::vector<QStringList> rows;
                QString rowLine;
                while (rows.size() < 200 && readContentLine(file, &scanLine, &rowLine)) {
                    const QStringList tokens = splitLine(rowLine, cfg.delimiter);
                    maxCols = std::max<int>(maxCols, tokens.size());
                    rows.push_back(tokens);
                }
                std::vector<int> numericCols;
                for (int col = 0; col < maxCols; ++col) {
                    bool seenValue = false;
                    bool allNumeric = true;
                    for (const QStringList& row : rows) {
                        if (col >= row.size())
                            continue;
                        const QString t = row.at(col).trimmed();
                        if (t.isEmpty())
                            continue;
                        if (!isNumericToken(t)) {
                            allNumeric = false;
                            break;
                        }
                        seenValue = true;
                    }
                    if (allNumeric && seenValue)
                        numericCols.push_back(col);
                }
                auto assignMissing = [&](int* slot) -> bool {
                    for (int col : numericCols) {
                        if (!excluded.contains(col)) {
                            *slot = col;
                            excluded.insert(col);
                            return true;
                        }
                    }
                    return false;
                };
                if (cfg.x < 0 && !assignMissing(&cfg.x)) {
                    return {nullptr,
                            QStringLiteral("无法自动确定 X/Y/Z 列：未找到足够的数值列（文件：%1）")
                                .arg(path),
                            false};
                }
                if (cfg.y < 0 && !assignMissing(&cfg.y)) {
                    return {nullptr,
                            QStringLiteral("无法自动确定 X/Y/Z 列：未找到足够的数值列（文件：%1）")
                                .arg(path),
                            false};
                }
                if (cfg.z < 0 && !assignMissing(&cfg.z)) {
                    return {nullptr,
                            QStringLiteral("无法自动确定 X/Y/Z 列：未找到足够的数值列（文件：%1）")
                                .arg(path),
                            false};
                }
                if (cfg.x == cfg.y || cfg.x == cfg.z || cfg.y == cfg.z) {
                    return {nullptr,
                            QStringLiteral("自动列映射冲突：X、Y、Z 映射到同一列（文件：%1）")
                                .arg(path),
                            false};
                }
            }
            if (!(cfg.nx >= 0 && cfg.ny >= 0 && cfg.nz >= 0))
                cfg.nx = cfg.ny = cfg.nz = -1;
        } else {
            if (firstTokens.size() < 3) {
                return {nullptr,
                        QStringLiteral("文本数据列数不足 3 列，无法读取坐标（文件：%1，第 %2 行）")
                            .arg(path)
                            .arg(lineNo),
                        false};
            }
            cfg.x = 0;
            cfg.y = 1;
            cfg.z = 2;
            cfg.nx = cfg.ny = cfg.nz = -1;
            cfg.r = cfg.g = cfg.b = -1;
            cfg.intensity = cfg.classification = -1;
        }
    }

    colorsEnabled = cfg.colorsEnabled();
    normalsEnabled = cfg.normalsEnabled();
    hasIntensity = cfg.intensity >= 0;
    hasClassification = cfg.classification >= 0;

    if (!file.seek(0)) {
        return {nullptr, QStringLiteral("无法定位文本文件开头：%1").arg(path), false};
    }

    std::vector<Vec3d> worldPoints;
    std::vector<Vec3f> normalsData;
    std::vector<Color3u8> colorsData;
    std::vector<float> intensityData;
    std::vector<qint32> classificationData;

    const qint64 reserveEstimate = fileSize > 0 ? std::min<qint64>(fileSize / 16, 1000000) : 0;
    if (reserveEstimate > 0)
        worldPoints.reserve(static_cast<size_t>(reserveEstimate));

    bool headerSkipped = false;
    qint64 skippedRows = 0;
    int firstBadLine = 0;
    QString firstBadReason;
    qint64 totalLines = 0;
    QString line;
    int lineNo = 0;

    auto parseAt = [](const QStringList& tokens, int col, double* out) -> bool {
        if (col < 0)
            return false;
        if (col >= tokens.size())
            return false;
        return parseDoubleToken(tokens.at(col), out);
    };

    while (readContentLine(file, &lineNo, &line)) {
        if (rep.canceled())
            return {nullptr, QString(), true};
        if (cfg.hasHeader && !headerSkipped) {
            headerSkipped = true;
            continue;
        }
        ++totalLines;
        const QStringList tokens = splitLine(line, cfg.delimiter);

        auto skipRow = [&](const QString& reason) {
            ++skippedRows;
            if (firstBadLine == 0) {
                firstBadLine = lineNo;
                firstBadReason = reason;
            }
        };

        double x = 0.0, y = 0.0, z = 0.0;
        if (!parseAt(tokens, cfg.x, &x) || !parseAt(tokens, cfg.y, &y) ||
            !parseAt(tokens, cfg.z, &z)) {
            skipRow(QStringLiteral("坐标列为空或不是有效数字"));
            continue;
        }
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
            skipRow(QStringLiteral("坐标包含非有限值"));
            continue;
        }

        double nxv = 0.0, nyv = 0.0, nzv = 0.0;
        if (normalsEnabled) {
            if (!parseAt(tokens, cfg.nx, &nxv) || !parseAt(tokens, cfg.ny, &nyv) ||
                !parseAt(tokens, cfg.nz, &nzv)) {
                skipRow(QStringLiteral("法线列为空或不是有效数字"));
                continue;
            }
            if (!std::isfinite(nxv) || !std::isfinite(nyv) || !std::isfinite(nzv)) {
                skipRow(QStringLiteral("法线包含非有限值"));
                continue;
            }
        }

        Color3u8 color{255, 255, 255};
        if (colorsEnabled) {
            auto parseChannel = [&](int col, quint8* out) -> bool {
                if (col < 0)
                    return true;
                double v = 0.0;
                if (!parseAt(tokens, col, &v) || !std::isfinite(v))
                    return false;
                *out = clampColorValue(v);
                return true;
            };
            if (!parseChannel(cfg.r, &color.r) || !parseChannel(cfg.g, &color.g) ||
                !parseChannel(cfg.b, &color.b)) {
                skipRow(QStringLiteral("颜色列为空或不是有效数字"));
                continue;
            }
        }

        float intensity = 0.0f;
        if (hasIntensity) {
            double v = 0.0;
            if (!parseAt(tokens, cfg.intensity, &v) || !std::isfinite(v)) {
                skipRow(QStringLiteral("intensity 列为空或不是有效数字"));
                continue;
            }
            intensity = static_cast<float>(v);
        }

        qint32 classification = 0;
        if (hasClassification) {
            double v = 0.0;
            if (!parseAt(tokens, cfg.classification, &v) || !std::isfinite(v)) {
                skipRow(QStringLiteral("classification 列为空或不是有效数字"));
                continue;
            }
            classification = clampLabelValue(v);
        }

        if (static_cast<quint64>(worldPoints.size()) >= kMaxPoints) {
            return {nullptr,
                    QStringLiteral("点数超过上限 %1（文件：%2）").arg(kMaxPoints).arg(path), false};
        }
        worldPoints.push_back({x, y, z});
        if (normalsEnabled)
            normalsData.push_back({static_cast<float>(nxv), static_cast<float>(nyv),
                                   static_cast<float>(nzv)});
        if (colorsEnabled)
            colorsData.push_back(color);
        if (hasIntensity)
            intensityData.push_back(intensity);
        if (hasClassification)
            classificationData.push_back(classification);

        if ((totalLines & 0x3FF) == 0) {
            const qint64 pos = file.pos();
            if (fileSize > 0 && pos >= 0) {
                const float frac =
                    0.05f + 0.9f * static_cast<float>(static_cast<double>(pos) /
                                                      static_cast<double>(fileSize));
                rep.report(frac, QStringLiteral("解析文本数据"));
            }
        }
    }

    if (rep.canceled())
        return {nullptr, QString(), true};

    if (worldPoints.empty()) {
        if (skippedRows > 0) {
            return {nullptr,
                    QStringLiteral("未找到有效的点数据（文件：%1，已跳过 %2 行，首个问题在第 %3 行：%4）")
                        .arg(path)
                        .arg(skippedRows)
                        .arg(firstBadLine)
                        .arg(firstBadReason),
                    false};
        }
        return {nullptr, QStringLiteral("未找到有效的点数据（文件：%1）").arg(path), false};
    }

    PointCloudBuilder builder;
    builder.setWorldPoints(worldPoints, true);
    if (normalsEnabled)
        builder.setNormals(normalsData);
    if (colorsEnabled)
        builder.setColors(colorsData);
    if (hasIntensity)
        builder.setScalar(QStringLiteral("intensity"), intensityData);
    if (hasClassification)
        builder.setLabels(QStringLiteral("classification"), classificationData);

    QString buildErr;
    PointCloudData::Ptr data = builder.build(&buildErr);
    if (!data) {
        if (buildErr.isEmpty())
            buildErr = QStringLiteral("构建点云数据失败");
        return {nullptr, QStringLiteral("文件 %1：%2").arg(path, buildErr), false};
    }
    rep.report(1.0f, QStringLiteral("读取完成"));
    return {data, QString(), false};
}

bool saveCsv(const QString& path, const PointCloudData& data, QString* error,
             const ProgressCallback& progress, const CancelCallback& cancel)
{
    return saveDelimitedText(path, data, true, error, progress, cancel);
}

bool saveXyz(const QString& path, const PointCloudData& data, QString* error,
             const ProgressCallback& progress, const CancelCallback& cancel)
{
    return saveDelimitedText(path, data, false, error, progress, cancel);
}

} // namespace pcv::io::detail
