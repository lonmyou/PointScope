#pragma once

#include "pcv/io/cloud_io.h"

#include <QByteArray>
#include <QFile>
#include <QFileInfo>
#include <QIODevice>
#include <QString>
#include <QUuid>
#include <QtEndian>

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>

namespace pcv::io::detail {

/** Hard safety limit for the number of points accepted from any file. */
inline constexpr quint64 kMaxPoints = 200000000ULL;

struct Reporter {
    const ProgressCallback* progress = nullptr;
    const CancelCallback* cancel = nullptr;
    float last = -1.0f;

    Reporter(const ProgressCallback& p, const CancelCallback& c)
        : progress(p ? &p : nullptr)
        , cancel(c ? &c : nullptr)
    {
    }

    void report(float fraction, const QString& stage)
    {
        if (progress == nullptr)
            return;
        if (!(fraction >= 0.0f))
            fraction = 0.0f;
        if (fraction > 1.0f)
            fraction = 1.0f;
        if (last >= 0.0f) {
            if (fraction < last)
                fraction = last;
            if (fraction == last)
                return;
        }
        last = fraction;
        (*progress)(fraction, stage);
    }

    bool canceled() const { return cancel != nullptr && (*cancel)(); }
};

inline void setError(QString* error, const QString& message)
{
    if (error)
        *error = message;
}

/**
 * Writes to a temporary sibling file and atomically renames it into place on
 * commit, so partially written files never replace existing output.
 */
class AtomicFileWriter {
public:
    explicit AtomicFileWriter(const QString& targetPath)
        : targetPath_(targetPath)
    {
    }

    ~AtomicFileWriter() { cancelWriting(); }

    AtomicFileWriter(const AtomicFileWriter&) = delete;
    AtomicFileWriter& operator=(const AtomicFileWriter&) = delete;

    bool open()
    {
        const QFileInfo info(targetPath_);
        tempPath_ = info.absolutePath() + QLatin1Char('/') + QLatin1Char('.') +
                    info.fileName() + QStringLiteral(".tmp-") +
                    QUuid::createUuid().toString(QUuid::WithoutBraces);
        file_.setFileName(tempPath_);
        if (!file_.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
            lastError_ = file_.errorString();
            tempPath_.clear();
            return false;
        }
        return true;
    }

    QIODevice& device() { return file_; }

    QString errorString() const { return lastError_; }

    void cancelWriting()
    {
        if (file_.isOpen())
            file_.close();
        if (!tempPath_.isEmpty()) {
            QFile::remove(tempPath_);
            tempPath_.clear();
        }
    }

    bool commit()
    {
        if (!file_.isOpen()) {
            lastError_ = QStringLiteral("文件未打开");
            return false;
        }
        if (!file_.flush()) {
            lastError_ = file_.errorString();
            cancelWriting();
            return false;
        }
        file_.close();
        const QByteArray from = QFile::encodeName(tempPath_);
        const QByteArray to = QFile::encodeName(targetPath_);
#ifdef Q_OS_WIN
        if (QFile::exists(targetPath_))
            QFile::remove(targetPath_);
#endif
        if (std::rename(from.constData(), to.constData()) != 0) {
            lastError_ = QString::fromLocal8Bit(std::strerror(errno));
            cancelWriting();
            return false;
        }
        tempPath_.clear();
        return true;
    }

private:
    QString targetPath_;
    QString tempPath_;
    QString lastError_;
    QFile file_;
};

inline bool writeBytes(QIODevice& device, const char* data, qint64 length, QString* error)
{
    qint64 written = 0;
    while (written < length) {
        const qint64 n = device.write(data + written, length - written);
        if (n <= 0) {
            setError(error, QStringLiteral("写入文件失败：%1").arg(device.errorString()));
            return false;
        }
        written += n;
    }
    return true;
}

// ---- Little/big endian encoding helpers ----

inline quint64 readUnsigned(const uint8_t* p, int size, bool bigEndian)
{
    quint64 v = 0;
    if (bigEndian) {
        for (int i = 0; i < size; ++i)
            v = (v << 8) | p[i];
    } else {
        for (int i = size - 1; i >= 0; --i)
            v = (v << 8) | p[i];
    }
    return v;
}

inline qint64 signExtend(quint64 v, int size)
{
    switch (size) {
    case 1:
        return static_cast<qint8>(v);
    case 2:
        return static_cast<qint16>(v);
    case 4:
        return static_cast<qint32>(v);
    case 8:
        return static_cast<qint64>(v);
    default:
        return 0;
    }
}

inline float bitsToFloat(quint32 bits)
{
    float f = 0.0f;
    std::memcpy(&f, &bits, sizeof(f));
    return f;
}

inline double bitsToDouble(quint64 bits)
{
    double d = 0.0;
    std::memcpy(&d, &bits, sizeof(d));
    return d;
}

inline quint32 floatToBits(float f)
{
    quint32 bits = 0;
    std::memcpy(&bits, &f, sizeof(bits));
    return bits;
}

inline quint64 doubleToBits(double d)
{
    quint64 bits = 0;
    std::memcpy(&bits, &d, sizeof(bits));
    return bits;
}

inline void appendLE8(QByteArray& out, quint8 v) { out.append(static_cast<char>(v)); }

inline void appendLE16(QByteArray& out, quint16 v)
{
    char b[2] = {static_cast<char>(v & 0xFFu), static_cast<char>((v >> 8) & 0xFFu)};
    out.append(b, 2);
}

inline void appendLE32(QByteArray& out, quint32 v)
{
    char b[4] = {static_cast<char>(v & 0xFFu), static_cast<char>((v >> 8) & 0xFFu),
                 static_cast<char>((v >> 16) & 0xFFu), static_cast<char>((v >> 24) & 0xFFu)};
    out.append(b, 4);
}

inline void appendLE64(QByteArray& out, quint64 v)
{
    char b[8];
    for (int i = 0; i < 8; ++i)
        b[i] = static_cast<char>((v >> (8 * i)) & 0xFFu);
    out.append(b, 8);
}

inline bool readExact(QIODevice& device, char* data, qint64 length)
{
    qint64 got = 0;
    while (got < length) {
        const qint64 n = device.read(data + got, length - got);
        if (n <= 0)
            return false;
        got += n;
    }
    return true;
}

/** Locale-independent double parser accepting NaN/Inf spellings. */
inline bool parseDoubleToken(const QString& raw, double* out)
{
    const QString token = raw.trimmed();
    if (token.isEmpty())
        return false;
    bool ok = false;
    const double value = token.toDouble(&ok);
    if (ok) {
        if (out)
            *out = value;
        return true;
    }
    const QString lower = token.toLower();
    if (lower == QLatin1String("nan") || lower == QLatin1String("+nan") ||
        lower == QLatin1String("-nan")) {
        if (out)
            *out = std::numeric_limits<double>::quiet_NaN();
        return true;
    }
    if (lower == QLatin1String("inf") || lower == QLatin1String("+inf") ||
        lower == QLatin1String("infinity") || lower == QLatin1String("+infinity")) {
        if (out)
            *out = std::numeric_limits<double>::infinity();
        return true;
    }
    if (lower == QLatin1String("-inf") || lower == QLatin1String("-infinity")) {
        if (out)
            *out = -std::numeric_limits<double>::infinity();
        return true;
    }
    return false;
}

inline double clampDouble(double v, double lo, double hi)
{
    if (!(v == v))
        return lo;
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

// Delimited text preview (implemented in ascii_io.cpp).
CsvPreview previewCsvImpl(const QString& path, QString* error);

// Format loaders / savers implemented in their own translation units.
LoadResult loadPcd(const QString& path, const ProgressCallback& progress, const CancelCallback& cancel);
bool savePcd(const QString& path, const PointCloudData& data, QString* error,
             const ProgressCallback& progress, const CancelCallback& cancel);

LoadResult loadPly(const QString& path, const ProgressCallback& progress, const CancelCallback& cancel);
bool savePly(const QString& path, const PointCloudData& data, QString* error,
             const ProgressCallback& progress, const CancelCallback& cancel);

LoadResult loadDelimited(const QString& path, FileFormat format, const LoadOptions& options,
                         const ProgressCallback& progress, const CancelCallback& cancel);
bool saveCsv(const QString& path, const PointCloudData& data, QString* error,
             const ProgressCallback& progress, const CancelCallback& cancel);
bool saveXyz(const QString& path, const PointCloudData& data, QString* error,
             const ProgressCallback& progress, const CancelCallback& cancel);

LoadResult loadLas(const QString& path, const ProgressCallback& progress, const CancelCallback& cancel);
bool saveLas(const QString& path, const PointCloudData& data, bool compress, QString* error,
             const ProgressCallback& progress, const CancelCallback& cancel);

} // namespace pcv::io::detail
