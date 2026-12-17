#include "pcv/platform/logging.h"

#include <QMutex>
#include <QMutexLocker>
#include <QThread>

#include <cstdio>
#include <utility>

namespace pcv::platform {

namespace {

constexpr int kMaxHistoryEntries = 1000;

QString formatEntry(const LogEntry& entry)
{
    return QStringLiteral("[%1] [%2] [%3] %4")
        .arg(entry.time.toString(QStringLiteral("yyyy-MM-dd HH:mm:ss.zzz")),
             logLevelName(entry.level),
             entry.category.isEmpty() ? QStringLiteral("general") : entry.category,
             entry.message);
}

} // namespace

QString logLevelName(LogLevel level)
{
    switch (level) {
    case LogLevel::Debug:
        return QStringLiteral("DEBUG");
    case LogLevel::Info:
        return QStringLiteral("INFO");
    case LogLevel::Warning:
        return QStringLiteral("WARNING");
    case LogLevel::Error:
        return QStringLiteral("ERROR");
    }
    return QStringLiteral("UNKNOWN");
}

struct Logger::Private {
    mutable QMutex mutex;
    QList<LogEntry> entries;
};

Logger& Logger::instance()
{
    // Function-local static initialization is thread-safe since C++11.
    static Logger logger;
    return logger;
}

Logger::Logger(QObject* parent)
    : QObject(parent)
    , d(std::make_unique<Private>())
{
    setObjectName(QStringLiteral("pcv.platform.logger"));
    qRegisterMetaType<pcv::platform::LogEntry>("pcv::platform::LogEntry");
    qRegisterMetaType<pcv::platform::LogLevel>("pcv::platform::LogLevel");
}

Logger::~Logger() = default;

void Logger::log(LogLevel level, const QString& category, const QString& message)
{
    LogEntry entry;
    entry.time = QDateTime::currentDateTime();
    entry.level = level;
    entry.category = category;
    entry.message = message;

    const QByteArray line = formatEntry(entry).toUtf8();
    {
        QMutexLocker locker(&d->mutex);
        d->entries.append(entry);
        if (d->entries.size() > kMaxHistoryEntries) {
            const int excess = d->entries.size() - kMaxHistoryEntries;
            d->entries.erase(d->entries.begin(), d->entries.begin() + excess);
        }
        std::fwrite(line.constData(), 1, static_cast<size_t>(line.size()), stderr);
        std::fputc('\n', stderr);
        std::fflush(stderr);
    }

    // Signals must always be emitted on the thread that owns this Logger
    // (normally the GUI thread). Calls from worker threads are marshalled.
    if (QThread::currentThread() == thread()) {
        emit entryLogged(entry);
    } else {
        QMetaObject::invokeMethod(
            this,
            [this, entry]() { emit entryLogged(entry); },
            Qt::QueuedConnection);
    }
}

QList<LogEntry> Logger::history() const
{
    QMutexLocker locker(&d->mutex);
    return d->entries;
}

void logDebug(const QString& category, const QString& message)
{
    Logger::instance().log(LogLevel::Debug, category, message);
}

void logInfo(const QString& category, const QString& message)
{
    Logger::instance().log(LogLevel::Info, category, message);
}

void logWarning(const QString& category, const QString& message)
{
    Logger::instance().log(LogLevel::Warning, category, message);
}

void logError(const QString& category, const QString& message)
{
    Logger::instance().log(LogLevel::Error, category, message);
}

} // namespace pcv::platform
