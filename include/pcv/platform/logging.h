#pragma once

#include <QDateTime>
#include <QList>
#include <QMetaType>
#include <QObject>
#include <memory>
#include <QString>

namespace pcv::platform {

enum class LogLevel {
    Debug,
    Info,
    Warning,
    Error,
};

struct LogEntry {
    QDateTime time;
    LogLevel level = LogLevel::Info;
    QString category;
    QString message;
};

QString logLevelName(LogLevel level);

/**
 * Thread-safe application logger. Entry signals are always delivered on the thread that owns
 * the Logger instance (created on the GUI thread at startup); calls from worker threads are
 * marshalled to that thread. Every entry is also written to stderr.
 */
class Logger : public QObject {
    Q_OBJECT
public:
    static Logger& instance();
    void log(pcv::platform::LogLevel level, const QString& category, const QString& message);
    /** Copy of entries logged so far since startup (bounded ring buffer, newest last). */
    QList<LogEntry> history() const;

signals:
    void entryLogged(const pcv::platform::LogEntry& entry);

private:
    explicit Logger(QObject* parent = nullptr);
    ~Logger() override;
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;
    struct Private;
    std::unique_ptr<Private> d;
};

void logDebug(const QString& category, const QString& message);
void logInfo(const QString& category, const QString& message);
void logWarning(const QString& category, const QString& message);
void logError(const QString& category, const QString& message);

} // namespace pcv::platform

Q_DECLARE_METATYPE(pcv::platform::LogEntry)
