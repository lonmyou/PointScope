#pragma once

#include <QWidget>
#include <memory>

namespace pcv::ui {

/**
 * Bottom log/task panel. Subscribes to the process-wide Logger, colourises entries by level,
 * and exposes a compact task status row (name, progress, cancel button).
 */
class LogPanel : public QWidget {
    Q_OBJECT
public:
    explicit LogPanel(QWidget* parent = nullptr);
    ~LogPanel() override;

    /** Updates the task status row. When active is false the row shows idle state. */
    void setTaskState(bool active, const QString& taskName, float fraction, const QString& stage);
    /** Appends a line to the log view (category "任务") without touching Logger history. */
    void appendTaskLog(const QString& text, bool error = false);
    /** Clears the displayed entries only. */
    void clear();

signals:
    void cancelTaskRequested();
    void collapseRequested();

private:
    struct Private;
    std::unique_ptr<Private> d;
};

} // namespace pcv::ui
