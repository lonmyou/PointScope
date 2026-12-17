#include "logpanel.h"

#include "pcv/platform/logging.h"
#include "pcv/platform/theme.h"
#include "src/widgets/icons.h"
#include "src/widgets/uihelpers.h"

#include <QDateTime>
#include <QHBoxLayout>
#include <QLabel>
#include <QProgressBar>
#include <QScrollBar>
#include <QTextEdit>
#include <QTextStream>
#include <QToolButton>
#include <QVBoxLayout>
#include <QXmlStreamWriter>

namespace pcv::ui {

namespace {

QString levelDisplayName(pcv::platform::LogLevel level)
{
    switch (level) {
    case pcv::platform::LogLevel::Debug:
        return QStringLiteral("调试");
    case pcv::platform::LogLevel::Info:
        return QStringLiteral("信息");
    case pcv::platform::LogLevel::Warning:
        return QStringLiteral("警告");
    case pcv::platform::LogLevel::Error:
        return QStringLiteral("错误");
    }
    return QStringLiteral("信息");
}

QString levelToken(pcv::platform::LogLevel level)
{
    switch (level) {
    case pcv::platform::LogLevel::Debug:
        return QStringLiteral("textMuted");
    case pcv::platform::LogLevel::Info:
        return QStringLiteral("text");
    case pcv::platform::LogLevel::Warning:
        return QStringLiteral("warning");
    case pcv::platform::LogLevel::Error:
        return QStringLiteral("danger");
    }
    return QStringLiteral("text");
}

QString escapeHtml(const QString& text)
{
    QString escaped = text.toHtmlEscaped();
    escaped.replace(QLatin1Char('\n'), QStringLiteral("<br>"));
    return escaped;
}

} // namespace

struct LogPanel::Private {
    LogPanel* q = nullptr;
    QLabel* taskLabel = nullptr;
    QProgressBar* taskProgress = nullptr;
    QToolButton* taskCancelButton = nullptr;
    QTextEdit* textEdit = nullptr;
    QToolButton* clearButton = nullptr;
    QToolButton* collapseButton = nullptr;
    QList<pcv::platform::LogEntry> entries;
    bool taskActive = false;
    bool cancelRequested = false;

    static constexpr int kMaxDisplayedEntries = 1000;

    QString levelColor(pcv::platform::LogLevel level) const
    {
        const QColor c = pcv::platform::ThemeManager::instance().color(levelToken(level));
        if (c.isValid()) {
            return c.name();
        }
        switch (level) {
        case pcv::platform::LogLevel::Debug:
            return QStringLiteral("#93A0B4");
        case pcv::platform::LogLevel::Warning:
            return QStringLiteral("#F5A524");
        case pcv::platform::LogLevel::Error:
            return QStringLiteral("#F05454");
        default:
            return QStringLiteral("#E8EDF4");
        }
    }

    QString formatEntryHtml(const pcv::platform::LogEntry& entry) const
    {
        const QString color = levelColor(entry.level);
        const QString time = entry.time.toString(QStringLiteral("hh:mm:ss"));
        const QString category = entry.category.isEmpty() ? QStringLiteral("通用") : entry.category;
        return QStringLiteral("<span style=\"color:%1\">[%2] [%3] [%4] %5</span>")
            .arg(color, time, levelDisplayName(entry.level), escapeHtml(category),
                 escapeHtml(entry.message));
    }

    void appendEntry(const pcv::platform::LogEntry& entry, bool store)
    {
        if (store) {
            entries.append(entry);
            while (entries.size() > kMaxDisplayedEntries) {
                entries.removeFirst();
            }
        }
        if (!textEdit) {
            return;
        }
        QScrollBar* sb = textEdit->verticalScrollBar();
        const bool atBottom = !sb || sb->value() >= sb->maximum() - 4;
        textEdit->append(formatEntryHtml(entry));
        if (atBottom && sb) {
            sb->setValue(sb->maximum());
        }
    }

    void rerender()
    {
        if (!textEdit) {
            return;
        }
        textEdit->clear();
        for (const auto& entry : entries) {
            textEdit->append(formatEntryHtml(entry));
        }
        if (QScrollBar* sb = textEdit->verticalScrollBar()) {
            sb->setValue(sb->maximum());
        }
    }

    void updateIcons()
    {
        if (collapseButton) {
            collapseButton->setIcon(uiIcon(QStringLiteral("hidden")));
        }
        if (clearButton) {
            clearButton->setIcon(uiIcon(QStringLiteral("delete")));
        }
        if (taskCancelButton) {
            taskCancelButton->setIcon(uiIcon(QStringLiteral("delete")));
        }
    }
};

LogPanel::LogPanel(QWidget* parent)
    : QWidget(parent)
    , d(std::make_unique<Private>())
{
    d->q = this;
    ensureUiResources();
    setObjectName(QStringLiteral("logPanel"));
    setMinimumHeight(90);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(12, 6, 10, 8);
    root->setSpacing(6);

    auto* header = new QHBoxLayout();
    header->setSpacing(8);
    auto* title = new QLabel(tr("日志 / 任务"), this);
    title->setObjectName(QStringLiteral("logTitleLabel"));
    title->setProperty("role", QStringLiteral("section"));
    header->addWidget(title);
    header->addStretch(1);

    d->clearButton = new QToolButton(this);
    d->clearButton->setObjectName(QStringLiteral("logClearButton"));
    d->clearButton->setText(tr("清空"));
    d->clearButton->setToolTip(tr("清空当前显示的日志"));
    d->clearButton->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    d->clearButton->setIconSize(QSize(16, 16));
    d->clearButton->setCursor(Qt::PointingHandCursor);
    header->addWidget(d->clearButton);

    d->collapseButton = new QToolButton(this);
    d->collapseButton->setObjectName(QStringLiteral("logCollapseButton"));
    d->collapseButton->setText(tr("收起"));
    d->collapseButton->setToolTip(tr("收起日志面板（可在 视图 菜单中重新显示）"));
    d->collapseButton->setIconSize(QSize(16, 16));
    d->collapseButton->setCursor(Qt::PointingHandCursor);
    header->addWidget(d->collapseButton);
    root->addLayout(header);

    auto* taskRow = new QHBoxLayout();
    taskRow->setSpacing(8);
    d->taskLabel = new QLabel(tr("任务：空闲"), this);
    d->taskLabel->setObjectName(QStringLiteral("taskLabel"));
    d->taskLabel->setMinimumWidth(120);
    d->taskLabel->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    taskRow->addWidget(d->taskLabel, 1);

    d->taskProgress = new QProgressBar(this);
    d->taskProgress->setObjectName(QStringLiteral("taskProgress"));
    d->taskProgress->setRange(0, 100);
    d->taskProgress->setValue(0);
    d->taskProgress->setFormat(QStringLiteral("%p%"));
    d->taskProgress->setTextVisible(true);
    d->taskProgress->setFixedWidth(160);
    d->taskProgress->setFixedHeight(16);
    d->taskProgress->setVisible(false);
    taskRow->addWidget(d->taskProgress);

    d->taskCancelButton = new QToolButton(this);
    d->taskCancelButton->setObjectName(QStringLiteral("taskCancelButton"));
    d->taskCancelButton->setText(tr("取消任务"));
    d->taskCancelButton->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    d->taskCancelButton->setIconSize(QSize(14, 14));
    d->taskCancelButton->setCursor(Qt::PointingHandCursor);
    d->taskCancelButton->setVisible(false);
    taskRow->addWidget(d->taskCancelButton);
    root->addLayout(taskRow);

    d->textEdit = new QTextEdit(this);
    d->textEdit->setObjectName(QStringLiteral("logText"));
    d->textEdit->setReadOnly(true);
    d->textEdit->setAcceptRichText(true);
    d->textEdit->setLineWrapMode(QTextEdit::WidgetWidth);
    d->textEdit->setUndoRedoEnabled(false);
    d->textEdit->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    d->textEdit->document()->setDocumentMargin(6);
    root->addWidget(d->textEdit, 1);

    connect(d->clearButton, &QToolButton::clicked, this, [this]() { clear(); });
    connect(d->collapseButton, &QToolButton::clicked, this, [this]() { emit collapseRequested(); });
    connect(d->taskCancelButton, &QToolButton::clicked, this, [this]() {
        d->cancelRequested = true;
        d->taskCancelButton->setEnabled(false);
        d->taskCancelButton->setText(tr("正在取消…"));
        emit cancelTaskRequested();
    });

    // Logger lives on the GUI thread; entryLogged is emitted there.
    auto& logger = pcv::platform::Logger::instance();
    d->entries = logger.history();
    while (d->entries.size() > Private::kMaxDisplayedEntries) {
        d->entries.removeFirst();
    }
    d->rerender();
    connect(&logger, &pcv::platform::Logger::entryLogged, this,
            [this](const pcv::platform::LogEntry& entry) { d->appendEntry(entry, true); });

    connect(&pcv::platform::ThemeManager::instance(), &pcv::platform::ThemeManager::themeChanged, this,
            [this](pcv::platform::ThemeMode) {
                d->updateIcons();
                d->rerender();
            });

    d->updateIcons();
}

LogPanel::~LogPanel() = default;

void LogPanel::setTaskState(bool active, const QString& taskName, float fraction, const QString& stage)
{
    d->taskActive = active;
    if (!active) {
        d->taskLabel->setText(tr("任务：空闲"));
        d->taskLabel->setToolTip(QString());
        d->taskProgress->setVisible(false);
        d->taskProgress->setValue(0);
        d->taskCancelButton->setVisible(false);
        d->cancelRequested = false;
        d->taskCancelButton->setEnabled(true);
        d->taskCancelButton->setText(tr("取消任务"));
        return;
    }
    const int percent = qBound(0, static_cast<int>(fraction * 100.0f + 0.5f), 100);
    QString text = tr("任务：%1").arg(taskName.isEmpty() ? tr("处理中") : taskName);
    if (!stage.isEmpty()) {
        text += tr(" · %1").arg(stage);
    }
    d->taskLabel->setText(text);
    d->taskLabel->setToolTip(text);
    d->taskProgress->setValue(percent);
    d->taskProgress->setFormat(QStringLiteral("%1%").arg(percent));
    d->taskProgress->setVisible(true);
    d->taskCancelButton->setVisible(true);
    d->taskCancelButton->setEnabled(!d->cancelRequested);
    d->taskCancelButton->setText(d->cancelRequested ? tr("正在取消…") : tr("取消任务"));
}

void LogPanel::appendTaskLog(const QString& text, bool error)
{
    pcv::platform::LogEntry entry;
    entry.time = QDateTime::currentDateTime();
    entry.level = error ? pcv::platform::LogLevel::Error : pcv::platform::LogLevel::Info;
    entry.category = tr("任务");
    entry.message = text;
    d->appendEntry(entry, true);
}

void LogPanel::clear()
{
    d->entries.clear();
    if (d->textEdit) {
        d->textEdit->clear();
    }
}

} // namespace pcv::ui
