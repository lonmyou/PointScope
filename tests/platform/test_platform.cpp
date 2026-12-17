#include "pcv/platform/app_settings.h"
#include "pcv/platform/logging.h"
#include "pcv/platform/theme.h"

#include <QApplication>
#include <QFile>
#include <QPalette>
#include <QSettings>
#include <QSignalSpy>
#include <QThread>
#include <QtTest/QtTest>

#include <thread>

using namespace pcv::platform;

namespace {

const QMap<QString, QString>& expectedDarkTokens()
{
    static const QMap<QString, QString> tokens = {
        {QStringLiteral("background"), QStringLiteral("#0F131A")},
        {QStringLiteral("panel"), QStringLiteral("#161B24")},
        {QStringLiteral("surface"), QStringLiteral("#1D2430")},
        {QStringLiteral("border"), QStringLiteral("#2A3342")},
        {QStringLiteral("text"), QStringLiteral("#E8EDF4")},
        {QStringLiteral("textMuted"), QStringLiteral("#93A0B4")},
        {QStringLiteral("accent"), QStringLiteral("#4C8DFF")},
        {QStringLiteral("selection"), QStringLiteral("#FFB547")},
        {QStringLiteral("success"), QStringLiteral("#3CCB7F")},
        {QStringLiteral("warning"), QStringLiteral("#F5A524")},
        {QStringLiteral("danger"), QStringLiteral("#F05454")},
    };
    return tokens;
}

const QMap<QString, QString>& expectedLightTokens()
{
    static const QMap<QString, QString> tokens = {
        {QStringLiteral("background"), QStringLiteral("#F4F6FA")},
        {QStringLiteral("panel"), QStringLiteral("#FFFFFF")},
        {QStringLiteral("surface"), QStringLiteral("#FFFFFF")},
        {QStringLiteral("border"), QStringLiteral("#D8DEE9")},
        {QStringLiteral("text"), QStringLiteral("#1C2430")},
        {QStringLiteral("textMuted"), QStringLiteral("#5F6C80")},
        {QStringLiteral("accent"), QStringLiteral("#2F6FED")},
        {QStringLiteral("selection"), QStringLiteral("#D97706")},
        {QStringLiteral("success"), QStringLiteral("#1F9D63")},
        {QStringLiteral("warning"), QStringLiteral("#B45309")},
        {QStringLiteral("danger"), QStringLiteral("#D93A3A")},
    };
    return tokens;
}

QString readResource(const QString& path)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        return QString();
    }
    return QString::fromUtf8(file.readAll());
}

} // namespace

class TestPlatform : public QObject {
    Q_OBJECT
private slots:
    void initTestCase();
    void loggerSignalAndHistory();
    void loggerWorkerThread();
    void loggerHistoryBounded();
    void themeDefaultsAndTokens();
    void themeApplyAndSwitch();
    void themeStyleSheetsCoverControls();
    void appSettingsRoundTrip();
};

void TestPlatform::initTestCase()
{
    qRegisterMetaType<pcv::platform::LogEntry>("pcv::platform::LogEntry");
    qRegisterMetaType<pcv::platform::LogLevel>("pcv::platform::LogLevel");
    qRegisterMetaType<pcv::platform::ThemeMode>("pcv::platform::ThemeMode");
}

void TestPlatform::loggerSignalAndHistory()
{
    Logger& logger = Logger::instance();
    QSignalSpy spy(&logger, &Logger::entryLogged);

    QThread* emittedThread = nullptr;
    const QMetaObject::Connection conn = connect(
        &logger, &Logger::entryLogged, &logger,
        [&emittedThread](const LogEntry&) { emittedThread = QThread::currentThread(); },
        Qt::DirectConnection);

    logger.log(LogLevel::Info, QStringLiteral("test.cat"), QStringLiteral("hello-info"));
    QCOMPARE(spy.count(), 1);
    QCOMPARE(emittedThread, QThread::currentThread());
    const QVariantList args = spy.takeFirst();
    const LogEntry entry = qvariant_cast<LogEntry>(args.at(0));
    QCOMPARE(entry.level, LogLevel::Info);
    QCOMPARE(entry.category, QStringLiteral("test.cat"));
    QCOMPARE(entry.message, QStringLiteral("hello-info"));
    QVERIFY(entry.time.isValid());

    logDebug(QStringLiteral("test.cat"), QStringLiteral("msg-debug"));
    logWarning(QStringLiteral("test.cat"), QStringLiteral("msg-warning"));
    logError(QStringLiteral("test.cat"), QStringLiteral("msg-error"));
    QCOMPARE(spy.count(), 3);

    const QList<LogEntry> history = logger.history();
    QVERIFY(history.size() >= 4);
    QCOMPARE(history.at(history.size() - 3).level, LogLevel::Debug);
    QCOMPARE(history.at(history.size() - 3).message, QStringLiteral("msg-debug"));
    QCOMPARE(history.at(history.size() - 2).level, LogLevel::Warning);
    QCOMPARE(history.at(history.size() - 2).message, QStringLiteral("msg-warning"));
    QCOMPARE(history.at(history.size() - 1).level, LogLevel::Error);
    QCOMPARE(history.at(history.size() - 1).message, QStringLiteral("msg-error"));

    QVERIFY(!logLevelName(LogLevel::Debug).isEmpty());
    QVERIFY(logLevelName(LogLevel::Debug) != logLevelName(LogLevel::Error));
    disconnect(conn);
}

void TestPlatform::loggerWorkerThread()
{
    Logger& logger = Logger::instance();
    QSignalSpy spy(&logger, &Logger::entryLogged);

    std::thread worker([&logger]() {
        logger.log(LogLevel::Warning, QStringLiteral("worker.cat"), QStringLiteral("from-worker"));
    });
    worker.join();

    // History is updated synchronously and is thread-safe.
    const QList<LogEntry> history = logger.history();
    QVERIFY(!history.isEmpty());
    QCOMPARE(history.last().message, QStringLiteral("from-worker"));
    QCOMPARE(history.last().category, QStringLiteral("worker.cat"));

    // Signal delivery is queued to the Logger's owner thread.
    QTRY_COMPARE_WITH_TIMEOUT(spy.count(), 1, 2000);
    const LogEntry entry = qvariant_cast<LogEntry>(spy.takeFirst().at(0));
    QCOMPARE(entry.level, LogLevel::Warning);
    QCOMPARE(entry.message, QStringLiteral("from-worker"));
}

void TestPlatform::loggerHistoryBounded()
{
    Logger& logger = Logger::instance();
    constexpr int kExtra = 1100;
    for (int i = 0; i < kExtra; ++i) {
        logger.log(LogLevel::Debug, QStringLiteral("bulk"), QStringLiteral("bulk-%1").arg(i));
    }
    const QList<LogEntry> history = logger.history();
    QCOMPARE(history.size(), 1000);
    QCOMPARE(history.first().message, QStringLiteral("bulk-%1").arg(kExtra - 1000));
    QCOMPARE(history.last().message, QStringLiteral("bulk-%1").arg(kExtra - 1));
    for (const LogEntry& e : history) {
        QCOMPARE(e.category, QStringLiteral("bulk"));
    }
}

void TestPlatform::themeDefaultsAndTokens()
{
    ThemeManager& theme = ThemeManager::instance();
    QCOMPARE(theme.currentMode(), ThemeMode::Dark);
    QVERIFY(theme.isDark());

    const auto& dark = expectedDarkTokens();
    for (auto it = dark.constBegin(); it != dark.constEnd(); ++it) {
        const QColor c = theme.color(it.key());
        QVERIFY2(c.isValid(), qPrintable(it.key()));
        QCOMPARE(c, QColor(it.value()));
    }
    QVERIFY(!theme.color(QStringLiteral("not-a-token")).isValid());
    QVERIFY(!theme.color(QString()).isValid());

    QVERIFY(QFile::exists(QStringLiteral(":/theme/dark.qss")));
    QVERIFY(QFile::exists(QStringLiteral(":/theme/light.qss")));
    QVERIFY(!readResource(QStringLiteral(":/theme/dark.qss")).isEmpty());
    QVERIFY(!readResource(QStringLiteral(":/theme/light.qss")).isEmpty());
}

void TestPlatform::themeApplyAndSwitch()
{
    ThemeManager& theme = ThemeManager::instance();
    QSignalSpy spy(&theme, &ThemeManager::themeChanged);

    theme.applyTheme(ThemeMode::Light);
    QCOMPARE(spy.count(), 1);
    QCOMPARE(spy.takeFirst().at(0).value<ThemeMode>(), ThemeMode::Light);
    QCOMPARE(theme.currentMode(), ThemeMode::Light);
    QVERIFY(!theme.isDark());

    const auto& light = expectedLightTokens();
    for (auto it = light.constBegin(); it != light.constEnd(); ++it) {
        const QColor c = theme.color(it.key());
        QVERIFY2(c.isValid(), qPrintable(it.key()));
        QCOMPARE(c, QColor(it.value()));
    }
    QVERIFY(!theme.color(QStringLiteral("unknown")).isValid());

    QVERIFY(qApp != nullptr);
    QVERIFY(qApp->styleSheet().contains(QStringLiteral("#F4F6FA")));
    QVERIFY(qApp->styleSheet().contains(QStringLiteral("#2F6FED")));
    QCOMPARE(qApp->palette().color(QPalette::Window), QColor(QStringLiteral("#F4F6FA")));

    theme.setTheme(ThemeMode::Dark);
    QCOMPARE(spy.count(), 1);
    QCOMPARE(spy.takeFirst().at(0).value<ThemeMode>(), ThemeMode::Dark);
    QCOMPARE(theme.currentMode(), ThemeMode::Dark);
    QVERIFY(theme.isDark());

    const auto& dark = expectedDarkTokens();
    for (auto it = dark.constBegin(); it != dark.constEnd(); ++it) {
        QCOMPARE(theme.color(it.key()), QColor(it.value()));
    }
    QVERIFY(qApp->styleSheet().contains(QStringLiteral("#0F131A")));
    QVERIFY(qApp->styleSheet().contains(QStringLiteral("#4C8DFF")));
    QCOMPARE(qApp->palette().color(QPalette::Window), QColor(QStringLiteral("#0F131A")));

    // Explicit QApplication* parameter is also supported.
    theme.applyTheme(ThemeMode::Dark, qApp);
    QCOMPARE(spy.count(), 1);
    QCOMPARE(theme.currentMode(), ThemeMode::Dark);
}

void TestPlatform::themeStyleSheetsCoverControls()
{
    const QStringList required = {
        QStringLiteral("QMainWindow"),
        QStringLiteral("QMenuBar"),
        QStringLiteral("QMenu "),
        QStringLiteral("QToolBar"),
        QStringLiteral("QPushButton"),
        QStringLiteral("QToolButton"),
        QStringLiteral("QLineEdit"),
        QStringLiteral("QSpinBox"),
        QStringLiteral("QDoubleSpinBox"),
        QStringLiteral("QComboBox"),
        QStringLiteral("QCheckBox"),
        QStringLiteral("QRadioButton"),
        QStringLiteral("QSlider"),
        QStringLiteral("QTabWidget"),
        QStringLiteral("QTabBar"),
        QStringLiteral("QTreeWidget"),
        QStringLiteral("QListWidget"),
        QStringLiteral("QTableWidget"),
        QStringLiteral("QScrollBar"),
        QStringLiteral("QGroupBox"),
        QStringLiteral("QSplitter"),
        QStringLiteral("QStatusBar"),
        QStringLiteral("QDialog"),
        QStringLiteral("QToolTip"),
        QStringLiteral("QLabel"),
        QStringLiteral("role=\"divider\""),
        QStringLiteral("role=\"title\""),
    };

    for (const QString& path : {QStringLiteral(":/theme/dark.qss"), QStringLiteral(":/theme/light.qss")}) {
        const QString qss = readResource(path);
        QVERIFY2(!qss.isEmpty(), qPrintable(path));
        for (const QString& selector : required) {
            QVERIFY2(qss.contains(selector), qPrintable(path + QStringLiteral(" missing ") + selector));
        }
    }

    for (const QString& token : {QStringLiteral("background"), QStringLiteral("panel"),
                                 QStringLiteral("surface"), QStringLiteral("border"),
                                 QStringLiteral("text"), QStringLiteral("textMuted"),
                                 QStringLiteral("accent"), QStringLiteral("selection"),
                                 QStringLiteral("success"), QStringLiteral("warning"),
                                 QStringLiteral("danger")}) {
        const QColor dc = QColor(expectedDarkTokens().value(token));
        const QColor lc = QColor(expectedLightTokens().value(token));
        QVERIFY2(readResource(QStringLiteral(":/theme/dark.qss")).toUpper()
                     .contains(dc.name(QColor::HexRgb).toUpper()),
                 qPrintable(QStringLiteral("dark.qss missing ") + token));
        QVERIFY2(readResource(QStringLiteral(":/theme/light.qss")).toUpper()
                     .contains(lc.name(QColor::HexRgb).toUpper()),
                 qPrintable(QStringLiteral("light.qss missing ") + token));
    }
}

void TestPlatform::appSettingsRoundTrip()
{
    QSettings raw(QStringLiteral("PCViewer"), QStringLiteral("PCViewer"));
    const QVariant oldLastDir = raw.value(QStringLiteral("lastOpenDirectory"));
    const QVariant oldDark = raw.value(QStringLiteral("darkTheme"));
    const QString testKey = QStringLiteral("platformTest/key");
    const QVariant oldTest = raw.value(testKey);
    raw.sync();

    AppSettings& settings = AppSettings::instance();

    // Default darkTheme is true when the key is absent.
    raw.remove(QStringLiteral("darkTheme"));
    raw.sync();
    QVERIFY(settings.darkTheme());

    settings.setLastOpenDirectory(QStringLiteral("/tmp/pcv-test-dir"));
    QCOMPARE(settings.lastOpenDirectory(), QStringLiteral("/tmp/pcv-test-dir"));
    QSettings check(QStringLiteral("PCViewer"), QStringLiteral("PCViewer"));
    QCOMPARE(check.value(QStringLiteral("lastOpenDirectory")).toString(),
             QStringLiteral("/tmp/pcv-test-dir"));

    settings.setDarkTheme(false);
    QVERIFY(!settings.darkTheme());
    settings.setDarkTheme(true);
    QVERIFY(settings.darkTheme());

    settings.setValue(testKey, 42);
    QCOMPARE(settings.value(testKey).toInt(), 42);
    QCOMPARE(settings.value(QStringLiteral("missingKey"), QStringLiteral("fallback")).toString(),
             QStringLiteral("fallback"));
    settings.setValue(testKey, QVariant());
    QVERIFY(settings.value(testKey).isNull());
    settings.sync();

    // Restore the user's original settings.
    if (oldLastDir.isValid()) {
        raw.setValue(QStringLiteral("lastOpenDirectory"), oldLastDir);
    } else {
        raw.remove(QStringLiteral("lastOpenDirectory"));
    }
    if (oldDark.isValid()) {
        raw.setValue(QStringLiteral("darkTheme"), oldDark);
    } else {
        raw.remove(QStringLiteral("darkTheme"));
    }
    if (oldTest.isValid()) {
        raw.setValue(testKey, oldTest);
    } else {
        raw.remove(testKey);
    }
    raw.sync();
}

QTEST_MAIN(TestPlatform)
#include "test_platform.moc"
