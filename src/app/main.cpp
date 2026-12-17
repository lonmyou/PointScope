#include "mainwindow.h"

#include "pcv/algorithms/registry.h"
#include "pcv/platform/app_settings.h"
#include "pcv/platform/logging.h"
#include "pcv/platform/theme.h"
#include "src/widgets/icons.h"

#include <QApplication>
#include <QCoreApplication>
#include <QFileInfo>
#include <QString>
#include <QTimer>

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    QCoreApplication::setOrganizationName(QStringLiteral("PCViewer"));
    QCoreApplication::setOrganizationDomain(QStringLiteral("pcviewer.local"));
    QCoreApplication::setApplicationName(QStringLiteral("PCViewer"));
    QCoreApplication::setApplicationVersion(QStringLiteral("0.1.0"));

    pcv::ui::ensureUiResources();

    // Initialize process-wide services on the GUI thread.
    auto& logger = pcv::platform::Logger::instance();
    auto& theme = pcv::platform::ThemeManager::instance();
    auto& settings = pcv::platform::AppSettings::instance();
    Q_UNUSED(logger);

    const bool dark = settings.darkTheme();
    theme.applyTheme(dark ? pcv::platform::ThemeMode::Dark : pcv::platform::ThemeMode::Light, &app);

    // Register all built-in algorithms (A5 built-ins + A6 registration).
    auto& registry = pcv::algo::AlgorithmRegistry::instance();
    pcv::algo::registerBuiltinAlgorithms(registry);
    pcv::algo::registerRegistrationAlgorithms(registry);

    pcv::platform::logInfo(QStringLiteral("应用"),
                           QStringLiteral("PCViewer 已启动（%1 主题）")
                               .arg(dark ? QStringLiteral("深色") : QStringLiteral("浅色")));

    pcv::MainWindow window;
    window.show();

    // Allow "PCViewer cloud.pcd" (or multiple files; each opens in turn).
    const QStringList args = app.arguments();
    for (int i = 1; i < args.size(); ++i) {
        const QString& arg = args.at(i);
        if (arg.startsWith(QLatin1Char('-')))
            continue;
        const QFileInfo info(arg);
        if (info.exists() && info.isFile()) {
            const QString path = info.absoluteFilePath();
            QTimer::singleShot(0, &window, [&window, path]() { window.openFile(path); });
            break;
        }
    }
    return app.exec();
}
