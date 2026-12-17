#include "pcv/platform/theme.h"

#include <QApplication>
#include <QFile>
#include <QMap>
#include <QPalette>

// The theme resource is compiled into the static platform library. Explicit
// initialization guarantees the linker keeps the generated resource object.
static void pcvInitThemeResources()
{
    Q_INIT_RESOURCE(theme);
}

namespace pcv::platform {

namespace {

const QMap<QString, QString>& darkTokens()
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

const QMap<QString, QString>& lightTokens()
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

const QMap<QString, QString>& tokensFor(ThemeMode mode)
{
    return mode == ThemeMode::Dark ? darkTokens() : lightTokens();
}

QColor tokenColor(ThemeMode mode, const QString& token)
{
    const auto& tokens = tokensFor(mode);
    const auto it = tokens.constFind(token);
    if (it == tokens.constEnd()) {
        return QColor();
    }
    return QColor(it.value());
}

QPalette buildPalette(ThemeMode mode)
{
    const auto color = [mode](const char* token) {
        return tokenColor(mode, QString::fromLatin1(token));
    };

    QPalette palette;
    palette.setColor(QPalette::Window, color("background"));
    palette.setColor(QPalette::WindowText, color("text"));
    palette.setColor(QPalette::Base, color("panel"));
    palette.setColor(QPalette::AlternateBase, color("surface"));
    palette.setColor(QPalette::ToolTipBase, color("surface"));
    palette.setColor(QPalette::ToolTipText, color("text"));
    palette.setColor(QPalette::Text, color("text"));
    palette.setColor(QPalette::Button, color("surface"));
    palette.setColor(QPalette::ButtonText, color("text"));
    palette.setColor(QPalette::BrightText, color("danger"));
    palette.setColor(QPalette::Highlight, color("accent"));
    palette.setColor(QPalette::HighlightedText, QColor(Qt::white));
    palette.setColor(QPalette::Link, color("accent"));
    palette.setColor(QPalette::LinkVisited, color("accent"));
    palette.setColor(QPalette::PlaceholderText, color("textMuted"));
    palette.setColor(QPalette::Light, color("surface"));
    palette.setColor(QPalette::Midlight, color("border"));
    palette.setColor(QPalette::Mid, color("border"));
    palette.setColor(QPalette::Dark, color("border"));
    palette.setColor(QPalette::Shadow, color("border"));

    palette.setColor(QPalette::Disabled, QPalette::WindowText, color("textMuted"));
    palette.setColor(QPalette::Disabled, QPalette::Text, color("textMuted"));
    palette.setColor(QPalette::Disabled, QPalette::ButtonText, color("textMuted"));
    palette.setColor(QPalette::Disabled, QPalette::PlaceholderText, color("border"));
    palette.setColor(QPalette::Disabled, QPalette::Highlight, color("border"));
    palette.setColor(QPalette::Disabled, QPalette::HighlightedText, color("textMuted"));
    return palette;
}

QString loadStyleSheet(ThemeMode mode)
{
    const QString path = mode == ThemeMode::Dark
        ? QStringLiteral(":/theme/dark.qss")
        : QStringLiteral(":/theme/light.qss");
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        return QString();
    }
    return QString::fromUtf8(file.readAll());
}

} // namespace

struct ThemeManager::Private {
    ThemeMode mode = ThemeMode::Dark;
};

ThemeManager& ThemeManager::instance()
{
    static ThemeManager manager;
    return manager;
}

ThemeManager::ThemeManager(QObject* parent)
    : QObject(parent)
    , d(std::make_unique<Private>())
{
    setObjectName(QStringLiteral("pcv.platform.theme"));
    pcvInitThemeResources();
    qRegisterMetaType<pcv::platform::ThemeMode>("pcv::platform::ThemeMode");
}

ThemeManager::~ThemeManager() = default;

void ThemeManager::applyTheme(ThemeMode mode, QApplication* app)
{
    d->mode = mode;

    QApplication* target = app ? app : qobject_cast<QApplication*>(QCoreApplication::instance());
    if (target) {
        target->setPalette(buildPalette(mode));
        target->setStyleSheet(loadStyleSheet(mode));
    }

    emit themeChanged(mode);
}

void ThemeManager::setTheme(ThemeMode mode)
{
    applyTheme(mode, nullptr);
}

ThemeMode ThemeManager::currentMode() const
{
    return d->mode;
}

bool ThemeManager::isDark() const
{
    return d->mode == ThemeMode::Dark;
}

QColor ThemeManager::color(const QString& token) const
{
    return tokenColor(d->mode, token);
}

} // namespace pcv::platform
