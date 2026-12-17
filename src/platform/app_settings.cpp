#include "pcv/platform/app_settings.h"

#include <QMutex>
#include <QMutexLocker>
#include <QSettings>

namespace pcv::platform {

namespace {

constexpr auto kOrganization = "PCViewer";
constexpr auto kApplication = "PCViewer";
constexpr auto kLastOpenDirectoryKey = "lastOpenDirectory";
constexpr auto kDarkThemeKey = "darkTheme";

QMutex& settingsMutex()
{
    static QMutex mutex;
    return mutex;
}

} // namespace

AppSettings& AppSettings::instance()
{
    static AppSettings settings;
    return settings;
}

AppSettings::AppSettings() = default;

QVariant AppSettings::value(const QString& key, const QVariant& defaultValue) const
{
    QMutexLocker locker(&settingsMutex());
    QSettings settings(QString::fromLatin1(kOrganization), QString::fromLatin1(kApplication));
    return settings.value(key, defaultValue);
}

void AppSettings::setValue(const QString& key, const QVariant& value)
{
    QMutexLocker locker(&settingsMutex());
    QSettings settings(QString::fromLatin1(kOrganization), QString::fromLatin1(kApplication));
    if (value.isValid()) {
        settings.setValue(key, value);
    } else {
        // An invalid QVariant removes the key in QSettings.
        settings.remove(key);
    }
    settings.sync();
}

void AppSettings::sync()
{
    QMutexLocker locker(&settingsMutex());
    QSettings settings(QString::fromLatin1(kOrganization), QString::fromLatin1(kApplication));
    settings.sync();
}

QString AppSettings::lastOpenDirectory() const
{
    return value(QString::fromLatin1(kLastOpenDirectoryKey), QString()).toString();
}

void AppSettings::setLastOpenDirectory(const QString& dir)
{
    setValue(QString::fromLatin1(kLastOpenDirectoryKey), dir);
}

bool AppSettings::darkTheme() const
{
    return value(QString::fromLatin1(kDarkThemeKey), true).toBool();
}

void AppSettings::setDarkTheme(bool dark)
{
    setValue(QString::fromLatin1(kDarkThemeKey), dark);
}

} // namespace pcv::platform
