#pragma once

#include <QVariant>
#include <QString>

namespace pcv::platform {

/** Thin typed wrapper around QSettings ("PCViewer", "PCViewer"). */
class AppSettings {
public:
    static AppSettings& instance();

    QVariant value(const QString& key, const QVariant& defaultValue = QVariant()) const;
    void setValue(const QString& key, const QVariant& value);
    void sync();

    QString lastOpenDirectory() const;
    void setLastOpenDirectory(const QString& dir);
    bool darkTheme() const; // default true
    void setDarkTheme(bool dark);

private:
    AppSettings();
};

} // namespace pcv::platform
