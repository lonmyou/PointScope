#pragma once

#include <QColor>
#include <QMetaType>
#include <QObject>
#include <memory>
#include <QString>

class QApplication;

namespace pcv::platform {

enum class ThemeMode {
    Dark,
    Light,
};

/**
 * Central theme service. Applies application stylesheet/palette from resources and exposes
 * color tokens for custom-painted widgets (viewport overlays).
 *
 * Valid token names: "background", "panel", "surface", "border", "text", "textMuted",
 * "accent", "selection", "success", "warning", "danger". Unknown tokens return
 * QColor(Qt::magenta) to make mistakes visible in tests? No: return QColor(Qt::transparent)
 * is misleading; unknown returns QColor() invalid. Documented test valid tokens.
 */
class ThemeManager : public QObject {
    Q_OBJECT
public:
    static ThemeManager& instance();
    /** Applies theme to app (qApp when null), emits themeChanged when mode/theme applied. */
    void applyTheme(ThemeMode mode, QApplication* app = nullptr);
    void setTheme(ThemeMode mode); // convenience: applyTheme(mode, qApp)
    ThemeMode currentMode() const;
    bool isDark() const;
    QColor color(const QString& token) const;

signals:
    void themeChanged(pcv::platform::ThemeMode mode);

private:
    explicit ThemeManager(QObject* parent = nullptr);
    ~ThemeManager() override;
    ThemeManager(const ThemeManager&) = delete;
    ThemeManager& operator=(const ThemeManager&) = delete;
    struct Private;
    std::unique_ptr<Private> d;
};

} // namespace pcv::platform

Q_DECLARE_METATYPE(pcv::platform::ThemeMode)
