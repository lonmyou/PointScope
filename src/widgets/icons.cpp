#include "icons.h"

#include "pcv/platform/theme.h"

#include <QByteArray>
#include <QFile>
#include <QHash>
#include <QPainter>
#include <QPixmap>
#include <QSvgRenderer>

// Q_INIT_RESOURCE must live in the global namespace.
static void pcvInitIconResources()
{
    Q_INIT_RESOURCE(icons);
}

namespace pcv::ui {

void ensureUiResources()
{
    static const bool initialized = []() {
        pcvInitIconResources();
        return true;
    }();
    Q_UNUSED(initialized);
}

namespace {

QColor tokenColor(const char* token, const QColor& fallback)
{
    const QColor c = pcv::platform::ThemeManager::instance().color(QString::fromLatin1(token));
    return c.isValid() ? c : fallback;
}

QPixmap renderSvg(const QByteArray& data, const QColor& color, int size)
{
    QSvgRenderer renderer(data);
    if (!renderer.isValid()) {
        return QPixmap();
    }
    const qreal dpr = 2.0;
    QPixmap pm(QSize(size, size) * dpr);
    pm.setDevicePixelRatio(dpr);
    pm.fill(Qt::transparent);
    QPainter painter(&pm);
    painter.setRenderHint(QPainter::Antialiasing, true);
    renderer.render(&painter, QRectF(0, 0, size, size));
    painter.end();
    return pm;
}

} // namespace

QIcon uiIcon(const QString& name)
{
    ensureUiResources();
    if (name.isEmpty()) {
        return QIcon();
    }
    const int modeKey = pcv::platform::ThemeManager::instance().isDark() ? 1 : 0;
    static QHash<QString, QIcon> cache;
    const QString key = QString::number(modeKey) + QLatin1Char(':') + name;
    const auto cached = cache.constFind(key);
    if (cached != cache.constEnd()) {
        return cached.value();
    }

    QFile file(QStringLiteral(":/icons/%1.svg").arg(name));
    if (!file.open(QIODevice::ReadOnly)) {
        cache.insert(key, QIcon());
        return QIcon();
    }
    QByteArray raw = file.readAll();
    if (raw.isEmpty()) {
        cache.insert(key, QIcon());
        return QIcon();
    }

    const QColor normal = tokenColor("text", QColor("#E8EDF4"));
    const QColor disabled = tokenColor("textMuted", QColor("#93A0B4"));
    const QColor active = tokenColor("accent", QColor("#4C8DFF"));

    auto themed = [&](const QColor& color, int size) {
        QByteArray data = raw;
        data.replace("currentColor", color.name().toLatin1());
        return renderSvg(data, color, size);
    };

    QIcon icon;
    const int sizes[] = {16, 20, 24};
    for (int size : sizes) {
        icon.addPixmap(themed(normal, size), QIcon::Normal, QIcon::Off);
        icon.addPixmap(themed(active, size), QIcon::Normal, QIcon::On);
        icon.addPixmap(themed(active, size), QIcon::Active, QIcon::Off);
        icon.addPixmap(themed(disabled, size), QIcon::Disabled, QIcon::Off);
        icon.addPixmap(themed(disabled, size), QIcon::Disabled, QIcon::On);
    }
    cache.insert(key, icon);
    return icon;
}

} // namespace pcv::ui
