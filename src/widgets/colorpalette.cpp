#include "colorpalette.h"

#include "pcv/platform/theme.h"

#include <QLabel>
#include <QLocale>
#include <QPixmap>
#include <QPainter>
#include <algorithm>
#include <cmath>

namespace pcv::ui {

namespace {

struct ColorStop {
    float t;
    QRgb rgb;
};

QColor sampleStops(const QVector<ColorStop>& stops, float t)
{
    if (stops.isEmpty()) {
        return QColor(Qt::white);
    }
    if (t <= stops.first().t) {
        return QColor::fromRgb(stops.first().rgb);
    }
    if (t >= stops.last().t) {
        return QColor::fromRgb(stops.last().rgb);
    }
    for (int i = 1; i < stops.size(); ++i) {
        if (t <= stops[i].t) {
            const ColorStop& a = stops[i - 1];
            const ColorStop& b = stops[i];
            const float span = b.t - a.t;
            const float f = span > 1e-6f ? (t - a.t) / span : 0.0f;
            const QColor ca = QColor::fromRgb(a.rgb);
            const QColor cb = QColor::fromRgb(b.rgb);
            return QColor::fromRgbF(ca.redF() + (cb.redF() - ca.redF()) * f,
                                    ca.greenF() + (cb.greenF() - ca.greenF()) * f,
                                    ca.blueF() + (cb.blueF() - ca.blueF()) * f);
        }
    }
    return QColor::fromRgb(stops.last().rgb);
}

} // namespace

const QVector<QColor>& labelPalette()
{
    static const QVector<QColor> colors = {
        QColor("#4E79A7"), QColor("#F28E2B"), QColor("#E15759"), QColor("#76B7B2"),
        QColor("#59A14F"), QColor("#EDC948"), QColor("#B07AA1"), QColor("#FF9DA7"),
        QColor("#9C755F"), QColor("#BAB0AC"), QColor("#1F77B4"), QColor("#FF7F0E"),
        QColor("#2CA02C"), QColor("#D62728"), QColor("#9467BD"), QColor("#8C564B"),
        QColor("#E377C2"), QColor("#7F7F7F"), QColor("#BCBD22"), QColor("#17BECF"),
    };
    return colors;
}

QColor labelPaletteColor(int index)
{
    const auto& palette = labelPalette();
    if (palette.isEmpty()) {
        return QColor("#4C8DFF");
    }
    const int count = palette.size();
    const int wrapped = ((index % count) + count) % count;
    return palette.at(wrapped);
}

QColor colormapColor(pcv::Colormap cmap, float t)
{
    t = std::clamp(t, 0.0f, 1.0f);
    switch (cmap) {
    case pcv::Colormap::Viridis: {
        static const QVector<ColorStop> stops = {
            {0.00f, qRgb(0x44, 0x01, 0x54)}, {0.25f, qRgb(0x3B, 0x52, 0x8B)},
            {0.50f, qRgb(0x21, 0x91, 0x8C)}, {0.75f, qRgb(0x5E, 0xC9, 0x62)},
            {1.00f, qRgb(0xFD, 0xE7, 0x25)},
        };
        return sampleStops(stops, t);
    }
    case pcv::Colormap::Turbo: {
        static const QVector<ColorStop> stops = {
            {0.00f, qRgb(0x30, 0x12, 0x3B)}, {0.14f, qRgb(0x46, 0x62, 0xD7)},
            {0.28f, qRgb(0x36, 0xAA, 0xF0)}, {0.42f, qRgb(0x1A, 0xE4, 0xB6)},
            {0.57f, qRgb(0x72, 0xFE, 0x5E)}, {0.71f, qRgb(0xC8, 0xEF, 0x34)},
            {0.85f, qRgb(0xFA, 0xBA, 0x39)}, {1.00f, qRgb(0x7A, 0x04, 0x03)},
        };
        return sampleStops(stops, t);
    }
    case pcv::Colormap::Plasma: {
        static const QVector<ColorStop> stops = {
            {0.00f, qRgb(0x0D, 0x08, 0x87)}, {0.25f, qRgb(0x6A, 0x00, 0xA8)},
            {0.50f, qRgb(0xB1, 0x2A, 0x90)}, {0.75f, qRgb(0xE1, 0x64, 0x62)},
            {1.00f, qRgb(0xFC, 0xA6, 0x36)},
        };
        return sampleStops(stops, t);
    }
    case pcv::Colormap::Thermal: {
        static const QVector<ColorStop> stops = {
            {0.00f, qRgb(0x1A, 0x33, 0x99)}, {0.25f, qRgb(0x6D, 0x3B, 0xB5)},
            {0.50f, qRgb(0xC8, 0x3E, 0x6B)}, {0.75f, qRgb(0xF1, 0x78, 0x29)},
            {1.00f, qRgb(0xF7, 0xE2, 0x25)},
        };
        return sampleStops(stops, t);
    }
    case pcv::Colormap::Grayscale: {
        const int v = static_cast<int>(std::lround(t * 255.0f));
        return QColor(v, v, v);
    }
    }
    return QColor("#4C8DFF");
}

QColor toQColor(const pcv::Color3u8& color)
{
    return QColor(color.r, color.g, color.b);
}

pcv::Color3u8 toColor3u8(const QColor& color)
{
    pcv::Color3u8 out;
    out.r = static_cast<quint8>(std::clamp(color.red(), 0, 255));
    out.g = static_cast<quint8>(std::clamp(color.green(), 0, 255));
    out.b = static_cast<quint8>(std::clamp(color.blue(), 0, 255));
    return out;
}

QColor layerIndicatorColor(const pcv::Layer& layer)
{
    const QColor accent = pcv::platform::ThemeManager::instance().color(QStringLiteral("accent"));
    const QColor fallback = accent.isValid() ? accent : QColor("#4C8DFF");
    switch (layer.color.mode) {
    case pcv::ColorMode::Single:
        return toQColor(layer.color.singleColor);
    case pcv::ColorMode::Rgb:
        if (layer.data && layer.data->hasColors() && !layer.data->colors().empty()) {
            return toQColor(layer.data->colors().front());
        }
        return fallback;
    case pcv::ColorMode::Scalar:
        return colormapColor(layer.color.colormap, 0.62f);
    case pcv::ColorMode::Label:
        return labelPaletteColor(0);
    }
    return fallback;
}

QIcon colorSwatchIcon(const QColor& color, int size)
{
    QPixmap pm(size, size);
    pm.fill(Qt::transparent);
    QPainter painter(&pm);
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setPen(QPen(QColor(0, 0, 0, 60), 1));
    painter.setBrush(color);
    painter.drawRoundedRect(QRectF(0.5, 0.5, size - 1.0, size - 1.0), 3.0, 3.0);
    painter.end();
    return QIcon(pm);
}

void applyColorSwatch(QLabel* label, const QColor& color)
{
    if (!label) {
        return;
    }
    const QColor border = pcv::platform::ThemeManager::instance().color(QStringLiteral("border"));
    const QString borderColor = border.isValid() ? border.name() : QStringLiteral("#2A3342");
    label->setStyleSheet(QStringLiteral("QLabel { background-color: %1; border: 1px solid %2; border-radius: 4px; }")
                             .arg(color.name(), borderColor));
}

QString formatCount(quint64 count)
{
    static const QLocale locale(QLocale::Chinese, QLocale::China);
    return locale.toString(static_cast<qulonglong>(count));
}

QString formatCoord(double value, int decimals)
{
    if (!std::isfinite(value)) {
        return QStringLiteral("—");
    }
    return QString::number(value, 'f', decimals);
}

QString formatMatrix4(const pcv::Mat4d& matrix)
{
    QStringList rows;
    rows.reserve(4);
    for (int r = 0; r < 4; ++r) {
        QStringList cols;
        cols.reserve(4);
        for (int c = 0; c < 4; ++c) {
            cols << QString::number(matrix(r, c), 'f', 6);
        }
        rows << QStringLiteral("[ %1 ]").arg(cols.join(QStringLiteral("  ")));
    }
    return rows.join(QLatin1Char('\n'));
}

QString categoryDisplayName(const QString& category)
{
    if (category == QLatin1String("normals")) {
        return QStringLiteral("法线");
    }
    if (category == QLatin1String("filter")) {
        return QStringLiteral("滤波");
    }
    if (category == QLatin1String("segmentation")) {
        return QStringLiteral("分割");
    }
    if (category == QLatin1String("registration")) {
        return QStringLiteral("配准");
    }
    if (category.isEmpty()) {
        return QStringLiteral("其他");
    }
    return category;
}

} // namespace pcv::ui
