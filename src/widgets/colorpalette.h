#pragma once

#include "pcv/core/layer.h"
#include "pcv/core/types.h"

#include <QColor>
#include <QIcon>
#include <QString>
#include <QVector>

class QLabel;

namespace pcv::ui {

/** 20-colour categorical palette used for label/instance colouring and legends. */
const QVector<QColor>& labelPalette();
QColor labelPaletteColor(int index);

/** Sample the named colormap at t in [0, 1] (clamped). */
QColor colormapColor(pcv::Colormap cmap, float t);

/** Representative colour used for a layer card swatch. */
QColor layerIndicatorColor(const pcv::Layer& layer);

QColor toQColor(const pcv::Color3u8& color);
pcv::Color3u8 toColor3u8(const QColor& color);

QIcon colorSwatchIcon(const QColor& color, int size = 14);
/** Draws a rounded colour swatch on a label without affecting surrounding theme. */
void applyColorSwatch(QLabel* label, const QColor& color);

/** Formats a point count with locale grouping separators. */
QString formatCount(quint64 count);
QString formatCoord(double value, int decimals = 3);
/** Format a 4x4 column-major matrix as four rows with 6 decimals each. */
QString formatMatrix4(const pcv::Mat4d& matrix);

/** Chinese display names for algorithm categories. */
QString categoryDisplayName(const QString& category);

} // namespace pcv::ui
