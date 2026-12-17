#pragma once

#include "pcv/core/point_cloud.h"

#include <QSet>
#include <QString>
#include <vector>

namespace pcv {

enum class ColorMode {
    Single,
    Rgb,
    Scalar,
    Label,
};

enum class Colormap {
    Viridis,
    Turbo,
    Plasma,
    Thermal,
    Grayscale,
};

inline QString colorModeDisplayName(ColorMode mode)
{
    switch (mode) {
    case ColorMode::Single:
        return QStringLiteral("单色");
    case ColorMode::Rgb:
        return QStringLiteral("原始 RGB");
    case ColorMode::Scalar:
        return QStringLiteral("标量/高程渐变");
    case ColorMode::Label:
        return QStringLiteral("按实例");
    }
    return QStringLiteral("单色");
}

inline QString colormapDisplayName(Colormap cmap)
{
    switch (cmap) {
    case Colormap::Viridis:
        return QStringLiteral("Viridis");
    case Colormap::Turbo:
        return QStringLiteral("Turbo");
    case Colormap::Plasma:
        return QStringLiteral("Plasma");
    case Colormap::Thermal:
        return QStringLiteral("Thermal");
    case Colormap::Grayscale:
        return QStringLiteral("灰度");
    }
    return QStringLiteral("Viridis");
}

struct ColorConfig {
    ColorMode mode = ColorMode::Scalar;
    Color3u8 singleColor{0x4C, 0x8D, 0xFF};
    /** Virtual "elevation" or one of PointCloudData::scalarFields(). */
    QString scalarField = QStringLiteral("elevation");
    /** One of PointCloudData::labelFields(); empty selects the first available field. */
    QString labelField;
    Colormap colormap = Colormap::Viridis;
    bool autoRange = true;
    /** Manual scalar range, used when autoRange == false. */
    float rangeMin = 0.0f;
    float rangeMax = 1.0f;
};

/**
 * Layer document state. Owned by Document; id is assigned by Document and stable for
 * the lifetime of the layer.
 *
 * hidden: empty (none hidden) or size == pointCount, non-zero means hidden.
 * selected: empty (none selected) or size == pointCount, non-zero means selected.
 *   Selection is runtime state and is not recorded as an undoable edit by itself.
 * hiddenLabels: label ids hidden for the layer's active labelField.
 * previewTransform: non-destructive world-space display transform (registration preview).
 */
struct Layer {
    LayerId id = kInvalidLayerId;
    QString name;
    LayerKind kind = LayerKind::Imported;
    PointCloudData::Ptr data;
    bool visible = true;
    float pointSize = 2.0f;
    float opacity = 1.0f;
    ColorConfig color;
    std::vector<quint8> hidden;
    QSet<qint32> hiddenLabels;
    std::vector<quint8> selected;
    bool hasPreviewTransform = false;
    Mat4d previewTransform;

    size_t pointCount() const { return data ? data->size() : 0; }
    bool isPointHidden(size_t i) const { return i < hidden.size() && hidden[i] != 0; }
    bool isPointSelected(size_t i) const { return i < selected.size() && selected[i] != 0; }
};

} // namespace pcv
