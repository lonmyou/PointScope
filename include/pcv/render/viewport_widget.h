#pragma once

#include "pcv/core/document.h"

#include <QImage>
#include <QSize>
#include <QWidget>
#include <memory>

namespace pcv::render {

/**
 * 3D viewport widget (VTK backend hidden behind PIMPL).
 *
 * Interaction contract (see docs/DEVELOPMENT_PLAN.md):
 * - Right-drag: orbit camera (any tool). Right-click without drag: no action in viewport
 *   (context menu optional).
 * - Middle-drag: pan. Wheel: zoom towards cursor. Left-drag in Browse: orbit.
 * - Pick: nearest visible point within 6 px of cursor.
 * - RectSelect / LassoSelect: left drag draws rubber band/lasso; selection computed on release.
 *   Default selects visible (occlusion-tested) points; setPenetrateSelection(true) skips
 *   occlusion. Shift adds, Ctrl subtracts, otherwise replaces. Esc clears selection.
 * - CropBox: left-drag handles of an axis-aligned box (no rotation). Overlay provides numeric
 *   X/Y/Z min/max fields, keep-inside/keep-outside choice, Apply and Cancel. Changing the box
 *   emits cropRegionChanged.
 * - Overlays owned by this widget: top-left tool bar, top-right view compass + ortho/persp +
 *   fit buttons, bottom-left colormap legend, bottom-center selection context bar, bottom-right
 *   cursor world coordinates, empty-state hint. Overlay uses platform theme tokens and follows
 *   Document signals.
 * - Viewport is a pure consumer of Document: edits go through Document public methods. VTK is
 *   never exposed in this header. Rendering only touches the GUI thread.
 * - When the first layer is added to an empty document, the camera fits all automatically.
 */
class ViewportWidget : public QWidget {
    Q_OBJECT
public:
    enum class Tool {
        Browse,
        Pick,
        RectSelect,
        LassoSelect,
        CropBox,
    };
    Q_ENUM(Tool)

    enum class ViewPreset {
        Top,
        Bottom,
        Front,
        Back,
        Left,
        Right,
        Iso,
    };
    Q_ENUM(ViewPreset)

    explicit ViewportWidget(QWidget* parent = nullptr);
    ~ViewportWidget() override;

    void setDocument(pcv::Document* document);
    pcv::Document* document() const;

    void setTool(Tool tool);
    Tool tool() const;

    void setPenetrateSelection(bool enabled);
    bool penetrateSelection() const;

    void fitAll();
    void fitLayer(pcv::LayerId id);
    void fitSelection();

    void setViewPreset(ViewPreset preset);
    void setOrthographic(bool orthographic);
    bool isOrthographic() const;

    /** Sets the current axis-aligned crop box (world coordinates) and shows it. */
    void setCropBox(const Bounds& boxWorld);
    Bounds cropBox() const;
    /** Applies crop to active layer via Document::cropLayer. Returns true when a layer was created. */
    bool applyCrop(bool keepInside);
    /** Hides the crop box overlay until CropBox tool is entered again. */
    void cancelCropBox();

    /** Switches overlay palette (also follows platform ThemeManager::themeChanged). */
    void setTheme(bool dark);

    /** Captures the rendered viewport (used by smoke tests/screenshots). */
    QImage captureImage(const QSize& size = QSize());

    /** True once the VTK render window has been initialized and a frame requested/rendered. */
    bool isReady() const;

signals:
    void toolChanged(pcv::render::ViewportWidget::Tool tool);
    void cursorWorldPositionChanged(bool valid, double x, double y, double z,
                                    pcv::LayerId layerId, qint64 pointIndex);
    void cropRegionChanged(const pcv::Bounds& box, qint64 insideCount, qint64 totalCount);
    void cameraChanged();

private:
    struct Private;
    std::unique_ptr<Private> d;
};

} // namespace pcv::render
