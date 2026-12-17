#pragma once

#include "pcv/core/layer.h"

#include <QList>
#include <QObject>
#include <QSet>
#include <QString>
#include <memory>

class QUndoStack;

namespace pcv {

enum class LayerChange : quint32 {
    None = 0,
    Geometry = 1u << 0,   // point cloud payload replaced
    Visibility = 1u << 1, // layer.visible, hidden mask or hiddenLabels changed
    Appearance = 1u << 2, // pointSize or opacity changed
    Color = 1u << 3,      // color configuration changed
    Selection = 1u << 4,  // selection mask changed (runtime or via command)
    Transform = 1u << 5,  // previewTransform changed
    Metadata = 1u << 6,   // name or kind changed
};
Q_DECLARE_FLAGS(LayerChangeFlags, LayerChange)
Q_DECLARE_OPERATORS_FOR_FLAGS(LayerChangeFlags)

/**
 * GUI-thread document model.
 *
 * Rules:
 * - All methods and signal handlers run on the GUI thread.
 * - Every undoable method pushes exactly one command onto undoStack() (unless it is a no-op
 *   or rejects invalid input). Undo/redo emit the same change signals as the forward edit.
 * - Signals are emitted synchronously after state has been updated.
 * - setSelection/setActiveLayer/setPreviewTransform are runtime operations and are not
 *   pushed onto the undo stack.
 */
class Document : public QObject {
    Q_OBJECT
public:
    explicit Document(QObject* parent = nullptr);
    ~Document() override;

    QUndoStack* undoStack() const;

    // ---- Queries ----
    QList<LayerId> layerIds() const;
    int layerCount() const;
    /** Returns nullptr for unknown id. Pointer is valid until a Document mutation on the
     *  GUI thread; consumers must re-query after signals. */
    const Layer* layer(LayerId id) const;
    LayerId activeLayerId() const;
    size_t totalPointCount() const;
    size_t visiblePointCount() const;
    /** First layer with this name, or kInvalidLayerId. */
    LayerId layerIdByName(const QString& name) const;
    /** Returns base if unused, otherwise "base 2", "base 3", ... (first unused). */
    QString uniqueLayerName(const QString& base) const;
    size_t selectedCount(LayerId id) const;

    // ---- Undoable operations ----
    /** Assigns a new id, rejects null data (returns kInvalidLayerId), normalizes mask sizes.
     *  Inserts after the active layer when one exists, otherwise appends. If makeActive,
     *  active layer becomes the new layer. Emits layerAdded (and activeLayerChanged). */
    LayerId addLayer(Layer layer, bool makeActive = true);
    /**
     * Algorithm/edit result helper: assigns a new id to result (name is made unique),
     * optionally hides inputId, adds result as one undoable macro, and makes it active.
     * Hiding the input layer participates in the same undo step.
     */
    LayerId addResultLayer(LayerId inputId, Layer result, bool hideInput = true,
                           bool makeActive = true);
    void removeLayer(LayerId id);
    /** Copies data (shared), metadata, color, visibility and hidden mask; clears selection and
     *  preview; name becomes unique "name 副本"; inserted after source; becomes active.
     *  Returns new id or kInvalidLayerId. */
    LayerId duplicateLayer(LayerId id);
    void renameLayer(LayerId id, const QString& name);
    void setLayerVisible(LayerId id, bool visible);
    void setLayerPointSize(LayerId id, float size);
    void setLayerOpacity(LayerId id, float opacity);
    void setLayerColorConfig(LayerId id, const ColorConfig& config);
    void setLayerHiddenLabels(LayerId id, const QSet<qint32>& hiddenLabels);
    /**
     * Crops id to worldBox; keepInside selects points inside (inclusive), otherwise outside.
     * Result: new layer kind Cropped, name unique "<name> 裁剪", color config copied, hidden
     * mask subset, selection empty. Input is hidden in the same undo step. No-op and returns
     * kInvalidLayerId when source missing, box invalid/non-finite, or result has zero points.
     */
    LayerId cropLayer(LayerId id, const Bounds& worldBox, bool keepInside);
    /**
     * Extracts selected points of id to a new layer (kind Derived, name = provided non-empty
     * unique name or unique "<name> 选中"), input remains visible, new layer becomes active.
     * No-op and returns kInvalidLayerId when nothing is selected.
     */
    LayerId extractSelected(LayerId id, const QString& name = QString());
    /**
     * Removes selected points from id in place (same layer id/name/kind/data fields).
     * Undo restores previous data, hidden mask and selection. No-op if no selection.
     */
    void removeSelectedPoints(LayerId id);
    /** Hides selected points (hidden mask = 1), clears selection. Undo restores both. */
    void hideSelectedPoints(LayerId id);
    /** Clears per-point hidden mask and hiddenLabels. Undoable; no-op when nothing is hidden.
     *  Does not change Layer::visible. */
    void showAllPoints(LayerId id);

    // ---- Runtime (non-undoable) operations ----
    void setActiveLayer(LayerId id);
    /** Mask size must equal layer point count; values normalized to 0/1. Otherwise ignored. */
    void setSelection(LayerId id, std::vector<quint8> selectedMask);
    /** Replaces selection with the given point indices; out-of-range ignored. */
    void setSelectionIndices(LayerId id, const QList<int>& indices);
    void clearSelection(LayerId id);
    /** Selects all selectable points: not point-hidden and not in hiddenLabels. */
    void selectAll(LayerId id);
    /** Inverts selection among selectable points; unselectable points become unselected. */
    void invertSelection(LayerId id);
    /** Sets or clears a non-destructive world-space preview transform. */
    void setPreviewTransform(LayerId id, const Mat4d* worldTransform);

signals:
    void layerAdded(pcv::LayerId id);
    void layerRemoved(pcv::LayerId id);
    void layerChanged(pcv::LayerId id, pcv::LayerChangeFlags flags);
    void activeLayerChanged(pcv::LayerId id);
    void selectionChanged(pcv::LayerId id);

private:
    struct Private;
    std::unique_ptr<Private> d;
};

} // namespace pcv
