#pragma once

#include "pcv/core/document.h"

#include <QUndoStack>
#include <vector>

namespace pcv {
namespace detail {

/** Internal mutable state of a Document shared with command implementations. */
struct DocState {
    Document* owner = nullptr;
    QUndoStack* stack = nullptr;
    std::vector<Layer> layers;
    LayerId activeId = kInvalidLayerId;
    quint64 nextId = 1;

    int indexOf(LayerId id) const;
    Layer* find(LayerId id);
    const Layer* find(LayerId id) const;
    LayerId allocId() { return nextId++; }
    QString uniqueLayerName(const QString& base) const;
    void normalizeMasks(Layer& layer) const;
    int insertionIndexAfterActive() const;
    bool isLabelHidden(const Layer& layer, size_t i) const;
    bool isSelectable(const Layer& layer, size_t i) const;

    void emitLayerAdded(LayerId id);
    void emitLayerRemoved(LayerId id);
    void emitLayerChanged(LayerId id, LayerChangeFlags flags);
    void emitActiveLayerChanged(LayerId id);
    void emitSelectionChanged(LayerId id);
};

// Commands push helpers (implemented in commands.cpp). Callers validate preconditions
// and ensure the requested change is not a no-op before calling.
LayerId pushAddLayer(DocState* state, Layer layer, int index, bool makeActive);
void pushRemoveLayer(DocState* state, LayerId id);
void pushRenameLayer(DocState* state, LayerId id, const QString& name);
void pushSetLayerVisible(DocState* state, LayerId id, bool visible);
void pushSetLayerPointSize(DocState* state, LayerId id, float size);
void pushSetLayerOpacity(DocState* state, LayerId id, float opacity);
void pushSetLayerColorConfig(DocState* state, LayerId id, const ColorConfig& config);
void pushSetLayerHiddenLabels(DocState* state, LayerId id, const QSet<qint32>& hiddenLabels);
void pushRemoveSelectedPoints(DocState* state, LayerId id, PointCloudData::Ptr newData,
                              const std::vector<quint8>& newHidden);
void pushHideSelectedPoints(DocState* state, LayerId id, const std::vector<quint8>& newHidden);
void pushShowAllPoints(DocState* state, LayerId id);

} // namespace detail
} // namespace pcv
