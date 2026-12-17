#include "document_p.h"

#include <algorithm>
#include <utility>

namespace pcv {
namespace detail {

namespace {

class AddLayerCommand : public QUndoCommand {
public:
    AddLayerCommand(DocState* state, Layer layer, int index, bool makeActive)
        : QUndoCommand(QStringLiteral("添加图层"))
        , state_(state)
        , layer_(std::move(layer))
        , index_(index)
        , makeActive_(makeActive)
        , oldActive_(state->activeId)
    {
    }

    LayerId layerId() const { return layer_.id; }

    void redo() override
    {
        const int pos = std::clamp(index_, 0, static_cast<int>(state_->layers.size()));
        state_->layers.insert(state_->layers.begin() + pos, layer_);
        state_->emitLayerAdded(layer_.id);
        if (makeActive_ && state_->activeId != layer_.id) {
            state_->activeId = layer_.id;
            state_->emitActiveLayerChanged(layer_.id);
        }
    }

    void undo() override
    {
        const int pos = state_->indexOf(layer_.id);
        if (pos < 0)
            return;
        state_->layers.erase(state_->layers.begin() + pos);
        state_->emitLayerRemoved(layer_.id);
        if (state_->activeId != oldActive_) {
            state_->activeId = oldActive_;
            state_->emitActiveLayerChanged(oldActive_);
        }
    }

private:
    DocState* state_;
    Layer layer_;
    int index_;
    bool makeActive_;
    LayerId oldActive_;
};

class RemoveLayerCommand : public QUndoCommand {
public:
    RemoveLayerCommand(DocState* state, LayerId id)
        : QUndoCommand(QStringLiteral("删除图层"))
        , state_(state)
        , id_(id)
        , oldActive_(state->activeId)
    {
        index_ = state->indexOf(id);
        const Layer* layer = state->find(id);
        if (layer)
            snapshot_ = *layer;
    }

    void redo() override
    {
        const int pos = state_->indexOf(id_);
        if (pos < 0)
            return;
        LayerId nextActive = state_->activeId;
        if (state_->activeId == id_) {
            if (pos + 1 < static_cast<int>(state_->layers.size()))
                nextActive = state_->layers[static_cast<size_t>(pos + 1)].id;
            else if (pos > 0)
                nextActive = state_->layers[static_cast<size_t>(pos - 1)].id;
            else
                nextActive = kInvalidLayerId;
        }
        state_->layers.erase(state_->layers.begin() + pos);
        state_->emitLayerRemoved(id_);
        if (state_->activeId != nextActive) {
            state_->activeId = nextActive;
            state_->emitActiveLayerChanged(nextActive);
        }
    }

    void undo() override
    {
        const int pos = std::clamp(index_, 0, static_cast<int>(state_->layers.size()));
        state_->layers.insert(state_->layers.begin() + pos, snapshot_);
        state_->emitLayerAdded(id_);
        if (state_->activeId != oldActive_) {
            state_->activeId = oldActive_;
            state_->emitActiveLayerChanged(oldActive_);
        }
    }

private:
    DocState* state_;
    LayerId id_;
    Layer snapshot_;
    int index_ = -1;
    LayerId oldActive_;
};

class RenameLayerCommand : public QUndoCommand {
public:
    RenameLayerCommand(DocState* state, LayerId id, const QString& newName)
        : QUndoCommand(QStringLiteral("重命名图层"))
        , state_(state)
        , id_(id)
        , newName_(newName)
    {
        const Layer* layer = state->find(id);
        if (layer)
            oldName_ = layer->name;
    }

    void redo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->name = newName_;
        state_->emitLayerChanged(id_, LayerChange::Metadata);
    }

    void undo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->name = oldName_;
        state_->emitLayerChanged(id_, LayerChange::Metadata);
    }

private:
    DocState* state_;
    LayerId id_;
    QString oldName_;
    QString newName_;
};

class SetVisibleCommand : public QUndoCommand {
public:
    SetVisibleCommand(DocState* state, LayerId id, bool visible)
        : QUndoCommand(visible ? QStringLiteral("显示图层") : QStringLiteral("隐藏图层"))
        , state_(state)
        , id_(id)
        , newVisible_(visible)
    {
        const Layer* layer = state->find(id);
        if (layer)
            oldVisible_ = layer->visible;
    }

    void redo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->visible = newVisible_;
        state_->emitLayerChanged(id_, LayerChange::Visibility);
    }

    void undo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->visible = oldVisible_;
        state_->emitLayerChanged(id_, LayerChange::Visibility);
    }

private:
    DocState* state_;
    LayerId id_;
    bool oldVisible_ = true;
    bool newVisible_ = true;
};

class SetPointSizeCommand : public QUndoCommand {
public:
    SetPointSizeCommand(DocState* state, LayerId id, float size)
        : QUndoCommand(QStringLiteral("修改点大小"))
        , state_(state)
        , id_(id)
        , newSize_(size)
    {
        const Layer* layer = state->find(id);
        if (layer)
            oldSize_ = layer->pointSize;
    }

    void redo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->pointSize = newSize_;
        state_->emitLayerChanged(id_, LayerChange::Appearance);
    }

    void undo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->pointSize = oldSize_;
        state_->emitLayerChanged(id_, LayerChange::Appearance);
    }

private:
    DocState* state_;
    LayerId id_;
    float oldSize_ = 2.0f;
    float newSize_ = 2.0f;
};

class SetOpacityCommand : public QUndoCommand {
public:
    SetOpacityCommand(DocState* state, LayerId id, float opacity)
        : QUndoCommand(QStringLiteral("修改不透明度"))
        , state_(state)
        , id_(id)
        , newOpacity_(opacity)
    {
        const Layer* layer = state->find(id);
        if (layer)
            oldOpacity_ = layer->opacity;
    }

    void redo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->opacity = newOpacity_;
        state_->emitLayerChanged(id_, LayerChange::Appearance);
    }

    void undo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->opacity = oldOpacity_;
        state_->emitLayerChanged(id_, LayerChange::Appearance);
    }

private:
    DocState* state_;
    LayerId id_;
    float oldOpacity_ = 1.0f;
    float newOpacity_ = 1.0f;
};

class SetColorConfigCommand : public QUndoCommand {
public:
    SetColorConfigCommand(DocState* state, LayerId id, const ColorConfig& config)
        : QUndoCommand(QStringLiteral("修改颜色设置"))
        , state_(state)
        , id_(id)
        , newConfig_(config)
    {
        const Layer* layer = state->find(id);
        if (layer)
            oldConfig_ = layer->color;
    }

    void redo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->color = newConfig_;
        state_->emitLayerChanged(id_, LayerChange::Color);
    }

    void undo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->color = oldConfig_;
        state_->emitLayerChanged(id_, LayerChange::Color);
    }

private:
    DocState* state_;
    LayerId id_;
    ColorConfig oldConfig_;
    ColorConfig newConfig_;
};

class SetHiddenLabelsCommand : public QUndoCommand {
public:
    SetHiddenLabelsCommand(DocState* state, LayerId id, const QSet<qint32>& hiddenLabels)
        : QUndoCommand(QStringLiteral("修改隐藏实例"))
        , state_(state)
        , id_(id)
        , newHidden_(hiddenLabels)
    {
        const Layer* layer = state->find(id);
        if (layer)
            oldHidden_ = layer->hiddenLabels;
    }

    void redo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->hiddenLabels = newHidden_;
        state_->emitLayerChanged(id_, LayerChange::Visibility);
    }

    void undo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->hiddenLabels = oldHidden_;
        state_->emitLayerChanged(id_, LayerChange::Visibility);
    }

private:
    DocState* state_;
    LayerId id_;
    QSet<qint32> oldHidden_;
    QSet<qint32> newHidden_;
};

class RemoveSelectedPointsCommand : public QUndoCommand {
public:
    RemoveSelectedPointsCommand(DocState* state, LayerId id, PointCloudData::Ptr newData,
                                const std::vector<quint8>& newHidden)
        : QUndoCommand(QStringLiteral("移除选中点"))
        , state_(state)
        , id_(id)
        , newData_(std::move(newData))
        , newHidden_(newHidden)
    {
        const Layer* layer = state->find(id);
        if (layer) {
            oldData_ = layer->data;
            oldHidden_ = layer->hidden;
            oldSelected_ = layer->selected;
        }
    }

    void redo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->data = newData_;
        layer->hidden = newHidden_;
        layer->selected.clear();
        state_->emitLayerChanged(id_, LayerChange::Geometry | LayerChange::Selection);
        state_->emitSelectionChanged(id_);
    }

    void undo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->data = oldData_;
        layer->hidden = oldHidden_;
        layer->selected = oldSelected_;
        state_->emitLayerChanged(id_, LayerChange::Geometry | LayerChange::Selection);
        state_->emitSelectionChanged(id_);
    }

private:
    DocState* state_;
    LayerId id_;
    PointCloudData::Ptr oldData_;
    PointCloudData::Ptr newData_;
    std::vector<quint8> oldHidden_;
    std::vector<quint8> newHidden_;
    std::vector<quint8> oldSelected_;
};

class HideSelectedPointsCommand : public QUndoCommand {
public:
    HideSelectedPointsCommand(DocState* state, LayerId id, const std::vector<quint8>& newHidden)
        : QUndoCommand(QStringLiteral("隐藏选中点"))
        , state_(state)
        , id_(id)
        , newHidden_(newHidden)
    {
        const Layer* layer = state->find(id);
        if (layer) {
            oldHidden_ = layer->hidden;
            oldSelected_ = layer->selected;
        }
    }

    void redo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->hidden = newHidden_;
        layer->selected.clear();
        state_->emitLayerChanged(id_, LayerChange::Visibility | LayerChange::Selection);
        state_->emitSelectionChanged(id_);
    }

    void undo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->hidden = oldHidden_;
        layer->selected = oldSelected_;
        state_->emitLayerChanged(id_, LayerChange::Visibility | LayerChange::Selection);
        state_->emitSelectionChanged(id_);
    }

private:
    DocState* state_;
    LayerId id_;
    std::vector<quint8> oldHidden_;
    std::vector<quint8> newHidden_;
    std::vector<quint8> oldSelected_;
};

class ShowAllPointsCommand : public QUndoCommand {
public:
    explicit ShowAllPointsCommand(DocState* state, LayerId id)
        : QUndoCommand(QStringLiteral("显示全部点"))
        , state_(state)
        , id_(id)
    {
        const Layer* layer = state->find(id);
        if (layer) {
            oldHidden_ = layer->hidden;
            oldHiddenLabels_ = layer->hiddenLabels;
        }
    }

    void redo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->hidden.clear();
        layer->hiddenLabels.clear();
        state_->emitLayerChanged(id_, LayerChange::Visibility);
    }

    void undo() override
    {
        Layer* layer = state_->find(id_);
        if (!layer)
            return;
        layer->hidden = oldHidden_;
        layer->hiddenLabels = oldHiddenLabels_;
        state_->emitLayerChanged(id_, LayerChange::Visibility);
    }

private:
    DocState* state_;
    LayerId id_;
    std::vector<quint8> oldHidden_;
    QSet<qint32> oldHiddenLabels_;
};

} // namespace

LayerId pushAddLayer(DocState* state, Layer layer, int index, bool makeActive)
{
    if (layer.id == kInvalidLayerId)
        layer.id = state->allocId();
    const LayerId id = layer.id;
    state->stack->push(new AddLayerCommand(state, std::move(layer), index, makeActive));
    return id;
}

void pushRemoveLayer(DocState* state, LayerId id)
{
    state->stack->push(new RemoveLayerCommand(state, id));
}

void pushRenameLayer(DocState* state, LayerId id, const QString& name)
{
    state->stack->push(new RenameLayerCommand(state, id, name));
}

void pushSetLayerVisible(DocState* state, LayerId id, bool visible)
{
    state->stack->push(new SetVisibleCommand(state, id, visible));
}

void pushSetLayerPointSize(DocState* state, LayerId id, float size)
{
    state->stack->push(new SetPointSizeCommand(state, id, size));
}

void pushSetLayerOpacity(DocState* state, LayerId id, float opacity)
{
    state->stack->push(new SetOpacityCommand(state, id, opacity));
}

void pushSetLayerColorConfig(DocState* state, LayerId id, const ColorConfig& config)
{
    state->stack->push(new SetColorConfigCommand(state, id, config));
}

void pushSetLayerHiddenLabels(DocState* state, LayerId id, const QSet<qint32>& hiddenLabels)
{
    state->stack->push(new SetHiddenLabelsCommand(state, id, hiddenLabels));
}

void pushRemoveSelectedPoints(DocState* state, LayerId id, PointCloudData::Ptr newData,
                              const std::vector<quint8>& newHidden)
{
    state->stack->push(new RemoveSelectedPointsCommand(state, id, std::move(newData), newHidden));
}

void pushHideSelectedPoints(DocState* state, LayerId id, const std::vector<quint8>& newHidden)
{
    state->stack->push(new HideSelectedPointsCommand(state, id, newHidden));
}

void pushShowAllPoints(DocState* state, LayerId id)
{
    state->stack->push(new ShowAllPointsCommand(state, id));
}

} // namespace detail
} // namespace pcv
