#include "document_p.h"

#include "pcv/core/point_cloud.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace pcv {

struct Document::Private {
    detail::DocState state;
};

namespace detail {

int DocState::indexOf(LayerId id) const
{
    if (id == kInvalidLayerId)
        return -1;
    for (size_t i = 0; i < layers.size(); ++i) {
        if (layers[i].id == id)
            return static_cast<int>(i);
    }
    return -1;
}

Layer* DocState::find(LayerId id)
{
    const int idx = indexOf(id);
    return idx >= 0 ? &layers[static_cast<size_t>(idx)] : nullptr;
}

const Layer* DocState::find(LayerId id) const
{
    const int idx = indexOf(id);
    return idx >= 0 ? &layers[static_cast<size_t>(idx)] : nullptr;
}

QString DocState::uniqueLayerName(const QString& base) const
{
    const QString prefix = base.isEmpty() ? QStringLiteral("图层") : base;
    auto used = [this](const QString& candidate) {
        for (const Layer& l : layers) {
            if (l.name == candidate)
                return true;
        }
        return false;
    };
    if (!used(prefix))
        return prefix;
    for (int i = 2;; ++i) {
        const QString candidate = QStringLiteral("%1 %2").arg(prefix).arg(i);
        if (!used(candidate))
            return candidate;
    }
}

void DocState::normalizeMasks(Layer& layer) const
{
    const size_t n = layer.pointCount();
    if (layer.hidden.size() != n) {
        layer.hidden.clear();
    } else {
        for (quint8& v : layer.hidden)
            v = v != 0 ? 1 : 0;
    }
    if (layer.selected.size() != n) {
        layer.selected.clear();
    } else {
        bool any = false;
        for (quint8& v : layer.selected) {
            v = v != 0 ? 1 : 0;
            if (v)
                any = true;
        }
        if (!any)
            layer.selected.clear();
    }
}

int DocState::insertionIndexAfterActive() const
{
    const int activeIdx = indexOf(activeId);
    if (activeIdx >= 0)
        return activeIdx + 1;
    return static_cast<int>(layers.size());
}

bool DocState::isLabelHidden(const Layer& layer, size_t i) const
{
    if (!layer.data || layer.hiddenLabels.isEmpty())
        return false;
    QString field = layer.color.labelField;
    if (field.isEmpty()) {
        const QStringList fields = layer.data->labelFields();
        if (fields.isEmpty())
            return false;
        field = fields.first();
    }
    if (!layer.data->hasLabels(field))
        return false;
    const std::vector<qint32>& values = layer.data->labels(field);
    if (i >= values.size())
        return false;
    return layer.hiddenLabels.contains(values[i]);
}

bool DocState::isSelectable(const Layer& layer, size_t i) const
{
    if (!layer.data || i >= layer.data->size())
        return false;
    if (layer.isPointHidden(i))
        return false;
    return !isLabelHidden(layer, i);
}

void DocState::emitLayerAdded(LayerId id)
{
    emit owner->layerAdded(id);
}

void DocState::emitLayerRemoved(LayerId id)
{
    emit owner->layerRemoved(id);
}

void DocState::emitLayerChanged(LayerId id, LayerChangeFlags flags)
{
    emit owner->layerChanged(id, flags);
}

void DocState::emitActiveLayerChanged(LayerId id)
{
    emit owner->activeLayerChanged(id);
}

void DocState::emitSelectionChanged(LayerId id)
{
    emit owner->selectionChanged(id);
}

} // namespace detail

namespace {

bool isFiniteBounds(const Bounds& b)
{
    return b.valid && std::isfinite(b.min.x) && std::isfinite(b.min.y) && std::isfinite(b.min.z) &&
           std::isfinite(b.max.x) && std::isfinite(b.max.y) && std::isfinite(b.max.z) &&
           b.min.x <= b.max.x && b.min.y <= b.max.y && b.min.z <= b.max.z;
}

bool colorConfigEqual(const ColorConfig& a, const ColorConfig& b)
{
    return a.mode == b.mode && a.singleColor.r == b.singleColor.r &&
           a.singleColor.g == b.singleColor.g && a.singleColor.b == b.singleColor.b &&
           a.scalarField == b.scalarField && a.labelField == b.labelField &&
           a.colormap == b.colormap && a.autoRange == b.autoRange && a.rangeMin == b.rangeMin &&
           a.rangeMax == b.rangeMax;
}

bool hasAnySelected(const Layer& layer)
{
    for (quint8 v : layer.selected) {
        if (v != 0)
            return true;
    }
    return false;
}

std::vector<quint8> subsetHidden(const Layer& source, const std::vector<size_t>& indices, size_t n)
{
    if (source.hidden.empty())
        return {};
    std::vector<quint8> out;
    out.reserve(indices.size());
    for (size_t idx : indices) {
        const bool hidden = idx < source.hidden.size() && source.hidden[idx] != 0;
        out.push_back(hidden ? 1 : 0);
    }
    Q_UNUSED(n);
    return out;
}

PointCloudData::Ptr subsetCloud(const PointCloudData& source, const std::vector<size_t>& indices)
{
    PointCloudBuilder builder;
    builder.setOrigin(source.origin());

    std::vector<Vec3f> points;
    points.reserve(indices.size());
    for (size_t idx : indices)
        points.push_back(source.points()[idx]);
    builder.setPoints(std::move(points));

    if (source.hasNormals()) {
        std::vector<Vec3f> normals;
        normals.reserve(indices.size());
        for (size_t idx : indices)
            normals.push_back(source.normals()[idx]);
        builder.setNormals(std::move(normals));
    }
    if (source.hasColors()) {
        std::vector<Color3u8> colors;
        colors.reserve(indices.size());
        for (size_t idx : indices)
            colors.push_back(source.colors()[idx]);
        builder.setColors(std::move(colors));
    }
    for (const QString& name : source.scalarFields()) {
        const std::vector<float>& src = source.scalars(name);
        std::vector<float> values;
        values.reserve(indices.size());
        for (size_t idx : indices)
            values.push_back(src[idx]);
        builder.setScalar(name, std::move(values));
    }
    for (const QString& name : source.labelFields()) {
        const std::vector<qint32>& src = source.labels(name);
        std::vector<qint32> values;
        values.reserve(indices.size());
        for (size_t idx : indices)
            values.push_back(src[idx]);
        builder.setLabels(name, std::move(values), source.labelNames(name));
    }
    return builder.build();
}

} // namespace

Document::Document(QObject* parent)
    : QObject(parent)
    , d(std::make_unique<Private>())
{
    d->state.owner = this;
    d->state.stack = new QUndoStack(this);
}

Document::~Document()
{
    // Destroy the undo stack (and its commands) while the document state is still alive.
    delete d->state.stack;
    d->state.stack = nullptr;
}

QUndoStack* Document::undoStack() const
{
    return d->state.stack;
}

QList<LayerId> Document::layerIds() const
{
    QList<LayerId> ids;
    ids.reserve(static_cast<int>(d->state.layers.size()));
    for (const Layer& l : d->state.layers)
        ids.append(l.id);
    return ids;
}

int Document::layerCount() const
{
    return static_cast<int>(d->state.layers.size());
}

const Layer* Document::layer(LayerId id) const
{
    return d->state.find(id);
}

LayerId Document::activeLayerId() const
{
    return d->state.activeId;
}

size_t Document::totalPointCount() const
{
    size_t total = 0;
    for (const Layer& l : d->state.layers)
        total += l.pointCount();
    return total;
}

size_t Document::visiblePointCount() const
{
    size_t total = 0;
    for (const Layer& l : d->state.layers) {
        if (!l.visible || !l.data)
            continue;
        const size_t n = l.data->size();
        for (size_t i = 0; i < n; ++i) {
            if (d->state.isSelectable(l, i))
                ++total;
        }
    }
    return total;
}

LayerId Document::layerIdByName(const QString& name) const
{
    for (const Layer& l : d->state.layers) {
        if (l.name == name)
            return l.id;
    }
    return kInvalidLayerId;
}

QString Document::uniqueLayerName(const QString& base) const
{
    return d->state.uniqueLayerName(base);
}

size_t Document::selectedCount(LayerId id) const
{
    const Layer* l = d->state.find(id);
    if (!l)
        return 0;
    size_t count = 0;
    for (quint8 v : l->selected) {
        if (v != 0)
            ++count;
    }
    return count;
}

LayerId Document::addLayer(Layer layer, bool makeActive)
{
    if (!layer.data)
        return kInvalidLayerId;
    Layer normalized = std::move(layer);
    d->state.normalizeMasks(normalized);
    normalized.id = d->state.allocId();
    const int index = d->state.insertionIndexAfterActive();
    return detail::pushAddLayer(&d->state, std::move(normalized), index, makeActive);
}

LayerId Document::addResultLayer(LayerId inputId, Layer result, bool hideInput, bool makeActive)
{
    if (!result.data)
        return kInvalidLayerId;

    Layer prepared = std::move(result);
    const QString base = prepared.name.trimmed().isEmpty() ? QStringLiteral("处理结果")
                                                           : prepared.name;
    prepared.name = d->state.uniqueLayerName(base);
    d->state.normalizeMasks(prepared);
    prepared.id = d->state.allocId();

    bool needHide = false;
    if (hideInput) {
        const Layer* input = d->state.find(inputId);
        needHide = input && input->visible;
    }
    const int index = d->state.insertionIndexAfterActive();
    const LayerId newId = prepared.id;

    QUndoStack* stack = d->state.stack;
    stack->beginMacro(QStringLiteral("添加处理结果"));
    if (needHide)
        detail::pushSetLayerVisible(&d->state, inputId, false);
    detail::pushAddLayer(&d->state, std::move(prepared), index, makeActive);
    stack->endMacro();
    return newId;
}

void Document::removeLayer(LayerId id)
{
    if (!d->state.find(id))
        return;
    detail::pushRemoveLayer(&d->state, id);
}

LayerId Document::duplicateLayer(LayerId id)
{
    const int srcIndex = d->state.indexOf(id);
    if (srcIndex < 0)
        return kInvalidLayerId;
    Layer copy = *d->state.find(id);
    copy.name = d->state.uniqueLayerName(copy.name + QStringLiteral(" 副本"));
    copy.selected.clear();
    copy.hasPreviewTransform = false;
    copy.previewTransform = Mat4d();
    d->state.normalizeMasks(copy);
    copy.id = d->state.allocId();
    return detail::pushAddLayer(&d->state, std::move(copy), srcIndex + 1, true);
}

void Document::renameLayer(LayerId id, const QString& name)
{
    const Layer* l = d->state.find(id);
    if (!l || l->name == name)
        return;
    detail::pushRenameLayer(&d->state, id, name);
}

void Document::setLayerVisible(LayerId id, bool visible)
{
    const Layer* l = d->state.find(id);
    if (!l || l->visible == visible)
        return;
    detail::pushSetLayerVisible(&d->state, id, visible);
}

void Document::setLayerPointSize(LayerId id, float size)
{
    const Layer* l = d->state.find(id);
    if (!l || !std::isfinite(size))
        return;
    const float clamped = std::clamp(size, 1.0f, 50.0f);
    if (l->pointSize == clamped)
        return;
    detail::pushSetLayerPointSize(&d->state, id, clamped);
}

void Document::setLayerOpacity(LayerId id, float opacity)
{
    const Layer* l = d->state.find(id);
    if (!l || !std::isfinite(opacity))
        return;
    const float clamped = std::clamp(opacity, 0.0f, 1.0f);
    if (l->opacity == clamped)
        return;
    detail::pushSetLayerOpacity(&d->state, id, clamped);
}

void Document::setLayerColorConfig(LayerId id, const ColorConfig& config)
{
    const Layer* l = d->state.find(id);
    if (!l || colorConfigEqual(l->color, config))
        return;
    detail::pushSetLayerColorConfig(&d->state, id, config);
}

void Document::setLayerHiddenLabels(LayerId id, const QSet<qint32>& hiddenLabels)
{
    const Layer* l = d->state.find(id);
    if (!l || l->hiddenLabels == hiddenLabels)
        return;
    detail::pushSetLayerHiddenLabels(&d->state, id, hiddenLabels);
}

LayerId Document::cropLayer(LayerId id, const Bounds& worldBox, bool keepInside)
{
    const Layer* source = d->state.find(id);
    if (!source || !source->data)
        return kInvalidLayerId;
    if (!isFiniteBounds(worldBox))
        return kInvalidLayerId;

    const PointCloudData& data = *source->data;
    const size_t n = data.size();
    std::vector<size_t> kept;
    kept.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const bool inside = worldBox.contains(data.worldPoint(i));
        if (inside == keepInside)
            kept.push_back(i);
    }
    if (kept.empty())
        return kInvalidLayerId;

    PointCloudData::Ptr newData = subsetCloud(data, kept);
    if (!newData)
        return kInvalidLayerId;

    Layer nl;
    nl.kind = LayerKind::Cropped;
    nl.name = d->state.uniqueLayerName(source->name + QStringLiteral(" 裁剪"));
    nl.data = newData;
    nl.visible = true;
    nl.pointSize = source->pointSize;
    nl.opacity = source->opacity;
    nl.color = source->color;
    nl.hiddenLabels = source->hiddenLabels;
    nl.hidden = subsetHidden(*source, kept, n);
    const bool sourceVisible = source->visible;

    nl.id = d->state.allocId();
    const LayerId newId = nl.id;
    const int index = d->state.insertionIndexAfterActive();
    QUndoStack* stack = d->state.stack;
    stack->beginMacro(QStringLiteral("裁剪图层"));
    if (sourceVisible)
        detail::pushSetLayerVisible(&d->state, id, false);
    detail::pushAddLayer(&d->state, std::move(nl), index, true);
    stack->endMacro();
    return newId;
}

LayerId Document::extractSelected(LayerId id, const QString& name)
{
    const Layer* source = d->state.find(id);
    if (!source || !source->data)
        return kInvalidLayerId;
    const size_t n = source->data->size();
    std::vector<size_t> kept;
    kept.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        if (source->isPointSelected(i))
            kept.push_back(i);
    }
    if (kept.empty())
        return kInvalidLayerId;

    PointCloudData::Ptr newData = subsetCloud(*source->data, kept);
    if (!newData)
        return kInvalidLayerId;

    Layer nl;
    nl.kind = LayerKind::Derived;
    if (!name.isEmpty())
        nl.name = d->state.uniqueLayerName(name);
    else
        nl.name = d->state.uniqueLayerName(source->name + QStringLiteral(" 选中"));
    nl.data = newData;
    nl.visible = true;
    nl.pointSize = source->pointSize;
    nl.opacity = source->opacity;
    nl.color = source->color;
    nl.hiddenLabels = source->hiddenLabels;
    nl.hidden = subsetHidden(*source, kept, n);

    nl.id = d->state.allocId();
    const LayerId newId = nl.id;
    const int index = d->state.insertionIndexAfterActive();
    detail::pushAddLayer(&d->state, std::move(nl), index, true);
    return newId;
}

void Document::removeSelectedPoints(LayerId id)
{
    const Layer* source = d->state.find(id);
    if (!source || !source->data)
        return;
    if (!hasAnySelected(*source))
        return;
    const PointCloudData& data = *source->data;
    const size_t n = data.size();
    std::vector<size_t> kept;
    kept.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        if (!source->isPointSelected(i))
            kept.push_back(i);
    }
    PointCloudData::Ptr newData = subsetCloud(data, kept);
    if (!newData)
        return;
    std::vector<quint8> newHidden = subsetHidden(*source, kept, n);
    detail::pushRemoveSelectedPoints(&d->state, id, std::move(newData), newHidden);
}

void Document::hideSelectedPoints(LayerId id)
{
    const Layer* source = d->state.find(id);
    if (!source || !source->data)
        return;
    if (!hasAnySelected(*source))
        return;
    const size_t n = source->data->size();
    std::vector<quint8> newHidden(n, 0);
    if (!source->hidden.empty()) {
        for (size_t i = 0; i < n; ++i)
            newHidden[i] = source->hidden[i] != 0 ? 1 : 0;
    }
    for (size_t i = 0; i < n; ++i) {
        if (source->isPointSelected(i))
            newHidden[i] = 1;
    }
    detail::pushHideSelectedPoints(&d->state, id, newHidden);
}

void Document::showAllPoints(LayerId id)
{
    const Layer* source = d->state.find(id);
    if (!source)
        return;
    bool anyHidden = !source->hiddenLabels.isEmpty();
    if (!anyHidden) {
        for (quint8 v : source->hidden) {
            if (v != 0) {
                anyHidden = true;
                break;
            }
        }
    }
    if (!anyHidden)
        return;
    detail::pushShowAllPoints(&d->state, id);
}

void Document::setActiveLayer(LayerId id)
{
    if (id == d->state.activeId)
        return;
    if (!d->state.find(id))
        return;
    d->state.activeId = id;
    d->state.emitActiveLayerChanged(id);
}

void Document::setSelection(LayerId id, std::vector<quint8> selectedMask)
{
    Layer* l = d->state.find(id);
    if (!l || !l->data)
        return;
    const size_t n = l->data->size();
    if (selectedMask.size() != n)
        return;
    for (size_t i = 0; i < n; ++i)
        selectedMask[i] = selectedMask[i] != 0 ? 1 : 0;
    bool any = false;
    for (quint8 v : selectedMask) {
        if (v) {
            any = true;
            break;
        }
    }
    if (!any)
        selectedMask.clear();
    const bool oldAny = hasAnySelected(*l);
    bool changed = oldAny != any;
    if (!changed && any) {
        if (l->selected.size() != selectedMask.size()) {
            changed = true;
        } else {
            for (size_t i = 0; i < selectedMask.size(); ++i) {
                if ((l->selected[i] != 0 ? 1 : 0) != selectedMask[i]) {
                    changed = true;
                    break;
                }
            }
        }
    }
    if (!changed)
        return;
    l->selected = std::move(selectedMask);
    d->state.emitLayerChanged(id, LayerChange::Selection);
    d->state.emitSelectionChanged(id);
}

void Document::setSelectionIndices(LayerId id, const QList<int>& indices)
{
    const Layer* l = d->state.find(id);
    if (!l || !l->data)
        return;
    const size_t n = l->data->size();
    std::vector<quint8> mask(n, 0);
    for (int idx : indices) {
        if (idx < 0 || static_cast<size_t>(idx) >= n)
            continue;
        mask[static_cast<size_t>(idx)] = 1;
    }
    setSelection(id, std::move(mask));
}

void Document::clearSelection(LayerId id)
{
    Layer* l = d->state.find(id);
    if (!l || !hasAnySelected(*l))
        return;
    l->selected.clear();
    d->state.emitLayerChanged(id, LayerChange::Selection);
    d->state.emitSelectionChanged(id);
}

void Document::selectAll(LayerId id)
{
    const Layer* l = d->state.find(id);
    if (!l || !l->data)
        return;
    const size_t n = l->data->size();
    std::vector<quint8> mask(n, 0);
    for (size_t i = 0; i < n; ++i) {
        if (d->state.isSelectable(*l, i))
            mask[i] = 1;
    }
    setSelection(id, std::move(mask));
}

void Document::invertSelection(LayerId id)
{
    const Layer* l = d->state.find(id);
    if (!l || !l->data)
        return;
    const size_t n = l->data->size();
    std::vector<quint8> mask(n, 0);
    for (size_t i = 0; i < n; ++i) {
        if (!d->state.isSelectable(*l, i))
            continue;
        mask[i] = l->isPointSelected(i) ? 0 : 1;
    }
    setSelection(id, std::move(mask));
}

void Document::setPreviewTransform(LayerId id, const Mat4d* worldTransform)
{
    Layer* l = d->state.find(id);
    if (!l)
        return;
    if (!worldTransform) {
        if (!l->hasPreviewTransform)
            return;
        l->hasPreviewTransform = false;
        l->previewTransform = Mat4d();
        d->state.emitLayerChanged(id, LayerChange::Transform);
        return;
    }
    if (l->hasPreviewTransform && l->previewTransform.m == worldTransform->m)
        return;
    l->hasPreviewTransform = true;
    l->previewTransform = *worldTransform;
    d->state.emitLayerChanged(id, LayerChange::Transform);
}

} // namespace pcv
