#include "pcv/core/document.h"

#include <QSignalSpy>
#include <QUndoStack>
#include <QtTest>

#include <cmath>
#include <limits>
#include <vector>

using namespace pcv;

namespace {

struct ChangeEvent {
    LayerId id = kInvalidLayerId;
    LayerChangeFlags flags;
};

PointCloudData::Ptr makeCloud(const std::vector<Vec3d>& worldPoints,
                              const std::vector<qint32>& labels = {},
                              const std::vector<float>& intensity = {})
{
    PointCloudBuilder b;
    b.setWorldPoints(worldPoints, true);
    if (!intensity.empty())
        b.setScalar(QStringLiteral("intensity"), intensity);
    if (!labels.empty()) {
        QMap<qint32, QString> names;
        names[1] = QStringLiteral("地面");
        names[2] = QStringLiteral("建筑");
        names[3] = QStringLiteral("植被");
        b.setLabels(QStringLiteral("classification"), labels, names);
    }
    std::vector<Vec3f> normals;
    std::vector<Color3u8> colors;
    for (size_t i = 0; i < worldPoints.size(); ++i) {
        normals.push_back(Vec3f{0.0f, 0.0f, 1.0f});
        colors.push_back(Color3u8{static_cast<quint8>(i * 10), 20, 30});
    }
    if (!worldPoints.empty()) {
        b.setNormals(normals);
        b.setColors(colors);
    }
    return b.build();
}

Layer makeLayer(const QString& name, PointCloudData::Ptr data, LayerKind kind = LayerKind::Imported)
{
    Layer l;
    l.name = name;
    l.kind = kind;
    l.data = std::move(data);
    return l;
}

bool hasFlag(const ChangeEvent& e, LayerChange flag)
{
    return e.flags.testFlag(flag);
}

int countChanges(const QList<ChangeEvent>& events, LayerId id, LayerChange flag)
{
    int count = 0;
    for (const ChangeEvent& e : events) {
        if (e.id == id && hasFlag(e, flag))
            ++count;
    }
    return count;
}

Bounds validBox(double minx, double miny, double minz, double maxx, double maxy, double maxz)
{
    Bounds b;
    b.min = {minx, miny, minz};
    b.max = {maxx, maxy, maxz};
    b.valid = true;
    return b;
}

} // namespace

class TestDocument : public QObject {
    Q_OBJECT

private slots:
    void addLayerAndQueries();
    void addLayerNormalizesMasks();
    void removeLayerKeySemantics();
    void propertyEditsAreUndoable();
    void runtimeOperations();
    void duplicateLayerSemantics();
    void addResultLayerMacro();
    void cropLayerSemantics();
    void extractSelectedSemantics();
    void removeSelectedPointsSemantics();
    void hideSelectedPointsSemantics();
    void showAllPointsSemantics();
    void selectionSemantics();
    void selectionWithHiddenLabels();
    void uniqueNamesAndLayerIdByName();
    void visibilityCounts();
    void previewTransform();
    void undoStackCommandTextsChinese();
};

void TestDocument::addLayerAndQueries()
{
    Document doc;
    QSignalSpy added(&doc, &Document::layerAdded);
    QSignalSpy removed(&doc, &Document::layerRemoved);
    QSignalSpy active(&doc, &Document::activeLayerChanged);
    QSignalSpy selection(&doc, &Document::selectionChanged);
    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId id, LayerChangeFlags flags) { changes.append({id, flags}); });

    QVERIFY(doc.layerIds().isEmpty());
    QCOMPARE(doc.layerCount(), 0);
    QCOMPARE(doc.activeLayerId(), kInvalidLayerId);
    QCOMPARE(doc.totalPointCount(), size_t(0));
    QCOMPARE(doc.visiblePointCount(), size_t(0));
    QVERIFY(doc.layer(1) == nullptr);
    QVERIFY(doc.undoStack() != nullptr);

    // Null data is rejected without pushing a command.
    Layer bad;
    bad.name = QStringLiteral("空");
    QCOMPARE(doc.addLayer(bad), kInvalidLayerId);
    QCOMPARE(doc.layerCount(), 0);
    QCOMPARE(doc.undoStack()->count(), 0);
    QCOMPARE(added.count(), 0);

    const PointCloudData::Ptr cloud = makeCloud({{0, 0, 0}, {1, 1, 1}, {2, 2, 2}});
    QVERIFY(cloud);
    Layer a = makeLayer(QStringLiteral("A"), cloud);
    const LayerId idA = doc.addLayer(a, true);
    QVERIFY(idA != kInvalidLayerId);
    QCOMPARE(idA, LayerId(1));
    QCOMPARE(doc.layerCount(), 1);
    QCOMPARE(doc.activeLayerId(), idA);
    QCOMPARE(doc.undoStack()->count(), 1);
    QCOMPARE(added.count(), 1);
    QCOMPARE(added.at(0).at(0).toULongLong(), quint64(idA));
    QCOMPARE(active.count(), 1);
    QCOMPARE(active.at(0).at(0).toULongLong(), quint64(idA));
    const Layer* la = doc.layer(idA);
    QVERIFY(la != nullptr);
    QCOMPARE(la->id, idA);
    QCOMPARE(la->name, QStringLiteral("A"));
    QVERIFY(la->data == cloud);

    // Inserted after active, active unchanged when makeActive == false.
    Layer b = makeLayer(QStringLiteral("B"), cloud);
    const LayerId idB = doc.addLayer(b, false);
    QCOMPARE(idB, LayerId(2));
    QCOMPARE(doc.activeLayerId(), idA);
    QCOMPARE(added.count(), 2);
    QCOMPARE(active.count(), 1);
    QCOMPARE(doc.layerIds(), QList<LayerId>({idA, idB}));

    // Active is A (index 0), so C is inserted at index 1: A, C, B.
    Layer c = makeLayer(QStringLiteral("C"), cloud);
    const LayerId idC = doc.addLayer(c, false);
    QCOMPARE(doc.layerIds(), QList<LayerId>({idA, idC, idB}));

    // D with makeActive: inserted after A at index 1 and becomes active.
    Layer d = makeLayer(QStringLiteral("D"), cloud);
    const LayerId idD = doc.addLayer(d, true);
    QCOMPARE(doc.layerIds(), QList<LayerId>({idA, idD, idC, idB}));
    QCOMPARE(doc.activeLayerId(), idD);
    QCOMPARE(active.count(), 2);
    QCOMPARE(active.at(1).at(0).toULongLong(), quint64(idD));

    QCOMPARE(doc.layerCount(), 4);
    QCOMPARE(doc.totalPointCount(), size_t(12));
    QCOMPARE(doc.visiblePointCount(), size_t(12));
    QCOMPARE(doc.layerIdByName(QStringLiteral("C")), idC);
    QCOMPARE(doc.layerIdByName(QStringLiteral("missing")), kInvalidLayerId);
    QVERIFY(doc.layer(999) == nullptr);
    QCOMPARE(removed.count(), 0);
    QCOMPARE(selection.count(), 0);
    QVERIFY(changes.isEmpty());

    // Ids keep increasing and are not reused after removal.
    doc.removeLayer(idB);
    Layer e = makeLayer(QStringLiteral("E"), cloud);
    const LayerId idE = doc.addLayer(e, false);
    QVERIFY(idE > idD);
    QVERIFY(idE != idB);
}

void TestDocument::addLayerNormalizesMasks()
{
    Document doc;
    const PointCloudData::Ptr cloud = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});

    Layer l1 = makeLayer(QStringLiteral("L1"), cloud);
    l1.hidden = {1, 1};     // wrong length -> cleared
    l1.selected = {1, 0, 0, 0}; // wrong length -> cleared
    const LayerId id1 = doc.addLayer(l1);
    const Layer* stored1 = doc.layer(id1);
    QVERIFY(stored1);
    QVERIFY(stored1->hidden.empty());
    QVERIFY(stored1->selected.empty());

    Layer l2 = makeLayer(QStringLiteral("L2"), cloud);
    l2.hidden = {1, 0, 3};   // values normalized to 0/1
    l2.selected = {0, 0, 0}; // no nonzero -> empty
    const LayerId id2 = doc.addLayer(l2, false);
    const Layer* stored2 = doc.layer(id2);
    QVERIFY(stored2);
    QCOMPARE(stored2->hidden, std::vector<quint8>({1, 0, 1}));
    QVERIFY(stored2->selected.empty());

    Layer l3 = makeLayer(QStringLiteral("L3"), cloud);
    l3.selected = {0, 7, 0};
    const LayerId id3 = doc.addLayer(l3, false);
    const Layer* stored3 = doc.layer(id3);
    QVERIFY(stored3);
    QCOMPARE(stored3->selected, std::vector<quint8>({0, 1, 0}));
}

void TestDocument::removeLayerKeySemantics()
{
    Document doc;
    const PointCloudData::Ptr cloud = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});
    const LayerId idA = doc.addLayer(makeLayer(QStringLiteral("A"), cloud), true);
    const LayerId idB = doc.addLayer(makeLayer(QStringLiteral("B"), cloud), false);
    doc.setActiveLayer(idB);
    const LayerId idC = doc.addLayer(makeLayer(QStringLiteral("C"), cloud), false);
    QCOMPARE(doc.layerIds(), QList<LayerId>({idA, idB, idC}));

    QSignalSpy added(&doc, &Document::layerAdded);
    QSignalSpy removed(&doc, &Document::layerRemoved);
    QSignalSpy active(&doc, &Document::activeLayerChanged);
    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId id, LayerChangeFlags flags) { changes.append({id, flags}); });

    // Removing an unknown layer is a no-op.
    const int stackBase = doc.undoStack()->count();
    doc.removeLayer(9999);
    QCOMPARE(doc.undoStack()->count(), stackBase);
    QCOMPARE(removed.count(), 0);

    // Removing the active middle layer activates the next one (C).
    doc.setActiveLayer(idB);
    QCOMPARE(doc.activeLayerId(), idB);
    removed.clear();
    active.clear();
    doc.removeLayer(idB);
    QCOMPARE(doc.layerIds(), QList<LayerId>({idA, idC}));
    QCOMPARE(doc.activeLayerId(), idC);
    QCOMPARE(removed.count(), 1);
    QCOMPARE(removed.at(0).at(0).toULongLong(), quint64(idB));
    QCOMPARE(active.count(), 1);
    QCOMPARE(active.at(0).at(0).toULongLong(), quint64(idC));
    QCOMPARE(doc.layer(idB), nullptr);
    QCOMPARE(doc.undoStack()->count(), stackBase + 1);
    QVERIFY(changes.isEmpty());

    // Undo restores the layer at its original position and restores active layer.
    added.clear();
    active.clear();
    doc.undoStack()->undo();
    QCOMPARE(doc.layerIds(), QList<LayerId>({idA, idB, idC}));
    QCOMPARE(doc.activeLayerId(), idB);
    QCOMPARE(added.count(), 1);
    QCOMPARE(added.at(0).at(0).toULongLong(), quint64(idB));
    QCOMPARE(active.count(), 1);
    QCOMPARE(active.at(0).at(0).toULongLong(), quint64(idB));

    // Redo removes again.
    active.clear();
    doc.undoStack()->redo();
    QCOMPARE(doc.layerIds(), QList<LayerId>({idA, idC}));
    QCOMPARE(doc.activeLayerId(), idC);
    QCOMPARE(active.count(), 1);

    // Restore B; removing the active last layer activates previous one (B).
    doc.undoStack()->undo();
    doc.setActiveLayer(idC);
    active.clear();
    doc.removeLayer(idC);
    QCOMPARE(doc.layerIds(), QList<LayerId>({idA, idB}));
    QCOMPARE(doc.activeLayerId(), idB);
    QCOMPARE(active.count(), 1);
    QCOMPARE(active.at(0).at(0).toULongLong(), quint64(idB));
    doc.undoStack()->undo();

    // Removing a non-active layer keeps active unchanged and emits no active signal.
    doc.setActiveLayer(idB);
    active.clear();
    removed.clear();
    doc.removeLayer(idA);
    QCOMPARE(doc.layerIds(), QList<LayerId>({idB, idC}));
    QCOMPARE(doc.activeLayerId(), idB);
    QCOMPARE(removed.count(), 1);
    QCOMPARE(active.count(), 0);
    doc.undoStack()->undo();
    QCOMPARE(doc.layerIds(), QList<LayerId>({idA, idB, idC}));

    // Removing the only layer makes active invalid.
    Document solo;
    const LayerId idS = solo.addLayer(makeLayer(QStringLiteral("S"), cloud), true);
    QSignalSpy soloActive(&solo, &Document::activeLayerChanged);
    solo.removeLayer(idS);
    QCOMPARE(solo.layerCount(), 0);
    QCOMPARE(solo.activeLayerId(), kInvalidLayerId);
    QCOMPARE(soloActive.count(), 1);
    QCOMPARE(soloActive.at(0).at(0).toULongLong(), quint64(kInvalidLayerId));
    solo.undoStack()->undo();
    QCOMPARE(solo.layerCount(), 1);
    QCOMPARE(solo.activeLayerId(), idS);
}

void TestDocument::propertyEditsAreUndoable()
{
    Document doc;
    const PointCloudData::Ptr cloud = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});
    const LayerId id = doc.addLayer(makeLayer(QStringLiteral("源"), cloud), true);
    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId lid, LayerChangeFlags flags) { changes.append({lid, flags}); });
    QSignalSpy selection(&doc, &Document::selectionChanged);

    // renameLayer
    int stackCount = doc.undoStack()->count();
    doc.renameLayer(id, QStringLiteral("新名称"));
    QCOMPARE(doc.layer(id)->name, QStringLiteral("新名称"));
    QCOMPARE(doc.undoStack()->count(), stackCount + 1);
    QCOMPARE(changes.size(), 1);
    QCOMPARE(changes.last().id, id);
    QVERIFY(hasFlag(changes.last(), LayerChange::Metadata));
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("重命名图层"));
    stackCount = doc.undoStack()->count();
    changes.clear();
    doc.renameLayer(id, QStringLiteral("新名称")); // no change
    QCOMPARE(doc.undoStack()->count(), stackCount);
    QVERIFY(changes.isEmpty());
    changes.clear();
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(id)->name, QStringLiteral("源"));
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Metadata));
    changes.clear();
    doc.undoStack()->redo();
    QCOMPARE(doc.layer(id)->name, QStringLiteral("新名称"));
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Metadata));
    doc.undoStack()->undo(); // back to 源

    // setLayerVisible
    changes.clear();
    doc.setLayerVisible(id, false);
    QVERIFY(!doc.layer(id)->visible);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));
    stackCount = doc.undoStack()->count();
    doc.setLayerVisible(id, false);
    QCOMPARE(doc.undoStack()->count(), stackCount);
    changes.clear();
    doc.undoStack()->undo();
    QVERIFY(doc.layer(id)->visible);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));
    changes.clear();
    doc.undoStack()->redo();
    QVERIFY(!doc.layer(id)->visible);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));
    doc.undoStack()->undo();

    // setLayerPointSize: clamped to [1, 50]
    changes.clear();
    doc.setLayerPointSize(id, 0.2f);
    QCOMPARE(doc.layer(id)->pointSize, 1.0f);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Appearance));
    stackCount = doc.undoStack()->count();
    doc.setLayerPointSize(id, 1.0f); // same clamped value
    QCOMPARE(doc.undoStack()->count(), stackCount);
    doc.setLayerPointSize(id, std::numeric_limits<float>::quiet_NaN());
    QCOMPARE(doc.undoStack()->count(), stackCount);
    doc.setLayerPointSize(id, 100.0f);
    QCOMPARE(doc.layer(id)->pointSize, 50.0f);
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(id)->pointSize, 1.0f);
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(id)->pointSize, 2.0f);
    changes.clear();
    doc.undoStack()->redo();
    QCOMPARE(doc.layer(id)->pointSize, 1.0f);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Appearance));
    doc.undoStack()->undo();

    // setLayerOpacity: clamped to [0, 1]
    changes.clear();
    doc.setLayerOpacity(id, 2.0f); // clamps to 1, no change from default
    QVERIFY(changes.isEmpty());
    doc.setLayerOpacity(id, -1.0f);
    QCOMPARE(doc.layer(id)->opacity, 0.0f);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Appearance));
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(id)->opacity, 1.0f);
    doc.setLayerOpacity(id, 0.25f);
    QCOMPARE(doc.layer(id)->opacity, 0.25f);
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(id)->opacity, 1.0f);

    // setLayerColorConfig
    ColorConfig cfg;
    cfg.mode = ColorMode::Single;
    cfg.singleColor = Color3u8{1, 2, 3};
    cfg.scalarField = QStringLiteral("intensity");
    cfg.colormap = Colormap::Turbo;
    cfg.autoRange = false;
    cfg.rangeMin = -1.0f;
    cfg.rangeMax = 5.0f;
    changes.clear();
    doc.setLayerColorConfig(id, cfg);
    const Layer* l = doc.layer(id);
    QCOMPARE(l->color.mode, ColorMode::Single);
    QCOMPARE(l->color.singleColor.r, quint8(1));
    QCOMPARE(l->color.colormap, Colormap::Turbo);
    QCOMPARE(l->color.rangeMin, -1.0f);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Color));
    stackCount = doc.undoStack()->count();
    doc.setLayerColorConfig(id, cfg);
    QCOMPARE(doc.undoStack()->count(), stackCount);
    changes.clear();
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(id)->color.mode, ColorMode::Scalar);
    QCOMPARE(doc.layer(id)->color.singleColor.r, quint8(0x4C));
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Color));

    // setLayerHiddenLabels
    changes.clear();
    doc.setLayerHiddenLabels(id, QSet<qint32>({2, 5}));
    QCOMPARE(doc.layer(id)->hiddenLabels, QSet<qint32>({2, 5}));
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));
    stackCount = doc.undoStack()->count();
    doc.setLayerHiddenLabels(id, QSet<qint32>({2, 5}));
    QCOMPARE(doc.undoStack()->count(), stackCount);
    changes.clear();
    doc.undoStack()->undo();
    QVERIFY(doc.layer(id)->hiddenLabels.isEmpty());
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));
    changes.clear();
    doc.undoStack()->redo();
    QCOMPARE(doc.layer(id)->hiddenLabels, QSet<qint32>({2, 5}));
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));

    // Unknown ids are ignored.
    stackCount = doc.undoStack()->count();
    changes.clear();
    doc.renameLayer(999, QStringLiteral("x"));
    doc.setLayerVisible(999, false);
    doc.setLayerPointSize(999, 3.0f);
    doc.setLayerOpacity(999, 0.5f);
    doc.setLayerColorConfig(999, cfg);
    doc.setLayerHiddenLabels(999, QSet<qint32>({1}));
    QCOMPARE(doc.undoStack()->count(), stackCount);
    QVERIFY(changes.isEmpty());
    QCOMPARE(selection.count(), 0);
}

void TestDocument::runtimeOperations()
{
    Document doc;
    const PointCloudData::Ptr cloud = makeCloud({{0, 0, 0}, {1, 0, 0}});
    const LayerId a = doc.addLayer(makeLayer(QStringLiteral("A"), cloud), true);
    const LayerId b = doc.addLayer(makeLayer(QStringLiteral("B"), cloud), false);
    const LayerId c = doc.addLayer(makeLayer(QStringLiteral("C"), cloud), false);
    const int stackCount = doc.undoStack()->count();
    QSignalSpy active(&doc, &Document::activeLayerChanged);
    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId id, LayerChangeFlags flags) { changes.append({id, flags}); });

    // setActiveLayer
    doc.setActiveLayer(999);
    QCOMPARE(doc.activeLayerId(), a);
    QCOMPARE(active.count(), 0);
    doc.setActiveLayer(a); // same
    QCOMPARE(active.count(), 0);
    doc.setActiveLayer(b);
    QCOMPARE(doc.activeLayerId(), b);
    QCOMPARE(active.count(), 1);
    QCOMPARE(active.at(0).at(0).toULongLong(), quint64(b));
    doc.setActiveLayer(c);
    QCOMPARE(doc.activeLayerId(), c);
    QCOMPARE(active.count(), 2);
    QCOMPARE(doc.undoStack()->count(), stackCount);

    // setPreviewTransform
    Mat4d m;
    m(0, 3) = 4.0;
    m(1, 3) = 5.0;
    m(2, 3) = 6.0;
    doc.setPreviewTransform(999, &m);
    QVERIFY(changes.isEmpty());
    doc.setPreviewTransform(a, &m);
    QVERIFY(doc.layer(a)->hasPreviewTransform);
    QVERIFY(doc.layer(a)->previewTransform.isApprox(m, 0.0));
    QCOMPARE(changes.size(), 1);
    QCOMPARE(changes.last().id, a);
    QVERIFY(hasFlag(changes.last(), LayerChange::Transform));
    doc.setPreviewTransform(a, &m); // same transform: no emit
    QCOMPARE(changes.size(), 1);
    Mat4d m2;
    m2(0, 3) = 9.0;
    doc.setPreviewTransform(a, &m2);
    QVERIFY(doc.layer(a)->previewTransform.isApprox(m2, 0.0));
    QCOMPARE(changes.size(), 2);
    changes.clear();
    doc.setPreviewTransform(a, nullptr);
    QVERIFY(!doc.layer(a)->hasPreviewTransform);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Transform));
    doc.setPreviewTransform(a, nullptr); // already cleared
    QCOMPARE(changes.size(), 1);
    QCOMPARE(doc.undoStack()->count(), stackCount);
}

void TestDocument::duplicateLayerSemantics()
{
    Document doc;
    const PointCloudData::Ptr cloud =
        makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}, {1, 3, 2}, {1.0f, 2.0f, 3.0f});
    Layer src = makeLayer(QStringLiteral("雷达"), cloud, LayerKind::Derived);
    src.visible = false;
    src.pointSize = 5.0f;
    src.opacity = 0.4f;
    src.color.mode = ColorMode::Single;
    src.color.singleColor = Color3u8{9, 8, 7};
    src.hidden = {1, 0, 0};
    src.hiddenLabels = {2};
    src.selected = {0, 1, 0};
    const LayerId srcId = doc.addLayer(src, true);
    QCOMPARE(doc.layer(srcId)->selected, std::vector<quint8>({0, 1, 0}));
    Mat4d preview;
    preview(0, 3) = 7.0;
    doc.setPreviewTransform(srcId, &preview);

    QSignalSpy added(&doc, &Document::layerAdded);
    QSignalSpy active(&doc, &Document::activeLayerChanged);
    const int stackBefore = doc.undoStack()->count();

    QCOMPARE(doc.duplicateLayer(999), kInvalidLayerId);
    QCOMPARE(doc.undoStack()->count(), stackBefore);

    const LayerId dupId = doc.duplicateLayer(srcId);
    QVERIFY(dupId != kInvalidLayerId);
    QVERIFY(dupId != srcId);
    QCOMPARE(doc.layerCount(), 2);
    QCOMPARE(doc.layerIds(), QList<LayerId>({srcId, dupId}));
    QCOMPARE(doc.activeLayerId(), dupId);
    QCOMPARE(added.count(), 1);
    QCOMPARE(added.at(0).at(0).toULongLong(), quint64(dupId));
    QCOMPARE(active.count(), 1);
    QCOMPARE(active.at(0).at(0).toULongLong(), quint64(dupId));
    QCOMPARE(doc.undoStack()->count(), stackBefore + 1);

    const Layer* dup = doc.layer(dupId);
    QVERIFY(dup);
    QCOMPARE(dup->name, QStringLiteral("雷达 副本"));
    QCOMPARE(dup->kind, LayerKind::Derived);
    QVERIFY(dup->data == cloud);
    QCOMPARE(dup->visible, false);
    QCOMPARE(dup->pointSize, 5.0f);
    QCOMPARE(dup->opacity, 0.4f);
    QCOMPARE(dup->color.mode, ColorMode::Single);
    QCOMPARE(dup->color.singleColor.r, quint8(9));
    QCOMPARE(dup->hidden, std::vector<quint8>({1, 0, 0}));
    QCOMPARE(dup->hiddenLabels, QSet<qint32>({2}));
    QVERIFY(dup->selected.empty());
    QVERIFY(!dup->hasPreviewTransform);

    // Second duplicate gets a deduplicated name and is inserted after its source.
    doc.setActiveLayer(srcId);
    const LayerId dup2 = doc.duplicateLayer(srcId);
    QCOMPARE(doc.layer(dup2)->name, QStringLiteral("雷达 副本 2"));
    QCOMPARE(doc.layerIds(), QList<LayerId>({srcId, dup2, dupId}));
    QCOMPARE(doc.activeLayerId(), dup2);

    // Undo removes the duplicate and restores active.
    doc.undoStack()->undo();
    QCOMPARE(doc.layerCount(), 2);
    QCOMPARE(doc.layer(dup2), nullptr);
    QCOMPARE(doc.activeLayerId(), srcId);
    doc.undoStack()->redo();
    QCOMPARE(doc.layerCount(), 3);
    QVERIFY(doc.layer(dup2) != nullptr);
    QCOMPARE(doc.activeLayerId(), dup2);
}

void TestDocument::addResultLayerMacro()
{
    Document doc;
    const PointCloudData::Ptr cloud1 = makeCloud({{0, 0, 0}, {1, 0, 0}});
    const PointCloudData::Ptr cloud2 = makeCloud({{5, 5, 5}, {6, 5, 5}, {7, 5, 5}});
    const LayerId inputId = doc.addLayer(makeLayer(QStringLiteral("输入"), cloud1), true);
    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId id, LayerChangeFlags flags) { changes.append({id, flags}); });
    QSignalSpy added(&doc, &Document::layerAdded);
    QSignalSpy active(&doc, &Document::activeLayerChanged);

    Layer result = makeLayer(QStringLiteral(""), cloud2, LayerKind::Derived);
    result.id = 999;
    result.hidden = {1}; // wrong length -> normalized away
    result.selected = {1, 1}; // wrong length -> normalized away
    const int before = doc.undoStack()->count();
    const LayerId resId = doc.addResultLayer(inputId, result, true, true);
    QVERIFY(resId != kInvalidLayerId);
    QVERIFY(resId != 999);
    QCOMPARE(doc.layerCount(), 2);
    QCOMPARE(doc.undoStack()->count(), before + 1); // one macro step
    QCOMPARE(doc.activeLayerId(), resId);
    QVERIFY(!doc.layer(inputId)->visible);
    const Layer* res = doc.layer(resId);
    QVERIFY(res);
    QCOMPARE(res->name, QStringLiteral("处理结果"));
    QVERIFY(res->data == cloud2);
    QVERIFY(res->hidden.empty());
    QVERIFY(res->selected.empty());
    QCOMPARE(doc.layerIds(), QList<LayerId>({inputId, resId}));

    // Signals: input Visibility change, new layer added, active changed.
    QCOMPARE(countChanges(changes, inputId, LayerChange::Visibility), 1);
    QCOMPARE(added.count(), 1);
    QCOMPARE(added.at(0).at(0).toULongLong(), quint64(resId));
    QCOMPARE(active.count(), 1);
    QCOMPARE(active.at(0).at(0).toULongLong(), quint64(resId));

    // One undo restores input visibility and removes result.
    doc.undoStack()->undo();
    QCOMPARE(doc.layerCount(), 1);
    QCOMPARE(doc.layer(resId), nullptr);
    QVERIFY(doc.layer(inputId)->visible);
    QCOMPARE(doc.activeLayerId(), inputId);
    doc.undoStack()->redo();
    QCOMPARE(doc.layerCount(), 2);
    QVERIFY(!doc.layer(inputId)->visible);
    QCOMPARE(doc.activeLayerId(), resId);
    QVERIFY(doc.layer(resId) != nullptr);

    // Duplicate name gets unique suffix; hideInput=false keeps input visible.
    doc.undoStack()->undo(); // input visible again, result gone
    const LayerId res2 = doc.addResultLayer(inputId, result, false, false);
    QVERIFY(res2 != kInvalidLayerId);
    QCOMPARE(doc.layer(res2)->name, QStringLiteral("处理结果"));
    QVERIFY(doc.layer(inputId)->visible);
    QCOMPARE(doc.activeLayerId(), inputId); // makeActive == false keeps active
    const LayerId res3 = doc.addResultLayer(inputId, result, false, true);
    QCOMPARE(doc.layer(res3)->name, QStringLiteral("处理结果 2"));
    QVERIFY(doc.layer(inputId)->visible);
    QCOMPARE(doc.activeLayerId(), res3);
    QCOMPARE(doc.layerIds().size(), 3);

    // Null result data rejected without pushing.
    Layer nullResult;
    nullResult.name = QStringLiteral("空");
    const int countNow = doc.undoStack()->count();
    QCOMPARE(doc.addResultLayer(inputId, nullResult, true, true), kInvalidLayerId);
    QCOMPARE(doc.undoStack()->count(), countNow);
    QVERIFY(doc.layer(inputId)->visible);

    // Input already hidden: undo of addResultLayer leaves input hidden.
    doc.setLayerVisible(inputId, false);
    QVERIFY(!doc.layer(inputId)->visible);
    Layer result2 = makeLayer(QStringLiteral("处理结果"), cloud2, LayerKind::Derived);
    const LayerId res4 = doc.addResultLayer(inputId, result2, true, true);
    QVERIFY(res4 != kInvalidLayerId);
    QVERIFY(!doc.layer(inputId)->visible);
    QCOMPARE(doc.layer(res4)->name, QStringLiteral("处理结果 3"));
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(res4), nullptr);
    QVERIFY(!doc.layer(inputId)->visible);
    doc.undoStack()->redo();
    QVERIFY(!doc.layer(inputId)->visible);
    QVERIFY(doc.layer(res4) != nullptr);

    // makeActive=false keeps active unchanged.
    doc.setActiveLayer(inputId);
    const LayerId activeBefore = doc.activeLayerId();
    Layer result3 = makeLayer(QStringLiteral("另存"), cloud2, LayerKind::Derived);
    const LayerId res5 = doc.addResultLayer(inputId, result3, false, false);
    QVERIFY(res5 != kInvalidLayerId);
    QCOMPARE(doc.activeLayerId(), activeBefore);
    QCOMPARE(doc.layer(res5)->name, QStringLiteral("另存"));
    // Whitespace-only name falls back to default base.
    Layer result4 = makeLayer(QStringLiteral("   "), cloud2, LayerKind::Derived);
    const LayerId res6 = doc.addResultLayer(inputId, result4, false, false);
    QVERIFY(doc.layer(res6)->name.startsWith(QStringLiteral("处理结果")));
}

void TestDocument::cropLayerSemantics()
{
    Document doc;
    const PointCloudData::Ptr cloud = makeCloud(
        {{0, 0, 0}, {1, 1, 1}, {2, 2, 2}, {-1, 0.5, 0.5}}, {1, 2, 3, 1}, {10.0f, 20.0f, 30.0f, 40.0f});
    Layer src = makeLayer(QStringLiteral("地形"), cloud, LayerKind::Imported);
    src.hidden = {0, 1, 0, 0};
    src.hiddenLabels = {3};
    src.pointSize = 4.0f;
    src.opacity = 0.5f;
    src.color.mode = ColorMode::Single;
    src.color.singleColor = Color3u8{11, 22, 33};
    const LayerId srcId = doc.addLayer(src, true);
    doc.setSelectionIndices(srcId, {0});
    QCOMPARE(doc.selectedCount(srcId), size_t(1));
    Mat4d preview;
    preview(1, 3) = 3.0;
    doc.setPreviewTransform(srcId, &preview);
    QVERIFY(doc.layer(srcId)->hasPreviewTransform);

    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId id, LayerChangeFlags flags) { changes.append({id, flags}); });
    QSignalSpy added(&doc, &Document::layerAdded);
    QSignalSpy active(&doc, &Document::activeLayerChanged);

    const int stackBefore = doc.undoStack()->count();

    // Invalid boxes / empty results are no-ops.
    Bounds invalid;
    QCOMPARE(doc.cropLayer(srcId, invalid, true), kInvalidLayerId);
    Bounds nanBox = validBox(0, 0, 0, 1, 1, 1);
    nanBox.max.z = std::numeric_limits<double>::quiet_NaN();
    QCOMPARE(doc.cropLayer(srcId, nanBox, true), kInvalidLayerId);
    Bounds inverted = validBox(2, 2, 2, 0, 0, 0);
    QCOMPARE(doc.cropLayer(srcId, inverted, true), kInvalidLayerId);
    Bounds emptyBox = validBox(10, 10, 10, 11, 11, 11);
    QCOMPARE(doc.cropLayer(srcId, emptyBox, true), kInvalidLayerId);
    QCOMPARE(doc.cropLayer(999, validBox(0, 0, 0, 1, 1, 1), true), kInvalidLayerId);
    QCOMPARE(doc.undoStack()->count(), stackBefore);
    QCOMPARE(added.count(), 0);
    QVERIFY(changes.isEmpty());
    QVERIFY(doc.layer(srcId)->visible);

    // Inclusive crop: includes (0,0,0) and (1,1,1).
    const Bounds box = validBox(0, 0, 0, 1, 1, 1);
    const LayerId cropId = doc.cropLayer(srcId, box, true);
    QVERIFY(cropId != kInvalidLayerId);
    QCOMPARE(doc.undoStack()->count(), stackBefore + 1); // one undo step
    const Layer* cropped = doc.layer(cropId);
    QVERIFY(cropped);
    QCOMPARE(cropped->kind, LayerKind::Cropped);
    QCOMPARE(cropped->name, QStringLiteral("地形 裁剪"));
    QCOMPARE(cropped->data->size(), size_t(2));
    QCOMPARE(cropped->visible, true);
    QCOMPARE(cropped->pointSize, 4.0f);
    QCOMPARE(cropped->opacity, 0.5f);
    QCOMPARE(cropped->color.mode, ColorMode::Single);
    QCOMPARE(cropped->color.singleColor.g, quint8(22));
    QCOMPARE(cropped->hidden, std::vector<quint8>({0, 1}));
    QCOMPARE(cropped->hiddenLabels, QSet<qint32>({3}));
    QVERIFY(cropped->selected.empty());
    QVERIFY(!cropped->hasPreviewTransform);
    QCOMPARE(cropped->pointCount(), size_t(2));
    const Vec3d w0 = cropped->data->worldPoint(0);
    const Vec3d w1 = cropped->data->worldPoint(1);
    QVERIFY(std::abs(w0.x - 0.0) < 1e-5 && std::abs(w0.y - 0.0) < 1e-5 && std::abs(w0.z - 0.0) < 1e-5);
    QVERIFY(std::abs(w1.x - 1.0) < 1e-5 && std::abs(w1.y - 1.0) < 1e-5 && std::abs(w1.z - 1.0) < 1e-5);
    QCOMPARE(cropped->data->scalarFields(), QStringList{QStringLiteral("intensity")});
    QCOMPARE(cropped->data->scalars(QStringLiteral("intensity"))[0], 10.0f);
    QCOMPARE(cropped->data->scalars(QStringLiteral("intensity"))[1], 20.0f);
    QCOMPARE(cropped->data->labels(QStringLiteral("classification"))[0], qint32(1));
    QCOMPARE(cropped->data->labels(QStringLiteral("classification"))[1], qint32(2));
    QCOMPARE(cropped->data->labelNames(QStringLiteral("classification")).value(2), QStringLiteral("建筑"));
    QCOMPARE(cropped->data->colors()[1].r, quint8(10));
    QCOMPARE(cropped->data->normals().size(), size_t(2));
    QVERIFY(!doc.layer(srcId)->visible); // input hidden in same step
    QCOMPARE(doc.activeLayerId(), cropId);
    QCOMPARE(added.count(), 1);
    QCOMPARE(active.count(), 1);
    QCOMPARE(countChanges(changes, srcId, LayerChange::Visibility), 1);
    QCOMPARE(doc.layerIds(), QList<LayerId>({srcId, cropId}));

    // Undo restores input visibility and removes the crop in one step.
    doc.undoStack()->undo();
    QCOMPARE(doc.layerCount(), 1);
    QCOMPARE(doc.layer(cropId), nullptr);
    QVERIFY(doc.layer(srcId)->visible);
    QCOMPARE(doc.activeLayerId(), srcId);
    QCOMPARE(doc.layer(srcId)->hidden, std::vector<quint8>({0, 1, 0, 0}));
    // Redo re-applies both.
    doc.undoStack()->redo();
    QCOMPARE(doc.layerCount(), 2);
    QVERIFY(!doc.layer(srcId)->visible);
    QVERIFY(doc.layer(cropId) != nullptr);
    QCOMPARE(doc.activeLayerId(), cropId);

    // Second crop of the same (already hidden) source deduplicates name and does not
    // add a hide command; undo leaves the input hidden.
    const LayerId crop2 = doc.cropLayer(srcId, box, true);
    QVERIFY(crop2 != kInvalidLayerId);
    QCOMPARE(doc.layer(crop2)->name, QStringLiteral("地形 裁剪 2"));
    QCOMPARE(doc.layerIds(), QList<LayerId>({srcId, cropId, crop2}));
    QVERIFY(!doc.layer(srcId)->visible);
    const int indexAfterCrop2 = doc.undoStack()->index();
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(crop2), nullptr);
    QVERIFY(!doc.layer(srcId)->visible);
    QCOMPARE(doc.undoStack()->index(), indexAfterCrop2 - 1);

    // Outside crop keeps the two outside points.
    doc.undoStack()->undo(); // undo first crop as well -> only source visible
    QCOMPARE(doc.layerCount(), 1);
    const LayerId outsideId = doc.cropLayer(srcId, box, false);
    QVERIFY(outsideId != kInvalidLayerId);
    const Layer* outside = doc.layer(outsideId);
    QCOMPARE(outside->data->size(), size_t(2));
    const Vec3d o0 = outside->data->worldPoint(0);
    const Vec3d o1 = outside->data->worldPoint(1);
    QVERIFY(std::abs(o0.x - 2.0) < 1e-5);
    QVERIFY(std::abs(o1.x - (-1.0)) < 1e-5);
    QCOMPARE(outside->hidden, std::vector<quint8>({0, 0}));
    QCOMPARE(outside->name, QStringLiteral("地形 裁剪")); // name freed by undo
}

void TestDocument::extractSelectedSemantics()
{
    Document doc;
    const PointCloudData::Ptr cloud =
        makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}}, {1, 2, 3, 1}, {1, 2, 3, 4});
    Layer src = makeLayer(QStringLiteral("点云"), cloud, LayerKind::Derived);
    src.hidden = {1, 0, 0, 0};
    src.pointSize = 3.0f;
    src.opacity = 0.8f;
    src.color.mode = ColorMode::Rgb;
    const LayerId srcId = doc.addLayer(src, true);

    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId id, LayerChangeFlags flags) { changes.append({id, flags}); });
    QSignalSpy added(&doc, &Document::layerAdded);
    QSignalSpy active(&doc, &Document::activeLayerChanged);
    const int stackBase = doc.undoStack()->count();

    // No selection -> no-op.
    QCOMPARE(doc.extractSelected(srcId), kInvalidLayerId);
    QCOMPARE(doc.extractSelected(999), kInvalidLayerId);
    QCOMPARE(doc.undoStack()->count(), stackBase);
    QCOMPARE(added.count(), 0);

    doc.setSelectionIndices(srcId, {1, 3});
    QCOMPARE(doc.selectedCount(srcId), size_t(2));
    changes.clear();

    const LayerId extId = doc.extractSelected(srcId);
    QVERIFY(extId != kInvalidLayerId);
    QCOMPARE(doc.undoStack()->count(), stackBase + 1);
    const Layer* ext = doc.layer(extId);
    QVERIFY(ext);
    QCOMPARE(ext->kind, LayerKind::Derived);
    QCOMPARE(ext->name, QStringLiteral("点云 选中"));
    QCOMPARE(ext->data->size(), size_t(2));
    const Vec3d p0 = ext->data->worldPoint(0);
    const Vec3d p1 = ext->data->worldPoint(1);
    QVERIFY(std::abs(p0.x - 1.0) < 1e-5 && std::abs(p1.x - 3.0) < 1e-5);
    QCOMPARE(ext->data->scalars(QStringLiteral("intensity"))[0], 2.0f);
    QCOMPARE(ext->data->scalars(QStringLiteral("intensity"))[1], 4.0f);
    QCOMPARE(ext->data->labels(QStringLiteral("classification"))[0], qint32(2));
    QCOMPARE(ext->data->labels(QStringLiteral("classification"))[1], qint32(1));
    QCOMPARE(ext->data->labelNames(QStringLiteral("classification")).value(1),
             QStringLiteral("地面"));
    QCOMPARE(ext->data->colors()[1].r, quint8(30));
    QCOMPARE(ext->hidden, std::vector<quint8>({0, 0}));
    QVERIFY(ext->selected.empty());
    QVERIFY(!ext->hasPreviewTransform);
    QCOMPARE(ext->visible, true);
    QCOMPARE(ext->pointSize, 3.0f);
    QCOMPARE(ext->opacity, 0.8f);
    QCOMPARE(ext->color.mode, ColorMode::Rgb);
    QCOMPARE(doc.activeLayerId(), extId);
    QVERIFY(doc.layer(srcId)->visible); // input remains visible
    QVERIFY(doc.layer(srcId) != nullptr);
    QCOMPARE(added.count(), 1);
    QCOMPARE(added.at(0).at(0).toULongLong(), quint64(extId));
    QCOMPARE(active.count(), 1);
    QCOMPARE(active.at(0).at(0).toULongLong(), quint64(extId));
    QVERIFY(changes.isEmpty()); // input unchanged, no layerChanged for new layer

    // Custom name, deduplicated.
    const LayerId ext2 = doc.extractSelected(srcId, QStringLiteral("自定义"));
    QCOMPARE(doc.layer(ext2)->name, QStringLiteral("自定义"));
    const LayerId ext3 = doc.extractSelected(srcId, QStringLiteral("自定义"));
    QCOMPARE(doc.layer(ext3)->name, QStringLiteral("自定义 2"));
    // Inserted after the currently active layer.
    QCOMPARE(doc.layerIds(), QList<LayerId>({srcId, extId, ext2, ext3}));

    // Undo removes only the newly extracted layer.
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(ext3), nullptr);
    QVERIFY(doc.layer(srcId) != nullptr);
    QVERIFY(doc.layer(srcId)->visible);
    QCOMPARE(doc.activeLayerId(), ext2);

    // Preview on input is not copied; new layer has no preview.
    Mat4d m;
    m(2, 3) = 5.0;
    doc.setPreviewTransform(srcId, &m);
    const LayerId ext4 = doc.extractSelected(srcId, QStringLiteral("预览测试"));
    QVERIFY(!doc.layer(ext4)->hasPreviewTransform);
    QVERIFY(doc.layer(srcId)->hasPreviewTransform);
}

void TestDocument::removeSelectedPointsSemantics()
{
    Document doc;
    const PointCloudData::Ptr cloud =
        makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}}, {1, 2, 3, 1}, {1, 2, 3, 4});
    Layer src = makeLayer(QStringLiteral("原始"), cloud, LayerKind::Imported);
    src.hidden = {1, 0, 0, 0};
    src.color.mode = ColorMode::Single;
    src.color.singleColor = Color3u8{5, 6, 7};
    const LayerId id = doc.addLayer(src, true);
    doc.setLayerPointSize(id, 6.0f);
    doc.setSelectionIndices(id, {1, 2});
    QCOMPARE(doc.selectedCount(id), size_t(2));

    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId lid, LayerChangeFlags flags) { changes.append({lid, flags}); });
    QSignalSpy selection(&doc, &Document::selectionChanged);
    const int stackBefore = doc.undoStack()->count();

    doc.removeSelectedPoints(id);
    QCOMPARE(doc.undoStack()->count(), stackBefore + 1);
    const Layer* l = doc.layer(id);
    QVERIFY(l);
    QCOMPARE(l->id, id);
    QCOMPARE(l->name, QStringLiteral("原始"));
    QCOMPARE(l->kind, LayerKind::Imported);
    QVERIFY(l->data != cloud);
    QCOMPARE(l->data->size(), size_t(2));
    const Vec3d p0 = l->data->worldPoint(0);
    const Vec3d p1 = l->data->worldPoint(1);
    QVERIFY(std::abs(p0.x - 0.0) < 1e-5);
    QVERIFY(std::abs(p1.x - 3.0) < 1e-5);
    QCOMPARE(l->data->scalars(QStringLiteral("intensity"))[0], 1.0f);
    QCOMPARE(l->data->scalars(QStringLiteral("intensity"))[1], 4.0f);
    QCOMPARE(l->data->labels(QStringLiteral("classification"))[0], qint32(1));
    QCOMPARE(l->data->labels(QStringLiteral("classification"))[1], qint32(1));
    QCOMPARE(l->data->labelNames(QStringLiteral("classification")).value(2),
             QStringLiteral("建筑"));
    QCOMPARE(l->data->colors()[1].r, quint8(30));
    QCOMPARE(l->data->normals().size(), size_t(2));
    QCOMPARE(l->hidden, std::vector<quint8>({1, 0}));
    QVERIFY(l->selected.empty());
    QCOMPARE(l->color.mode, ColorMode::Single);
    QCOMPARE(l->color.singleColor.b, quint8(7));
    QCOMPARE(l->visible, true);
    QCOMPARE(l->pointSize, 6.0f);
    QCOMPARE(doc.selectedCount(id), size_t(0));
    QCOMPARE(doc.totalPointCount(), size_t(2));
    QCOMPARE(changes.size(), 1);
    QCOMPARE(changes.last().id, id);
    QVERIFY(hasFlag(changes.last(), LayerChange::Geometry));
    QVERIFY(hasFlag(changes.last(), LayerChange::Selection));
    QCOMPARE(selection.count(), 1);
    QCOMPARE(selection.at(0).at(0).toULongLong(), quint64(id));

    // Undo restores data, hidden mask and selection with the same signals.
    changes.clear();
    selection.clear();
    doc.undoStack()->undo();
    l = doc.layer(id);
    QVERIFY(l);
    QVERIFY(l->data == cloud);
    QCOMPARE(l->hidden, std::vector<quint8>({1, 0, 0, 0}));
    QCOMPARE(l->selected, std::vector<quint8>({0, 1, 1, 0}));
    QCOMPARE(doc.selectedCount(id), size_t(2));
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Geometry));
    QVERIFY(hasFlag(changes.last(), LayerChange::Selection));
    QCOMPARE(selection.count(), 1);
    QCOMPARE(selection.at(0).at(0).toULongLong(), quint64(id));

    // Redo removes again.
    changes.clear();
    selection.clear();
    doc.undoStack()->redo();
    QCOMPARE(doc.layer(id)->data->size(), size_t(2));
    QCOMPARE(doc.layer(id)->hidden, std::vector<quint8>({1, 0}));
    QVERIFY(doc.layer(id)->selected.empty());
    QCOMPARE(changes.size(), 1);
    QCOMPARE(selection.count(), 1);

    // No selection -> no-op.
    const int stackNow = doc.undoStack()->count();
    changes.clear();
    selection.clear();
    doc.removeSelectedPoints(id);
    QCOMPARE(doc.undoStack()->count(), stackNow);
    QVERIFY(changes.isEmpty());
    QCOMPARE(selection.count(), 0);

    // Selecting all selectable points of a clean layer removes all of them; empty cloud
    // remains valid and undo restores.
    const PointCloudData::Ptr cloud3 = makeCloud({{8, 0, 0}, {9, 0, 0}});
    const LayerId id3 = doc.addLayer(makeLayer(QStringLiteral("全选移除"), cloud3), false);
    doc.selectAll(id3);
    QCOMPARE(doc.selectedCount(id3), size_t(2));
    doc.removeSelectedPoints(id3);
    QCOMPARE(doc.layer(id3)->data->size(), size_t(0));
    QCOMPARE(doc.layer(id3)->data->bounds().isValid(), false);
    QVERIFY(doc.layer(id3)->selected.empty());
    QVERIFY(doc.layer(id3)->hidden.empty());
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(id3)->data->size(), size_t(2));
    QVERIFY(doc.layer(id3)->hidden.empty());
    QCOMPARE(doc.selectedCount(id3), size_t(2));
}

void TestDocument::hideSelectedPointsSemantics()
{
    Document doc;
    const PointCloudData::Ptr cloud = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});
    const LayerId id = doc.addLayer(makeLayer(QStringLiteral("L"), cloud), true);

    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId lid, LayerChangeFlags flags) { changes.append({lid, flags}); });
    QSignalSpy selection(&doc, &Document::selectionChanged);
    const int stackBase = doc.undoStack()->count();

    // No selection -> no-op.
    doc.hideSelectedPoints(id);
    doc.hideSelectedPoints(999);
    QCOMPARE(doc.undoStack()->count(), stackBase);
    QVERIFY(changes.isEmpty());
    QCOMPARE(selection.count(), 0);

    doc.setSelectionIndices(id, {0, 2});
    changes.clear();
    selection.clear();
    const bool visibleBefore = doc.layer(id)->visible;
    doc.hideSelectedPoints(id);
    QCOMPARE(doc.undoStack()->count(), stackBase + 1);
    QCOMPARE(doc.layer(id)->hidden, std::vector<quint8>({1, 0, 1}));
    QVERIFY(doc.layer(id)->selected.empty());
    QCOMPARE(doc.layer(id)->visible, visibleBefore);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));
    QVERIFY(hasFlag(changes.last(), LayerChange::Selection));
    QCOMPARE(selection.count(), 1);
    QCOMPARE(selection.at(0).at(0).toULongLong(), quint64(id));

    // Undo restores hidden and selection.
    changes.clear();
    selection.clear();
    doc.undoStack()->undo();
    QVERIFY(doc.layer(id)->hidden.empty());
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 0, 1}));
    QCOMPARE(doc.selectedCount(id), size_t(2));
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));
    QVERIFY(hasFlag(changes.last(), LayerChange::Selection));
    QCOMPARE(selection.count(), 1);

    // Redo.
    changes.clear();
    selection.clear();
    doc.undoStack()->redo();
    QCOMPARE(doc.layer(id)->hidden, std::vector<quint8>({1, 0, 1}));
    QVERIFY(doc.layer(id)->selected.empty());
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));
    QVERIFY(hasFlag(changes.last(), LayerChange::Selection));
    QCOMPARE(selection.count(), 1);
    doc.undoStack()->undo();

    // Preserves existing hidden mask entries.
    doc.setSelection(id, {0, 0, 0}); // clear selection
    Layer hiddenLayer;
    const PointCloudData::Ptr cloud2 = makeCloud({{5, 0, 0}, {6, 0, 0}, {7, 0, 0}});
    hiddenLayer.data = cloud2;
    hiddenLayer.name = QStringLiteral("已有隐藏");
    hiddenLayer.hidden = {0, 1, 0};
    const LayerId id2 = doc.addLayer(hiddenLayer, false);
    doc.setSelectionIndices(id2, {0, 2});
    doc.hideSelectedPoints(id2);
    QCOMPARE(doc.layer(id2)->hidden, std::vector<quint8>({1, 1, 1}));
    QVERIFY(doc.layer(id2)->selected.empty());
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(id2)->hidden, std::vector<quint8>({0, 1, 0}));
    QCOMPARE(doc.layer(id2)->selected, std::vector<quint8>({1, 0, 1}));
}

void TestDocument::showAllPointsSemantics()
{
    Document doc;
    const PointCloudData::Ptr cloud = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}, {1, 2, 1});
    Layer src = makeLayer(QStringLiteral("L"), cloud);
    src.hidden = {0, 1, 0};
    src.hiddenLabels = {2};
    const LayerId id = doc.addLayer(src, true);
    doc.setLayerVisible(id, false);

    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId lid, LayerChangeFlags flags) { changes.append({lid, flags}); });
    const int stackBefore = doc.undoStack()->count();

    doc.showAllPoints(999);
    QCOMPARE(doc.undoStack()->count(), stackBefore);

    doc.showAllPoints(id);
    QCOMPARE(doc.undoStack()->count(), stackBefore + 1);
    QVERIFY(doc.layer(id)->hidden.empty());
    QVERIFY(doc.layer(id)->hiddenLabels.isEmpty());
    QCOMPARE(doc.layer(id)->visible, false); // visible unchanged
    QCOMPARE(changes.size(), 1);
    QCOMPARE(changes.last().id, id);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));

    // Undo restores both hidden mask and hiddenLabels; visible still unchanged.
    changes.clear();
    doc.undoStack()->undo();
    QCOMPARE(doc.layer(id)->hidden, std::vector<quint8>({0, 1, 0}));
    QCOMPARE(doc.layer(id)->hiddenLabels, QSet<qint32>({2}));
    QCOMPARE(doc.layer(id)->visible, false);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));
    changes.clear();
    doc.undoStack()->redo();
    QVERIFY(doc.layer(id)->hidden.empty());
    QVERIFY(doc.layer(id)->hiddenLabels.isEmpty());
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Visibility));

    // No-op when nothing is hidden.
    const int stackNow = doc.undoStack()->count();
    changes.clear();
    doc.showAllPoints(id);
    QCOMPARE(doc.undoStack()->count(), stackNow);
    QVERIFY(changes.isEmpty());

    // A full-length all-zero hidden mask counts as nothing hidden.
    Layer zeros = makeLayer(QStringLiteral("零掩码"), cloud);
    zeros.hidden = {0, 0, 0};
    const LayerId zeroId = doc.addLayer(zeros, false);
    const int stackZero = doc.undoStack()->count();
    changes.clear();
    doc.showAllPoints(zeroId);
    QCOMPARE(doc.undoStack()->count(), stackZero);
    QVERIFY(changes.isEmpty());
}

void TestDocument::selectionSemantics()
{
    Document doc;
    const PointCloudData::Ptr cloud =
        makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}}, {1, 2, 1, 2});
    Layer src = makeLayer(QStringLiteral("点云"), cloud);
    src.hidden = {0, 1, 0, 0};
    const LayerId id = doc.addLayer(src, true);
    const int stackBase = doc.undoStack()->count();

    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId lid, LayerChangeFlags flags) { changes.append({lid, flags}); });
    QSignalSpy selection(&doc, &Document::selectionChanged);

    QCOMPARE(doc.selectedCount(id), size_t(0));
    QCOMPARE(doc.selectedCount(999), size_t(0));
    QCOMPARE(doc.visiblePointCount(), size_t(3)); // point1 hidden

    // selectAll selects all selectable points (point1 hidden).
    doc.selectAll(id);
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 0, 1, 1}));
    QCOMPARE(doc.selectedCount(id), size_t(3));
    QCOMPARE(selection.count(), 1);
    QCOMPARE(selection.at(0).at(0).toULongLong(), quint64(id));
    QCOMPARE(changes.size(), 1);
    QCOMPARE(changes.last().id, id);
    QVERIFY(hasFlag(changes.last(), LayerChange::Selection));
    QVERIFY(!hasFlag(changes.last(), LayerChange::Geometry));

    // Repeating selectAll emits nothing.
    doc.selectAll(id);
    QCOMPARE(selection.count(), 1);
    QCOMPARE(changes.size(), 1);

    // invertSelection selects unselectable? No, only selectable not yet selected -> none.
    changes.clear();
    selection.clear();
    doc.invertSelection(id);
    QVERIFY(doc.layer(id)->selected.empty());
    QCOMPARE(selection.count(), 1);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Selection));
    doc.invertSelection(id);
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 0, 1, 1}));
    QCOMPARE(selection.count(), 2);
    QCOMPARE(changes.size(), 2);

    // invert again from {0,2,3} -> no selectable unselected -> empty.
    doc.invertSelection(id);
    QVERIFY(doc.layer(id)->selected.empty());
    QCOMPARE(selection.count(), 3);

    // clearSelection when empty is a no-op.
    changes.clear();
    selection.clear();
    doc.clearSelection(id);
    QCOMPARE(selection.count(), 0);
    QVERIFY(changes.isEmpty());

    // Wrong-size setSelection is ignored.
    changes.clear();
    selection.clear();
    doc.setSelection(id, {1, 1});
    QVERIFY(doc.layer(id)->selected.empty());
    QCOMPARE(selection.count(), 0);
    doc.setSelection(id, {1, 1, 1, 1, 1});
    QVERIFY(doc.layer(id)->selected.empty());
    QCOMPARE(selection.count(), 0);
    doc.setSelection(999, {1, 1, 1, 1});
    QCOMPARE(selection.count(), 0);

    // setSelection normalizes values to 0/1.
    doc.setSelection(id, {2, 1, 0, 1});
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 1, 0, 1}));
    QCOMPARE(selection.count(), 1);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Selection));

    // Same effective selection emits nothing.
    doc.setSelection(id, {2, 5, 0, 1});
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 1, 0, 1}));
    QCOMPARE(selection.count(), 1);
    QCOMPARE(changes.size(), 1);

    // All zero clears selection and emits.
    doc.setSelection(id, {0, 0, 0, 0});
    QVERIFY(doc.layer(id)->selected.empty());
    QCOMPARE(selection.count(), 2);
    QCOMPARE(changes.size(), 2);

    // clearSelection with selection clears and emits.
    doc.setSelectionIndices(id, {0, 2});
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 0, 1, 0}));
    changes.clear();
    selection.clear();
    doc.clearSelection(id);
    QVERIFY(doc.layer(id)->selected.empty());
    QCOMPARE(selection.count(), 1);
    QCOMPARE(changes.size(), 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Selection));

    // setSelectionIndices ignores only out-of-range/negative indices.
    doc.setSelectionIndices(id, {0, 1, 2, 3, 99, -1});
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 1, 1, 1}));
    selection.clear();
    changes.clear();
    doc.setSelectionIndices(id, {3, 1, 0, 2, 2});
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 1, 1, 1}));
    QCOMPARE(selection.count(), 0);
    QVERIFY(changes.isEmpty());
    doc.setSelectionIndices(999, {0});
    QCOMPARE(selection.count(), 0);

    // Runtime selection never pushes onto undo stack.
    QCOMPARE(doc.undoStack()->count(), stackBase);

    // Clearing when nothing selected is no-op.
    doc.clearSelection(id);
    QVERIFY(doc.layer(id)->selected.empty());
    selection.clear();
    doc.clearSelection(id);
    QCOMPARE(selection.count(), 0);
}

void TestDocument::selectionWithHiddenLabels()
{
    Document doc;
    const PointCloudData::Ptr cloud = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}},
                                                {1, 2, 1, 2});
    PointCloudBuilder b(*cloud);
    b.setLabels(QStringLiteral("other"), {5, 5, 5, 5});
    const PointCloudData::Ptr withOther = b.build();
    QVERIFY(withOther);
    const LayerId id = doc.addLayer(makeLayer(QStringLiteral("L"), withOther), true);
    QCOMPARE(doc.layer(id)->color.labelField, QString());

    // labelField empty -> first label field ("classification").
    doc.setLayerHiddenLabels(id, {2});
    QCOMPARE(doc.visiblePointCount(), size_t(2));
    QCOMPARE(doc.layer(id)->hiddenLabels, QSet<qint32>({2}));
    doc.selectAll(id);
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 0, 1, 0}));
    QCOMPARE(doc.selectedCount(id), size_t(2));

    // Invert only within selectable points.
    doc.invertSelection(id);
    QVERIFY(doc.layer(id)->selected.empty());
    doc.invertSelection(id);
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 0, 1, 0}));

    // Switch labelField to "other" (value 5 not hidden) -> all 4 points selectable.
    ColorConfig cfg = doc.layer(id)->color;
    cfg.labelField = QStringLiteral("other");
    doc.setLayerColorConfig(id, cfg);
    QCOMPARE(doc.visiblePointCount(), size_t(4));
    doc.selectAll(id);
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 1, 1, 1}));
    QCOMPARE(doc.selectedCount(id), size_t(4));

    // Non-existent labelField -> no hiddenLabels constraint.
    cfg.labelField = QStringLiteral("does-not-exist");
    doc.setLayerColorConfig(id, cfg);
    QCOMPARE(doc.visiblePointCount(), size_t(4));
    doc.selectAll(id);
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 1, 1, 1}));

    // Switch back to classification and hide both labels 1 and 2 -> nothing selectable.
    cfg.labelField = QStringLiteral("classification");
    doc.setLayerColorConfig(id, cfg);
    doc.setLayerHiddenLabels(id, {1, 2});
    QCOMPARE(doc.visiblePointCount(), size_t(0));
    QSignalSpy selection(&doc, &Document::selectionChanged);
    doc.selectAll(id);
    QVERIFY(doc.layer(id)->selected.empty());
    QCOMPARE(doc.selectedCount(id), size_t(0));
    QCOMPARE(selection.count(), 1); // cleared previous selection
    doc.selectAll(id);
    QCOMPARE(selection.count(), 1); // no-op now
    doc.invertSelection(id);
    QVERIFY(doc.layer(id)->selected.empty());
    QCOMPARE(selection.count(), 1);

    // Explicit index lists are applied literally (only out-of-range indices are ignored).
    doc.setLayerHiddenLabels(id, {2});
    doc.setSelectionIndices(id, {0, 1, 2, 3});
    QCOMPARE(doc.layer(id)->selected, std::vector<quint8>({1, 1, 1, 1}));

    // ShowAllPoints clears hiddenLabels and restores visibility count.
    doc.showAllPoints(id);
    QVERIFY(doc.layer(id)->hiddenLabels.isEmpty());
    QCOMPARE(doc.visiblePointCount(), size_t(4));
}

void TestDocument::uniqueNamesAndLayerIdByName()
{
    Document doc;
    QCOMPARE(doc.uniqueLayerName(QString()), QStringLiteral("图层"));
    QCOMPARE(doc.uniqueLayerName(QStringLiteral("A")), QStringLiteral("A"));
    QCOMPARE(doc.layerIdByName(QStringLiteral("A")), kInvalidLayerId);

    const PointCloudData::Ptr cloud = makeCloud({{0, 0, 0}});
    const LayerId idDefault = doc.addLayer(makeLayer(QStringLiteral("图层"), cloud));
    const LayerId idDefault2 = doc.addLayer(makeLayer(QStringLiteral("图层 2"), cloud));
    const LayerId idA = doc.addLayer(makeLayer(QStringLiteral("A"), cloud));
    const LayerId idA2 = doc.addLayer(makeLayer(QStringLiteral("A"), cloud));
    QVERIFY(idDefault != kInvalidLayerId);
    QVERIFY(idDefault2 != idDefault);
    QVERIFY(idA != kInvalidLayerId);
    QVERIFY(idA2 != idA);

    QCOMPARE(doc.uniqueLayerName(QString()), QStringLiteral("图层 3"));
    QCOMPARE(doc.uniqueLayerName(QStringLiteral("图层")), QStringLiteral("图层 3"));
    QCOMPARE(doc.uniqueLayerName(QStringLiteral("图层 2")), QStringLiteral("图层 2 2"));
    QCOMPARE(doc.uniqueLayerName(QStringLiteral("A")), QStringLiteral("A 2"));
    QCOMPARE(doc.uniqueLayerName(QStringLiteral("B")), QStringLiteral("B"));

    QCOMPARE(doc.layerIdByName(QStringLiteral("A")), idA);
    QCOMPARE(doc.layerIdByName(QStringLiteral("图层 2")), idDefault2);
    QCOMPARE(doc.layerIdByName(QStringLiteral("nope")), kInvalidLayerId);
}

void TestDocument::visibilityCounts()
{
    Document doc;
    const PointCloudData::Ptr c1 = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}}, {1, 2, 1, 3});
    const PointCloudData::Ptr c2 = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}, {1, 2, 3});
    const PointCloudData::Ptr c3 = makeCloud({{0, 0, 0}, {1, 0, 0}}, {1, 2});

    Layer l1 = makeLayer(QStringLiteral("L1"), c1);
    l1.hidden = {1, 0, 0, 0};
    const LayerId id1 = doc.addLayer(l1, true); // 4 pts, hidden p0, hiddenLabels {2} hides p1 -> 2 visible
    doc.setLayerHiddenLabels(id1, {2});
    const LayerId id2 = doc.addLayer(makeLayer(QStringLiteral("L2"), c2), false);
    doc.setLayerVisible(id2, false);
    const LayerId id3 = doc.addLayer(makeLayer(QStringLiteral("L3"), c3), false);

    QCOMPARE(doc.totalPointCount(), size_t(9));
    QCOMPARE(doc.visiblePointCount(), size_t(2 + 0 + 2));
    QCOMPARE(doc.selectedCount(id1), size_t(0));
    QCOMPARE(doc.selectedCount(id2), size_t(0));

    doc.setLayerVisible(id2, true);
    QCOMPARE(doc.visiblePointCount(), size_t(2 + 3 + 2));

    doc.setLayerHiddenLabels(id1, {});
    QCOMPARE(doc.visiblePointCount(), size_t(3 + 3 + 2));

    doc.setLayerHiddenLabels(id3, {1});
    QCOMPARE(doc.visiblePointCount(), size_t(3 + 3 + 1));

    // Selection count is per layer.
    doc.setSelectionIndices(id3, {1}); // index 1 has label 2, not hidden (hiddenLabels {1}) -> selectable
    QCOMPARE(doc.selectedCount(id3), size_t(1));
    QCOMPARE(doc.selectedCount(id1), size_t(0));

    doc.removeLayer(id2);
    QCOMPARE(doc.totalPointCount(), size_t(6));
    QCOMPARE(doc.visiblePointCount(), size_t(3 + 1));
}

void TestDocument::previewTransform()
{
    Document doc;
    const PointCloudData::Ptr cloud = makeCloud({{0, 0, 0}, {1, 0, 0}});
    const LayerId id = doc.addLayer(makeLayer(QStringLiteral("L"), cloud), true);
    const int stackCount = doc.undoStack()->count();
    QList<ChangeEvent> changes;
    connect(&doc, &Document::layerChanged, this,
            [&](LayerId lid, LayerChangeFlags flags) { changes.append({lid, flags}); });

    Mat4d m;
    m(0, 3) = 1.5;
    m(1, 3) = -2.5;
    m(2, 3) = 3.5;
    QVERIFY(!doc.layer(id)->hasPreviewTransform);
    doc.setPreviewTransform(id, &m);
    QVERIFY(doc.layer(id)->hasPreviewTransform);
    QVERIFY(doc.layer(id)->previewTransform.isApprox(m, 0.0));
    QCOMPARE(changes.size(), 1);
    QCOMPARE(changes.last().id, id);
    QVERIFY(hasFlag(changes.last(), LayerChange::Transform));
    QCOMPARE(doc.undoStack()->count(), stackCount);
    QCOMPARE(doc.undoStack()->index(), stackCount);

    // Other layer edits do not clear preview.
    doc.setLayerVisible(id, true);
    QVERIFY(doc.layer(id)->hasPreviewTransform);
    QVERIFY(doc.layer(id)->previewTransform.isApprox(m, 0.0));

    // setLayerVisible with same value emits nothing.
    const int changeCount = changes.size();
    doc.setLayerVisible(id, true);
    QCOMPARE(changes.size(), changeCount);

    doc.setPreviewTransform(id, nullptr);
    QVERIFY(!doc.layer(id)->hasPreviewTransform);
    QVERIFY(doc.layer(id)->previewTransform.isApprox(Mat4d(), 0.0));
    QCOMPARE(changes.size(), changeCount + 1);
    QVERIFY(hasFlag(changes.last(), LayerChange::Transform));

    // Undo stack has no preview commands.
    QCOMPARE(doc.undoStack()->count(), stackCount);
}

void TestDocument::undoStackCommandTextsChinese()
{
    Document doc;
    const PointCloudData::Ptr cloud = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});
    const LayerId id = doc.addLayer(makeLayer(QStringLiteral("L"), cloud), true);
    QVERIFY(!doc.undoStack()->undoText().isEmpty());
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("添加图层"));

    doc.renameLayer(id, QStringLiteral("M"));
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("重命名图层"));
    doc.setLayerVisible(id, false);
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("隐藏图层"));
    doc.setLayerVisible(id, true);
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("显示图层"));
    doc.setLayerPointSize(id, 5.0f);
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("修改点大小"));
    doc.setLayerOpacity(id, 0.5f);
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("修改不透明度"));
    doc.setLayerHiddenLabels(id, {1});
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("修改隐藏实例"));
    ColorConfig cfg = doc.layer(id)->color;
    cfg.mode = ColorMode::Rgb;
    doc.setLayerColorConfig(id, cfg);
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("修改颜色设置"));

    doc.setSelectionIndices(id, {0});
    doc.hideSelectedPoints(id);
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("隐藏选中点"));
    doc.showAllPoints(id);
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("显示全部点"));
    doc.setSelectionIndices(id, {0});
    doc.removeSelectedPoints(id);
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("移除选中点"));
    doc.undoStack()->undo();

    doc.setSelectionIndices(id, {0});
    doc.extractSelected(id);
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("添加图层"));
    doc.undoStack()->undo();

    const LayerId cropId = doc.cropLayer(id, validBox(0, 0, 0, 1, 1, 1), true);
    QVERIFY(cropId != kInvalidLayerId);
    doc.undoStack()->undo();
    // Macro commands show the macro text.
    doc.undoStack()->redo(); // redo macro is not available after undoing child? redo stack has macro
    QCOMPARE(doc.undoStack()->undoText(), QStringLiteral("裁剪图层"));
    doc.undoStack()->undo();
}

QTEST_GUILESS_MAIN(TestDocument)
#include "test_document.moc"
