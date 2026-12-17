// Independent acceptance tests for the frozen core contract (A1).
#include "pcv/core/document.h"
#include "pcv/core/point_cloud.h"

#include <QSignalSpy>
#include <QUndoStack>
#include <QtTest>

#include <cmath>
#include <limits>
#include <vector>

using namespace pcv;

namespace {

PointCloudData::Ptr makeCloud(std::vector<Vec3d> worldPts, bool withColors = true,
                              bool withNormals = false, bool withFields = true)
{
    PointCloudBuilder b;
    b.setWorldPoints(worldPts, true);
    if (withColors) {
        std::vector<Color3u8> colors;
        for (size_t i = 0; i < worldPts.size(); ++i) {
            colors.push_back(Color3u8{static_cast<quint8>(i * 10), static_cast<quint8>(i * 20),
                                      static_cast<quint8>(i * 30)});
        }
        b.setColors(colors);
    }
    if (withNormals) {
        std::vector<Vec3f> normals(worldPts.size(), Vec3f{0.0f, 0.0f, 1.0f});
        b.setNormals(normals);
    }
    if (withFields) {
        std::vector<float> inten;
        std::vector<qint32> cls;
        for (size_t i = 0; i < worldPts.size(); ++i) {
            inten.push_back(static_cast<float>(i + 1));
            cls.push_back(static_cast<qint32>((i % 3) + 1));
        }
        b.setScalar("intensity", inten);
        b.setLabels("classification", cls, {{1, "地面"}, {2, "植被"}, {3, "建筑"}});
    }
    QString err;
    auto data = b.build(&err);
    if (!data)
        qFatal("fixture build failed: %s", qPrintable(err));
    return data;
}

struct DocObserver {
    int added = 0;
    int removed = 0;
    int changed = 0;
    LayerChangeFlags lastFlags = LayerChange::None;
    int activeChanged = 0;
    int selectionChanged = 0;

    void attach(Document* doc)
    {
        QObject::connect(doc, &Document::layerAdded, doc, [this](LayerId) { ++added; });
        QObject::connect(doc, &Document::layerRemoved, doc, [this](LayerId) { ++removed; });
        QObject::connect(doc, &Document::layerChanged, doc,
                         [this](LayerId, LayerChangeFlags f) {
                             ++changed;
                             lastFlags = f;
                         });
        QObject::connect(doc, &Document::activeLayerChanged, doc, [this](LayerId) { ++activeChanged; });
        QObject::connect(doc, &Document::selectionChanged, doc, [this](LayerId) { ++selectionChanged; });
    }
};

} // namespace

class TestAcceptanceCore : public QObject {
    Q_OBJECT

private slots:
    void typesAndTransforms()
    {
        // Column-major convention.
        Mat4d rz;
        // 90 deg about Z: x' = -y, y' = x.
        rz(0, 0) = 0;
        rz(0, 1) = -1;
        rz(1, 0) = 1;
        rz(1, 1) = 0;
        const Vec3d p = rz.mapPoint({1.0, 0.0, 0.0});
        QVERIFY(std::abs(p.x - 0.0) < 1e-12);
        QVERIFY(std::abs(p.y - 1.0) < 1e-12);
        bool ok = false;
        const Mat4d inv = rz.inverse(&ok);
        QVERIFY(ok);
        QVERIFY((rz * inv).isApprox(Mat4d::identity()));

        Bounds b;
        QVERIFY(!b.isValid());
        b.min = {0, 0, 0};
        b.max = {1, 2, 3};
        b.valid = true;
        QVERIFY(b.contains({0, 0, 0}));
        QVERIFY(b.contains({1, 2, 3}));
        QVERIFY(!b.contains({1.0001, 2, 3}));
        QCOMPARE(b.center().x, 0.5);
        QCOMPARE(b.extents().z, 3.0);
    }

    void pointCloudBuilderAndFields()
    {
        PointCloudBuilder b;
        b.setOrigin({1000.0, 2000.0, 3000.0});
        b.addWorldPoint({1000.5, 2000.25, 3000.75});
        b.addWorldPoint({1002.5, 2003.25, 3005.75});
        b.setNormals({Vec3f{0, 0, 1}, Vec3f{0, 1, 0}});
        b.setColors({Color3u8{1, 2, 3}, Color3u8{4, 5, 6}});
        b.setScalar("intensity", {7.5f, 8.5f});
        b.setLabels("cls", {2, 5}, {{2, "地面"}, {5, "植被"}});
        QString err;
        QVERIFY2(b.validate(&err), qPrintable(err));
        auto data = b.build(&err);
        QVERIFY(data);
        QCOMPARE(data->size(), size_t(2));
        QCOMPARE(data->origin().x, 1000.0);
        QCOMPARE(data->worldPoint(1).x, 1002.5);
        QVERIFY(std::abs(data->worldPoint(1).z - 3005.75) < 1e-4);
        QVERIFY(data->hasNormals());
        QVERIFY(data->hasColors());
        QVERIFY(data->hasScalar("intensity"));
        QCOMPARE(data->scalars("intensity").size(), size_t(2));
        QVERIFY(!data->hasScalar("missing"));
        QVERIFY(data->scalars("missing").empty());
        QCOMPARE(data->labelFields(), QStringList{"cls"});
        QCOMPARE(data->labelNames("cls").value(2), QString("地面"));
        QCOMPARE(data->uniqueLabels("cls"), QList<qint32>({2, 5}));
        QCOMPARE(data->colorScalarFields().first(), QString("elevation"));
        QVERIFY(data->colorScalarFields().contains("intensity"));
        QVERIFY(isElevationField("elevation"));
        QVERIFY(std::isnan(data->scalarValue("missing", 0)));
        // Elevation is world Z, not local Z.
        QVERIFY(std::abs(data->scalarValue("elevation", 1) - 3005.75) < 1e-4);
        QCOMPARE(data->scalarValue("intensity", 0), 7.5f);

        Bounds bounds = data->bounds();
        QVERIFY(bounds.isValid());
        QVERIFY(std::abs(bounds.min.z - 3000.75) < 1e-4);
        QVERIFY(std::abs(bounds.max.x - 1002.5) < 1e-4);
    }

    void pointCloudSetWorldPointsAndValidation()
    {
        PointCloudBuilder b;
        b.setWorldPoints({{500000.0, 4100000.0, 100.0}, {500001.0, 4100002.0, 101.0}}, true);
        auto d = b.build();
        QVERIFY(d);
        QCOMPARE(d->origin().x, 500000.0);
        QVERIFY(std::abs(d->worldPoint(1).y - 4100002.0) < 1e-3);
        QVERIFY(std::abs(d->worldPoint(1).x - 500001.0) < 1e-3);

        // Mismatched normals size must fail validation.
        PointCloudBuilder bad;
        bad.setPoints({Vec3f{0, 0, 0}, Vec3f{1, 0, 0}});
        bad.setNormals({Vec3f{0, 0, 1}});
        QString err;
        QVERIFY(!bad.validate(&err));
        QVERIFY(!err.isEmpty());
        QVERIFY(bad.build(&err) == nullptr);

        // NaN points must fail validation.
        PointCloudBuilder nanBuilder;
        nanBuilder.setPoints({Vec3f{std::numeric_limits<float>::quiet_NaN(), 0, 0}});
        err.clear();
        QVERIFY(!nanBuilder.validate(&err));
        QVERIFY(!err.isEmpty());

        // Empty field name must fail.
        PointCloudBuilder emptyName;
        emptyName.setPoints({Vec3f{0, 0, 0}});
        emptyName.setScalar("", {1.0f});
        err.clear();
        QVERIFY(!emptyName.validate(&err));
    }

    void transformPointCloudWorldSpace()
    {
        // Points at (1,0,0), (0,1,0) with world origin around 100.
        PointCloudBuilder b;
        b.setOrigin({100.0, 200.0, 300.0});
        b.setPoints({Vec3f{1, 0, 0}, Vec3f{0, 1, 0}});
        b.setNormals({Vec3f{1, 0, 0}, Vec3f{0, 0, 1}});
        b.setColors({Color3u8{1, 2, 3}, Color3u8{4, 5, 6}});
        b.setScalar("s", {1.0f, 2.0f});
        b.setLabels("l", {0, 1});
        auto in = b.build();
        QVERIFY(in);

        Mat4d T;
        // 90 deg about Z plus translation (10, 20, 30).
        T(0, 0) = 0;
        T(0, 1) = -1;
        T(1, 0) = 1;
        T(1, 1) = 0;
        T(0, 3) = 10;
        T(1, 3) = 20;
        T(2, 3) = 30;

        auto out = transformPointCloud(*in, T);
        QVERIFY(out);
        QCOMPARE(out->size(), size_t(2));
        const Vec3d w0 = out->worldPoint(0);
        const Vec3d w1 = out->worldPoint(1);
        // Transform is applied in world coordinates:
        // (101,200,300) -> (-190,121,330)
        QVERIFY(std::abs(w0.x - (-190.0)) < 1e-3);
        QVERIFY(std::abs(w0.y - 121.0) < 1e-3);
        QVERIFY(std::abs(w0.z - 330.0) < 1e-3);
        // (100,201,300) -> (-191,120,330)
        QVERIFY(std::abs(w1.x - (-191.0)) < 1e-3);
        QVERIFY(std::abs(w1.y - 120.0) < 1e-3);
        QCOMPARE(out->hasNormals(), true);
        // (1,0,0) -> (0,1,0)
        QVERIFY(std::abs(out->normals()[0].x) < 1e-5);
        QVERIFY(std::abs(out->normals()[0].y - 1.0) < 1e-5);
        // (0,0,1) unchanged.
        QVERIFY(std::abs(out->normals()[1].z - 1.0) < 1e-5);
        QCOMPARE(out->colors()[1].r, quint8(4));
        QCOMPARE(out->scalars("s")[1], 2.0f);
        QCOMPARE(out->labels("l")[0], 0);
    }

    void addLayerOrderAndNaming()
    {
        Document doc;
        DocObserver obs;
        obs.attach(&doc);
        QVERIFY(doc.undoStack() != nullptr);
        QCOMPARE(doc.layerCount(), 0);
        QCOMPARE(doc.activeLayerId(), LayerId(kInvalidLayerId));

        Layer l1;
        l1.name = "Cloud";
        l1.data = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});
        const LayerId id1 = doc.addLayer(l1);
        QVERIFY(id1 != kInvalidLayerId);
        QCOMPARE(doc.activeLayerId(), id1);
        QCOMPARE(doc.layer(id1)->name, QString("Cloud"));
        QCOMPARE(obs.added, 1);
        QVERIFY(obs.activeChanged >= 1);

        Layer bad;
        bad.name = "bad";
        QCOMPARE(doc.addLayer(bad), LayerId(kInvalidLayerId));
        QCOMPARE(doc.layerCount(), 1);

        Layer l2;
        l2.name = "Cloud";
        l2.data = makeCloud({{3, 0, 0}});
        const LayerId id2 = doc.addLayer(l2, false);
        QCOMPARE(doc.activeLayerId(), id1);
        QCOMPARE(doc.layerIds(), QList<LayerId>({id1, id2}));

        // Inserted after the active layer.
        Layer l3;
        l3.name = "Third";
        l3.data = makeCloud({{4, 0, 0}});
        const LayerId id3 = doc.addLayer(l3, false);
        QCOMPARE(doc.layerIds(), QList<LayerId>({id1, id3, id2}));

        QCOMPARE(doc.uniqueLayerName("Cloud"), QString("Cloud 2"));
        // "Cloud 2" is not used as a layer name, so the base itself is free.
        QCOMPARE(doc.uniqueLayerName("Cloud 2"), QString("Cloud 2"));
        QCOMPARE(doc.uniqueLayerName("Brand New"), QString("Brand New"));
        QCOMPARE(doc.layerIdByName("Third"), id3);
        QCOMPARE(doc.layerIdByName("nope"), LayerId(kInvalidLayerId));
        QCOMPARE(doc.undoStack()->count(), 3);

        // Undo removes the last added layer.
        doc.undoStack()->undo();
        QCOMPARE(doc.layerCount(), 2);
        QCOMPARE(doc.layerIds(), QList<LayerId>({id1, id2}));
        QCOMPARE(obs.removed, 1);
        doc.undoStack()->redo();
        QCOMPARE(doc.layerIds(), QList<LayerId>({id1, id3, id2}));
    }

    void layerPropertiesUndoRedo()
    {
        Document doc;
        DocObserver obs;
        obs.attach(&doc);
        Layer l;
        l.name = "L";
        l.data = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}, true, false, true);
        const LayerId id = doc.addLayer(l);
        const int baseCount = doc.undoStack()->count();

        doc.renameLayer(id, "Renamed");
        QCOMPARE(doc.layer(id)->name, QString("Renamed"));
        QCOMPARE(doc.undoStack()->count(), baseCount + 1);
        QVERIFY(obs.lastFlags.testFlag(LayerChange::Metadata));

        doc.setLayerVisible(id, false);
        QCOMPARE(doc.layer(id)->visible, false);
        QVERIFY(obs.lastFlags.testFlag(LayerChange::Visibility));
        const int countBefore = obs.changed;
        doc.setLayerVisible(id, false); // no-op should not push
        QCOMPARE(doc.undoStack()->count(), baseCount + 2);
        QCOMPARE(obs.changed, countBefore);

        doc.setLayerPointSize(id, 5.0f);
        QCOMPARE(doc.layer(id)->pointSize, 5.0f);
        QVERIFY(obs.lastFlags.testFlag(LayerChange::Appearance));
        doc.setLayerPointSize(id, 999.0f);
        QCOMPARE(doc.layer(id)->pointSize, 50.0f);
        doc.setLayerOpacity(id, -2.0f);
        QCOMPARE(doc.layer(id)->opacity, 0.0f);
        doc.setLayerOpacity(id, 2.0f);
        QCOMPARE(doc.layer(id)->opacity, 1.0f);

        ColorConfig cfg;
        cfg.mode = ColorMode::Single;
        cfg.singleColor = Color3u8{10, 20, 30};
        doc.setLayerColorConfig(id, cfg);
        QCOMPARE(doc.layer(id)->color.mode, ColorMode::Single);
        QVERIFY(obs.lastFlags.testFlag(LayerChange::Color));

        doc.setLayerHiddenLabels(id, {1, 2});
        QVERIFY(doc.layer(id)->hiddenLabels == QSet<qint32>({1, 2}));
        QVERIFY(obs.lastFlags.testFlag(LayerChange::Visibility));

        // Undo chain back to base (count() includes redoable commands; use index()).
        while (doc.undoStack()->index() > baseCount && doc.undoStack()->canUndo())
            doc.undoStack()->undo();
        QCOMPARE(doc.undoStack()->index(), baseCount);
        QVERIFY(doc.layer(id)->visible == true);
        QCOMPARE(doc.layer(id)->name, QString("L"));
        QCOMPARE(doc.layer(id)->pointSize, 2.0f);
        QVERIFY(doc.layer(id)->hiddenLabels.isEmpty());
        while (doc.undoStack()->canRedo())
            doc.undoStack()->redo();
        QCOMPARE(doc.layer(id)->name, QString("Renamed"));
        QVERIFY(doc.layer(id)->hiddenLabels == QSet<qint32>({1, 2}));
    }


    void selectionSemantics()
    {
        Document doc;
        DocObserver obs;
        obs.attach(&doc);
        Layer l;
        l.name = "Sel";
        // Points with labels 1,2,3,1,2 (classification from makeCloud uses (i%3)+1).
        l.data = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}}, true, false, true);
        const LayerId id = doc.addLayer(l);
        const int undoCount = doc.undoStack()->count();

        // Hide label 2 => points 1 and 4 are not selectable.
        doc.setLayerHiddenLabels(id, {2});
        QCOMPARE(doc.visiblePointCount(), size_t(3));
        doc.selectAll(id);
        const Layer* cur = doc.layer(id);
        QCOMPARE(doc.selectedCount(id), size_t(3));
        QCOMPARE(cur->selected[0], quint8(1));
        QCOMPARE(cur->selected[1], quint8(0));
        QCOMPARE(cur->selected[2], quint8(1));
        QCOMPARE(cur->selected[3], quint8(1));
        QCOMPARE(cur->selected[4], quint8(0));
        QVERIFY(obs.lastFlags.testFlag(LayerChange::Selection));
        QVERIFY(obs.selectionChanged >= 1);
        // Selection changes must not enter the undo stack.
        QCOMPARE(doc.undoStack()->count(), undoCount + 1); // hiddenLabels command only

        doc.invertSelection(id);
        cur = doc.layer(id);
        QCOMPARE(doc.selectedCount(id), size_t(0));
        QVERIFY(cur->selected[0] == 0 && cur->selected[1] == 0 && cur->selected[4] == 0);

        doc.setSelectionIndices(id, {0, 3, 99, -1});
        cur = doc.layer(id);
        QCOMPARE(doc.selectedCount(id), size_t(2));
        QCOMPARE(cur->selected[0], quint8(1));
        QCOMPARE(cur->selected[3], quint8(1));

        // Invalid mask size ignored.
        doc.setSelection(id, {1, 1});
        QCOMPARE(doc.selectedCount(id), size_t(2));

        // Normalizes non-zero values to 1.
        doc.setSelection(id, {2, 0, 0, 0, 0});
        cur = doc.layer(id);
        QCOMPARE(doc.selectedCount(id), size_t(1));
        QCOMPARE(cur->selected[0], quint8(1));

        doc.clearSelection(id);
        QCOMPARE(doc.selectedCount(id), size_t(0));
        QVERIFY(doc.layer(id)->selected.empty() || doc.selectedCount(id) == 0);
    }

    void hideShowAndRemovePoints()
    {
        Document doc;
        Layer l;
        l.name = "Pts";
        l.data = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}}, true, false, true);
        l.hidden = {0, 0, 0, 1, 0}; // point 3 hidden
        const LayerId id = doc.addLayer(l);

        doc.setSelectionIndices(id, {0, 2});
        const int beforeHide = doc.undoStack()->count();
        doc.hideSelectedPoints(id);
        QCOMPARE(doc.undoStack()->count(), beforeHide + 1);
        QVERIFY(doc.layer(id)->hidden == std::vector<quint8>({1, 0, 1, 1, 0}));
        QCOMPARE(doc.selectedCount(id), size_t(0));
        QCOMPARE(doc.visiblePointCount(), size_t(2));
        doc.undoStack()->undo();
        QVERIFY(doc.layer(id)->hidden == std::vector<quint8>({0, 0, 0, 1, 0}));
        QCOMPARE(doc.selectedCount(id), size_t(2));
        doc.undoStack()->redo();
        QVERIFY(doc.layer(id)->hidden == std::vector<quint8>({1, 0, 1, 1, 0}));

        // showAll clears hidden mask and hiddenLabels.
        doc.setLayerHiddenLabels(id, {1});
        const int beforeShow = doc.undoStack()->count();
        doc.showAllPoints(id);
        QCOMPARE(doc.undoStack()->count(), beforeShow + 1);
        QVERIFY(doc.layer(id)->hidden.empty());
        QVERIFY(doc.layer(id)->hiddenLabels.isEmpty());
        QCOMPARE(doc.visiblePointCount(), size_t(5));
        doc.undoStack()->undo();
        QVERIFY(doc.layer(id)->hidden == std::vector<quint8>({1, 0, 1, 1, 0}));
        QVERIFY(doc.layer(id)->hiddenLabels == QSet<qint32>({1}));
        // show all when nothing hidden is a no-op.
        doc.showAllPoints(id);
        const int afterShow = doc.undoStack()->count();
        doc.showAllPoints(id);
        QCOMPARE(doc.undoStack()->count(), afterShow);
        // Undo the effective showAll so the previous hidden state is restored for the remap test.
        doc.undoStack()->undo();
        QVERIFY(doc.layer(id)->hidden == std::vector<quint8>({1, 0, 1, 1, 0}));

        // Remove selected points in place with hidden remap and undo.
        doc.setSelectionIndices(id, {1, 3}); // remove point 1 (visible), point 3 (hidden)
        const auto originalData = doc.layer(id)->data;
        const int beforeRemove = doc.undoStack()->index();
        doc.removeSelectedPoints(id);
        QCOMPARE(doc.undoStack()->index(), beforeRemove + 1);
        const Layer* cur = doc.layer(id);
        QCOMPARE(cur->name, QString("Pts"));
        QCOMPARE(cur->kind, LayerKind::Imported);
        QCOMPARE(cur->data->size(), size_t(3));
        // Remaining original indices: 0, 2, 4.
        QVERIFY(std::abs(cur->data->worldPoint(0).x - 0.0) < 1e-5);
        QVERIFY(std::abs(cur->data->worldPoint(1).x - 2.0) < 1e-5);
        QVERIFY(std::abs(cur->data->worldPoint(2).x - 4.0) < 1e-5);
        QCOMPARE(cur->data->colors()[1].r, quint8(20));
        QCOMPARE(cur->data->scalars("intensity")[2], 5.0f);
        QCOMPARE(cur->data->labels("classification")[1], qint32(3));
        QCOMPARE(doc.selectedCount(id), size_t(0));
        // Old hidden mask {1,0,1,1,0} on kept indices 0,2,4 -> {1,1,0}.
        QVERIFY(cur->hidden == std::vector<quint8>({1, 1, 0}));
        doc.undoStack()->undo();
        QVERIFY(doc.layer(id)->data.get() == originalData.get());
        QCOMPARE(doc.layer(id)->data->size(), size_t(5));
        QVERIFY(doc.layer(id)->hidden == std::vector<quint8>({1, 0, 1, 1, 0}));
        QCOMPARE(doc.selectedCount(id), size_t(2));
        doc.undoStack()->redo();
        QCOMPARE(doc.layer(id)->data->size(), size_t(3));

        // Removing with no selection is a no-op.
        const int count = doc.undoStack()->count();
        doc.clearSelection(id);
        doc.removeSelectedPoints(id);
        QCOMPARE(doc.undoStack()->count(), count);
    }

    void cropAndExtract()
    {
        Document doc;
        Layer l;
        l.name = "Cloud";
        l.data = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}});
        l.hidden = {0, 0, 1, 0, 0};
        l.selected = {0, 1, 0, 0, 0};
        l.color.mode = ColorMode::Single;
        l.color.singleColor = Color3u8{9, 8, 7};
        const LayerId id = doc.addLayer(l);

        Bounds box;
        box.valid = true;
        box.min = {0.5, -1, -1};
        box.max = {3.5, 1, 1};
        const int before = doc.undoStack()->count();
        const LayerId cropped = doc.cropLayer(id, box, true);
        QVERIFY(cropped != kInvalidLayerId);
        QCOMPARE(doc.undoStack()->count(), before + 1); // single composite step
        QCOMPARE(doc.activeLayerId(), cropped);
        const Layer* c = doc.layer(cropped);
        QVERIFY(c != nullptr);
        QCOMPARE(c->kind, LayerKind::Cropped);
        QCOMPARE(c->name, QString("Cloud 裁剪"));
        QCOMPARE(c->data->size(), size_t(3));
        QVERIFY(std::abs(c->data->worldPoint(0).x - 1.0) < 1e-5);
        QVERIFY(std::abs(c->data->worldPoint(2).x - 3.0) < 1e-5);
        QCOMPARE(c->color.mode, ColorMode::Single);
        QCOMPARE(c->color.singleColor.r, quint8(9));
        // Original indices 1,2,3; hidden was {0,0,1,0,0} -> {0,1,0}
        QVERIFY(c->hidden == std::vector<quint8>({0, 1, 0}));
        QVERIFY(doc.selectedCount(cropped) == 0);
        QCOMPARE(doc.layer(id)->visible, false);

        doc.undoStack()->undo();
        QCOMPARE(doc.layer(id)->visible, true);
        QVERIFY(doc.layer(cropped) == nullptr);
        QCOMPARE(doc.layerCount(), 1);
        QCOMPARE(doc.activeLayerId(), id);
        doc.undoStack()->redo();
        QCOMPARE(doc.activeLayerId(), cropped);

        // keepInside=false on original (need original visible; operate by id regardless).
        const LayerId outside = doc.cropLayer(id, box, false);
        QVERIFY(outside != kInvalidLayerId);
        QCOMPARE(doc.layer(outside)->data->size(), size_t(2));
        QVERIFY(std::abs(doc.layer(outside)->data->worldPoint(0).x - 0.0) < 1e-5);
        QVERIFY(std::abs(doc.layer(outside)->data->worldPoint(1).x - 4.0) < 1e-5);
        QCOMPARE(doc.layer(outside)->name, QString("Cloud 裁剪 2"));

        // Empty crop is rejected and does not change history.
        const int beforeEmpty = doc.undoStack()->count();
        Bounds emptyBox;
        emptyBox.valid = true;
        emptyBox.min = {100, 100, 100};
        emptyBox.max = {101, 101, 101};
        QCOMPARE(doc.cropLayer(id, emptyBox, true), LayerId(kInvalidLayerId));
        Bounds invalidBox;
        QCOMPARE(doc.cropLayer(id, invalidBox, true), LayerId(kInvalidLayerId));
        QCOMPARE(doc.undoStack()->count(), beforeEmpty);

        // Extract selected points, input stays visible.
        Document doc2;
        Layer e;
        e.name = "Set";
        e.data = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}});
        const LayerId eid = doc2.addLayer(e);
        QCOMPARE(doc2.extractSelected(eid), LayerId(kInvalidLayerId));
        doc2.setSelectionIndices(eid, {1, 3});
        const LayerId ext = doc2.extractSelected(eid);
        QVERIFY(ext != kInvalidLayerId);
        QCOMPARE(doc2.layer(ext)->kind, LayerKind::Derived);
        QCOMPARE(doc2.layer(ext)->name, QString("Set 选中"));
        QCOMPARE(doc2.layer(ext)->data->size(), size_t(2));
        QVERIFY(std::abs(doc2.layer(ext)->data->worldPoint(0).x - 1.0) < 1e-5);
        QVERIFY(std::abs(doc2.layer(ext)->data->worldPoint(1).x - 3.0) < 1e-5);
        QCOMPARE(doc2.layer(eid)->visible, true);
        QVERIFY(doc2.layer(ext)->selected.empty() || doc2.selectedCount(ext) == 0);
        QCOMPARE(doc2.activeLayerId(), ext);
        const LayerId ext2 = doc2.extractSelected(eid, "Custom");
        QCOMPARE(doc2.layer(ext2)->name, QString("Custom"));
    }

    void duplicateAndRemoveActive()
    {
        Document doc;
        Layer l;
        l.name = "Base";
        l.data = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});
        l.hidden = {1, 0, 0};
        l.color.mode = ColorMode::Single;
        l.color.singleColor = Color3u8{11, 22, 33};
        const LayerId id1 = doc.addLayer(l);
        doc.setSelectionIndices(id1, {0});
        Mat4d identity;
        doc.setPreviewTransform(id1, &identity);

        const LayerId dup = doc.duplicateLayer(id1);
        QVERIFY(dup != id1 && dup != kInvalidLayerId);
        QCOMPARE(doc.layer(dup)->name, QString("Base 副本"));
        QVERIFY(doc.layer(dup)->data.get() == doc.layer(id1)->data.get());
        QVERIFY(doc.layer(dup)->hidden == std::vector<quint8>({1, 0, 0}));
        QCOMPARE(doc.layer(dup)->color.singleColor.g, quint8(22));
        QVERIFY(!doc.layer(dup)->hasPreviewTransform);
        QVERIFY(doc.selectedCount(dup) == 0);
        // Selection and preview are runtime: only add + duplicate are on the undo stack.
        QCOMPARE(doc.undoStack()->count(), 2);
        QCOMPARE(doc.activeLayerId(), dup);
        QCOMPARE(doc.layerIds(), QList<LayerId>({id1, dup}));
        doc.undoStack()->undo();
        QVERIFY(doc.layer(dup) == nullptr);

        // Remove active layer selects the next layer in order, else previous, else invalid.
        Document d3;
        Layer a, b, c;
        a.name = "A";
        a.data = makeCloud({{0, 0, 0}});
        b.name = "B";
        b.data = makeCloud({{1, 0, 0}});
        c.name = "C";
        c.data = makeCloud({{2, 0, 0}});
        const LayerId ia = d3.addLayer(a);
        const LayerId ib = d3.addLayer(b);
        const LayerId ic = d3.addLayer(c);
        d3.setActiveLayer(ib);
        d3.removeLayer(ib);
        QCOMPARE(d3.activeLayerId(), ic);
        QCOMPARE(d3.layerIds(), QList<LayerId>({ia, ic}));
        d3.removeLayer(ic);
        QCOMPARE(d3.activeLayerId(), ia);
        d3.removeLayer(ia);
        QCOMPARE(d3.activeLayerId(), LayerId(kInvalidLayerId));
        QCOMPARE(d3.layerCount(), 0);
        d3.undoStack()->undo();
        QCOMPARE(d3.layerCount(), 1);
        QVERIFY(d3.layer(ia) != nullptr);
        QCOMPARE(d3.activeLayerId(), ia);
    }

    void previewTransformIsRuntime()
    {
        Document doc;
        DocObserver obs;
        obs.attach(&doc);
        Layer l;
        l.name = "P";
        l.data = makeCloud({{0, 0, 0}, {1, 0, 0}});
        const LayerId id = doc.addLayer(l);
        const int undoBefore = doc.undoStack()->count();

        Mat4d m;
        m(0, 3) = 5.0;
        doc.setPreviewTransform(id, &m);
        QVERIFY(doc.layer(id)->hasPreviewTransform);
        QCOMPARE(doc.layer(id)->previewTransform(0, 3), 5.0);
        QVERIFY(obs.lastFlags.testFlag(LayerChange::Transform));
        QCOMPARE(doc.undoStack()->count(), undoBefore);

        doc.setPreviewTransform(id, nullptr);
        QVERIFY(!doc.layer(id)->hasPreviewTransform);
        QCOMPARE(doc.undoStack()->count(), undoBefore);
    }

    void resultLayerCompositeUndo()
    {
        Document doc;
        Layer input;
        input.name = "Input";
        input.data = makeCloud({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});
        const LayerId inId = doc.addLayer(input);
        const int before = doc.undoStack()->count();

        Layer result;
        result.name = "Input";
        result.data = makeCloud({{5, 5, 5}});
        result.kind = LayerKind::Filtered;
        const LayerId resId = doc.addResultLayer(inId, result, true, true);
        QVERIFY(resId != kInvalidLayerId);
        QCOMPARE(doc.undoStack()->count(), before + 1);
        QCOMPARE(doc.layer(resId)->name, QString("Input 2"));
        QCOMPARE(doc.layer(resId)->kind, LayerKind::Filtered);
        QCOMPARE(doc.layer(inId)->visible, false);
        QCOMPARE(doc.activeLayerId(), resId);

        doc.undoStack()->undo();
        QVERIFY(doc.layer(resId) == nullptr);
        QCOMPARE(doc.layer(inId)->visible, true);
        QCOMPARE(doc.layerCount(), 1);
        QCOMPARE(doc.activeLayerId(), inId);

        doc.undoStack()->redo();
        QVERIFY(doc.layer(resId) != nullptr);
        QCOMPARE(doc.layer(inId)->visible, false);
        QCOMPARE(doc.activeLayerId(), resId);
    }
};

QTEST_GUILESS_MAIN(TestAcceptanceCore)
#include "test_acceptance_core.moc"
