#include "pcv/core/document.h"
#include "pcv/core/point_cloud.h"
#include "pcv/platform/logging.h"
#include "src/panels/inspectorpanel.h"
#include "src/panels/logpanel.h"
#include "src/panels/scenepanel.h"

#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QLineEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QSignalSpy>
#include <QSlider>
#include <QTabWidget>
#include <QTextEdit>
#include <QToolButton>
#include <QTreeWidget>
#include <QUndoStack>
#include <QtTest/QtTest>

using namespace pcv;
using namespace pcv::ui;

namespace {

void flushUi()
{
    QCoreApplication::processEvents();
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    QCoreApplication::processEvents();
}

PointCloudData::Ptr makeData(int count, bool withColors, bool withLabels)
{
    PointCloudBuilder builder;
    std::vector<Vec3d> points;
    points.reserve(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i) {
        points.push_back(Vec3d{static_cast<double>(i), static_cast<double>(i) * 2.0,
                               static_cast<double>(i) * 0.5});
    }
    builder.setWorldPoints(points);
    if (withColors) {
        std::vector<Color3u8> colors;
        for (int i = 0; i < count; ++i) {
            colors.push_back(Color3u8{static_cast<quint8>(20 * i), 100, static_cast<quint8>(255 - 20 * i)});
        }
        builder.setColors(colors);
    }
    builder.setScalar(QStringLiteral("intensity"),
                      std::vector<float>(static_cast<size_t>(count), 0.5f));
    if (withLabels) {
        std::vector<qint32> labels;
        for (int i = 0; i < count; ++i) {
            labels.push_back(i < count / 2 ? 1 : 2);
        }
        builder.setLabels(QStringLiteral("classification"), labels,
                          QMap<qint32, QString>{{1, QStringLiteral("地面")}, {2, QStringLiteral("植被")}});
    }
    QString error;
    PointCloudData::Ptr data = builder.build(&error);
    if (!data) {
        qWarning() << "PointCloudBuilder::build failed:" << error;
    }
    return data;
}

Layer makeLayer(const QString& name, const PointCloudData::Ptr& data)
{
    Layer layer;
    layer.name = name;
    layer.kind = LayerKind::Imported;
    layer.data = data;
    layer.color.mode = ColorMode::Scalar;
    layer.color.scalarField = QString::fromLatin1(kElevationField);
    if (data) {
        const QStringList fields = data->labelFields();
        if (!fields.isEmpty()) {
            layer.color.labelField = fields.first();
        }
    }
    return layer;
}

} // namespace

class PanelsTest : public QObject {
    Q_OBJECT
private slots:
    void scenePanelTracksDocument();
    void inspectorPropertiesWriteBack();
    void logPanelReceivesLoggerAndTaskState();
};

void PanelsTest::scenePanelTracksDocument()
{
    Document doc;
    ScenePanel panel;
    panel.resize(272, 520);
    panel.show();
    panel.setDocument(&doc);
    flushUi();

    // Empty state hint.
    QVERIFY(panel.findChild<QLabel*>(QStringLiteral("sceneEmptyLabel")) != nullptr);

    const PointCloudData::Ptr data = makeData(4, true, false);
    QVERIFY(data != nullptr);
    const LayerId id1 = doc.addLayer(makeLayer(QStringLiteral("扫描 A"), data), true);
    QVERIFY(id1 != kInvalidLayerId);
    flushUi();

    QLabel* summary = panel.findChild<QLabel*>(QStringLiteral("sceneSummaryLabel"));
    QVERIFY(summary != nullptr);
    QVERIFY(summary->text().contains(QStringLiteral("4")));
    QTRY_COMPARE(panel.findChildren<QToolButton*>(QStringLiteral("layerEyeButton")).size(), 1);

    // Eye toggle writes visibility to Document (undoable).
    QToolButton* eye = panel.findChild<QToolButton*>(QStringLiteral("layerEyeButton"));
    QVERIFY(eye != nullptr);
    eye->click();
    flushUi();
    QVERIFY(doc.layer(id1) != nullptr);
    QCOMPARE(doc.layer(id1)->visible, false);
    QVERIFY(doc.undoStack()->canUndo());
    doc.undoStack()->undo();
    flushUi();
    QCOMPARE(doc.layer(id1)->visible, true);

    // Rename through Document refreshes card name.
    doc.renameLayer(id1, QStringLiteral("扫描 A 改名"));
    flushUi();
    const auto names = panel.findChildren<QLabel*>(QStringLiteral("layerNameLabel"));
    QVERIFY(!names.isEmpty());
    QVERIFY(names.first()->text().contains(QStringLiteral("扫描 A 改名")));

    // Adding/activating a second layer updates cards and summary.
    const LayerId id2 = doc.addLayer(makeLayer(QStringLiteral("扫描 B"), data), false);
    QVERIFY(id2 != kInvalidLayerId);
    doc.setActiveLayer(id2);
    flushUi();
    QCOMPARE(panel.findChildren<QWidget*>(QStringLiteral("layerCard")).size(), 2);
    QCOMPARE(doc.activeLayerId(), id2);
    bool foundActive = false;
    for (QWidget* card : panel.findChildren<QWidget*>(QStringLiteral("layerCard"))) {
        if (card->property("active").toBool()) {
            foundActive = true;
        }
    }
    QVERIFY(foundActive);
    summary = panel.findChild<QLabel*>(QStringLiteral("sceneSummaryLabel"));
    QVERIFY(summary != nullptr);
    QVERIFY(summary->text().contains(QStringLiteral("8")));

    // Removing a layer removes its card.
    doc.removeLayer(id2);
    flushUi();
    QTRY_COMPARE(panel.findChildren<QWidget*>(QStringLiteral("layerCard")).size(), 1);
    QCOMPARE(doc.activeLayerId(), id1);
}

void PanelsTest::inspectorPropertiesWriteBack()
{
    Document doc;
    const PointCloudData::Ptr data = makeData(4, true, true);
    QVERIFY(data != nullptr);
    const LayerId id = doc.addLayer(makeLayer(QStringLiteral("原始图层"), data), true);
    QVERIFY(id != kInvalidLayerId);

    InspectorPanel panel;
    panel.resize(360, 720);
    panel.show();
    panel.setDocument(&doc);
    flushUi();

    auto* nameEdit = panel.findChild<QLineEdit*>(QStringLiteral("nameEdit"));
    QVERIFY(nameEdit != nullptr);
    QCOMPARE(nameEdit->text(), QStringLiteral("原始图层"));
    auto* countLabel = panel.findChild<QLabel*>(QStringLiteral("statsCountLabel"));
    QVERIFY(countLabel != nullptr);
    QVERIFY(countLabel->text().contains(QStringLiteral("4")));

    // Rename.
    nameEdit->setText(QStringLiteral("重命名图层"));
    QMetaObject::invokeMethod(nameEdit, "editingFinished");
    flushUi();
    QCOMPARE(doc.layer(id)->name, QStringLiteral("重命名图层"));

    // Visibility / point size / opacity.
    auto* visibleCheck = panel.findChild<QCheckBox*>(QStringLiteral("visibleCheck"));
    QVERIFY(visibleCheck != nullptr);
    visibleCheck->setChecked(false);
    flushUi();
    QCOMPARE(doc.layer(id)->visible, false);
    visibleCheck = panel.findChild<QCheckBox*>(QStringLiteral("visibleCheck"));
    QVERIFY(visibleCheck != nullptr);
    visibleCheck->setChecked(true);
    flushUi();

    auto* pointSpin = panel.findChild<QDoubleSpinBox*>(QStringLiteral("pointSizeSpin"));
    QVERIFY(pointSpin != nullptr);
    pointSpin->setValue(6.0);
    flushUi();
    QVERIFY(qFuzzyCompare(doc.layer(id)->pointSize, 6.0f));
    auto* opacitySlider = panel.findChild<QSlider*>(QStringLiteral("opacitySlider"));
    QVERIFY(opacitySlider != nullptr);
    opacitySlider->setValue(50);
    flushUi();
    QVERIFY(qAbs(doc.layer(id)->opacity - 0.5f) < 0.02f);

    // Colour mode: Single.
    auto* modeCombo = panel.findChild<QComboBox*>(QStringLiteral("colorModeCombo"));
    QVERIFY(modeCombo != nullptr);
    modeCombo->setCurrentIndex(modeCombo->findData(static_cast<int>(ColorMode::Single)));
    flushUi();
    QCOMPARE(doc.layer(id)->color.mode, ColorMode::Single);

    // Colour mode: Scalar with field / colormap / manual range.
    modeCombo = panel.findChild<QComboBox*>(QStringLiteral("colorModeCombo"));
    QVERIFY(modeCombo != nullptr);
    modeCombo->setCurrentIndex(modeCombo->findData(static_cast<int>(ColorMode::Scalar)));
    flushUi();
    QCOMPARE(doc.layer(id)->color.mode, ColorMode::Scalar);
    auto* scalarFieldCombo = panel.findChild<QComboBox*>(QStringLiteral("scalarFieldCombo"));
    QVERIFY(scalarFieldCombo != nullptr);
    const int intensityIdx = scalarFieldCombo->findData(QStringLiteral("intensity"));
    QVERIFY(intensityIdx >= 0);
    scalarFieldCombo->setCurrentIndex(intensityIdx);
    flushUi();
    QCOMPARE(doc.layer(id)->color.scalarField, QStringLiteral("intensity"));
    auto* colormapCombo = panel.findChild<QComboBox*>(QStringLiteral("colormapCombo"));
    QVERIFY(colormapCombo != nullptr);
    colormapCombo->setCurrentIndex(colormapCombo->findData(static_cast<int>(Colormap::Turbo)));
    flushUi();
    QCOMPARE(doc.layer(id)->color.colormap, Colormap::Turbo);
    auto* autoRangeCheck = panel.findChild<QCheckBox*>(QStringLiteral("autoRangeCheck"));
    QVERIFY(autoRangeCheck != nullptr);
    autoRangeCheck->setChecked(false);
    flushUi();
    QCOMPARE(doc.layer(id)->color.autoRange, false);
    auto* minSpin = panel.findChild<QDoubleSpinBox*>(QStringLiteral("rangeMinSpin"));
    auto* maxSpin = panel.findChild<QDoubleSpinBox*>(QStringLiteral("rangeMaxSpin"));
    QVERIFY(minSpin != nullptr && maxSpin != nullptr);
    QVERIFY(minSpin->isEnabled());
    QVERIFY(maxSpin->isEnabled());
    minSpin->setValue(0.0);
    maxSpin->setValue(2.0);
    flushUi();
    QVERIFY(qFuzzyCompare(doc.layer(id)->color.rangeMin, 0.0f));
    QVERIFY(qFuzzyCompare(doc.layer(id)->color.rangeMax, 2.0f));

    // Colour mode: Label with instance tree and visibility toggles.
    modeCombo = panel.findChild<QComboBox*>(QStringLiteral("colorModeCombo"));
    QVERIFY(modeCombo != nullptr);
    modeCombo->setCurrentIndex(modeCombo->findData(static_cast<int>(ColorMode::Label)));
    flushUi();
    QCOMPARE(doc.layer(id)->color.mode, ColorMode::Label);
    QCOMPARE(doc.layer(id)->color.labelField, QStringLiteral("classification"));
    auto* labelTree = panel.findChild<QTreeWidget*>(QStringLiteral("labelTree"));
    QVERIFY(labelTree != nullptr);
    QCOMPARE(labelTree->topLevelItemCount(), 2);
    auto* labelTotal = panel.findChild<QLabel*>(QStringLiteral("labelTotalLabel"));
    QVERIFY(labelTotal != nullptr);
    QVERIFY(labelTotal->text().contains(QStringLiteral("2")));

    const auto labelEyes = panel.findChildren<QToolButton*>(QStringLiteral("labelEyeButton"));
    QCOMPARE(labelEyes.size(), 2);
    labelEyes.first()->click();
    flushUi();
    QVERIFY(doc.layer(id)->hiddenLabels.size() == 1);
    QCOMPARE(doc.layer(id)->color.mode, ColorMode::Label);

    // Clicking a tree row selects the points of that instance.
    labelTree = panel.findChild<QTreeWidget*>(QStringLiteral("labelTree"));
    QVERIFY(labelTree != nullptr);
    QTreeWidgetItem* firstItem = labelTree->topLevelItem(0);
    QVERIFY(firstItem != nullptr);
    const QRect itemRect = labelTree->visualItemRect(firstItem);
    if (itemRect.isValid() && labelTree->isVisible()) {
        QTest::mouseClick(labelTree->viewport(), Qt::LeftButton, Qt::NoModifier, itemRect.center());
        flushUi();
        QCOMPARE(doc.selectedCount(id), static_cast<size_t>(2));
    }
}

void PanelsTest::logPanelReceivesLoggerAndTaskState()
{
    LogPanel panel;
    panel.resize(700, 180);
    panel.show();
    flushUi();

    const QString infoMsg = QStringLiteral("单元测试信息消息_%1").arg(QDateTime::currentMSecsSinceEpoch());
    const QString warnMsg = QStringLiteral("单元测试警告消息_%1").arg(QDateTime::currentMSecsSinceEpoch());
    const QString errMsg = QStringLiteral("单元测试错误消息_%1").arg(QDateTime::currentMSecsSinceEpoch());
    pcv::platform::logDebug(QStringLiteral("测试"), QStringLiteral("debug") + infoMsg);
    pcv::platform::logInfo(QStringLiteral("测试"), infoMsg);
    pcv::platform::logWarning(QStringLiteral("测试"), warnMsg);
    pcv::platform::logError(QStringLiteral("测试"), errMsg);
    flushUi();

    auto* textEdit = panel.findChild<QTextEdit*>(QStringLiteral("logText"));
    QVERIFY(textEdit != nullptr);
    const QString plain = textEdit->toPlainText();
    QVERIFY(plain.contains(infoMsg));
    QVERIFY(plain.contains(warnMsg));
    QVERIFY(plain.contains(errMsg));
    QVERIFY(plain.contains(QStringLiteral("测试")));

    panel.appendTaskLog(QStringLiteral("任务日志 appended"));
    QVERIFY(textEdit->toPlainText().contains(QStringLiteral("任务日志 appended")));

    // Clear only clears displayed text.
    auto* clearButton = panel.findChild<QToolButton*>(QStringLiteral("logClearButton"));
    QVERIFY(clearButton != nullptr);
    clearButton->click();
    flushUi();
    QVERIFY(textEdit->toPlainText().trimmed().isEmpty());

    // Task state row.
    auto* taskLabel = panel.findChild<QLabel*>(QStringLiteral("taskLabel"));
    auto* taskProgress = panel.findChild<QProgressBar*>(QStringLiteral("taskProgress"));
    auto* taskCancel = panel.findChild<QToolButton*>(QStringLiteral("taskCancelButton"));
    QVERIFY(taskLabel && taskProgress && taskCancel);
    panel.setTaskState(true, QStringLiteral("测试任务"), 0.5f, QStringLiteral("处理中"));
    flushUi();
    QVERIFY(taskLabel->text().contains(QStringLiteral("测试任务")));
    QVERIFY(taskLabel->text().contains(QStringLiteral("处理中")));
    QCOMPARE(taskProgress->value(), 50);
    QVERIFY(taskProgress->isVisible());
    QVERIFY(taskCancel->isVisible());
    QVERIFY(taskCancel->isEnabled());

    QSignalSpy cancelSpy(&panel, &LogPanel::cancelTaskRequested);
    taskCancel->click();
    QCOMPARE(cancelSpy.count(), 1);
    QVERIFY(!taskCancel->isEnabled());
    // Further task state updates keep the cancel button disabled while cancel is pending.
    panel.setTaskState(true, QStringLiteral("测试任务"), 0.7f, QStringLiteral("处理中"));
    QVERIFY(!taskCancel->isEnabled());

    panel.setTaskState(false, QString(), 0.0f, QString());
    flushUi();
    QVERIFY(!taskProgress->isVisible());
    QVERIFY(!taskCancel->isVisible());
    QVERIFY(taskLabel->text().contains(QStringLiteral("空闲")));

    QSignalSpy collapseSpy(&panel, &LogPanel::collapseRequested);
    auto* collapseButton = panel.findChild<QToolButton*>(QStringLiteral("logCollapseButton"));
    QVERIFY(collapseButton != nullptr);
    collapseButton->click();
    QCOMPARE(collapseSpy.count(), 1);
}

QTEST_MAIN(PanelsTest)
#include "test_panels.moc"
