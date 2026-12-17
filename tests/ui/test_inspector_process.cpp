#include "pcv/algorithms/algorithm.h"
#include "pcv/algorithms/registry.h"
#include "pcv/algorithms/runner.h"
#include "pcv/core/document.h"
#include "pcv/core/point_cloud.h"
#include "src/panels/inspectorpanel.h"

#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QtTest/QtTest>

using namespace pcv;
using namespace pcv::ui;

namespace {

const char* kFilterId = "test.ui_fake_filter";
const char* kRegId = "test.ui_fake_reg";

void flushUi()
{
    QCoreApplication::processEvents();
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    QCoreApplication::processEvents();
}

PointCloudData::Ptr makeData(int count, double offset)
{
    PointCloudBuilder builder;
    std::vector<Vec3d> points;
    for (int i = 0; i < count; ++i) {
        points.push_back(Vec3d{static_cast<double>(i) + offset, static_cast<double>(i) * 0.5,
                               static_cast<double>(i) * 0.25});
    }
    builder.setWorldPoints(points);
    QString error;
    return builder.build(&error);
}

algo::AlgorithmResult fakeFilterFactory(const algo::AlgorithmRequest& request,
                                        const PointCloudData::Ptr& input,
                                        const PointCloudData::Ptr& target,
                                        const ProgressCallback& progress,
                                        const CancelCallback& cancel)
{
    Q_UNUSED(target);
    if (cancel && cancel()) {
        return algo::AlgorithmResult::canceledResult();
    }
    if (progress) {
        progress(0.4f, QStringLiteral("计算中"));
    }
    algo::AlgorithmResult result;
    result.success = true;
    result.output.data = input;
    result.output.suggestedName = QStringLiteral("假滤波结果");
    result.output.kind = LayerKind::Filtered;
    result.output.summary =
        QStringLiteral("threshold=%1;k=%2;flag=%3;mode=%4")
            .arg(QString::number(request.params.value(QStringLiteral("threshold")).toDouble()),
                 QString::number(request.params.value(QStringLiteral("k")).toInt()),
                 request.params.value(QStringLiteral("flag")).toBool() ? QStringLiteral("true")
                                                                      : QStringLiteral("false"),
                 QString::number(request.params.value(QStringLiteral("mode")).toInt()));
    result.output.metrics.insert(QStringLiteral("fitness"), QStringLiteral("0.9"));
    result.output.metrics.insert(QStringLiteral("pointCount"), QString::number(input->size()));
    result.output.warnings << QStringLiteral("这是测试警告");
    if (progress) {
        progress(1.0f, QStringLiteral("完成"));
    }
    return result;
}

algo::AlgorithmResult fakeRegistrationFactory(const algo::AlgorithmRequest& request,
                                              const PointCloudData::Ptr& input,
                                              const PointCloudData::Ptr& target,
                                              const ProgressCallback& progress,
                                              const CancelCallback& cancel)
{
    Q_UNUSED(target);
    if (cancel && cancel()) {
        return algo::AlgorithmResult::canceledResult();
    }
    if (progress) {
        progress(0.5f, QStringLiteral("配准中"));
    }
    Mat4d transform;
    transform(0, 3) = 3.0;
    transform(1, 3) = 4.0;
    algo::AlgorithmResult result;
    result.success = true;
    result.output.data = input;
    result.output.suggestedName = QStringLiteral("配准测试结果");
    result.output.kind = LayerKind::Registered;
    result.output.hasTransform = true;
    result.output.transform = transform;
    result.output.summary =
        QStringLiteral("hasInitial=%1;requestTx=%2")
            .arg(request.hasInitialTransform ? QStringLiteral("true") : QStringLiteral("false"),
                 QString::number(request.initialTransform(0, 3)));
    result.output.metrics.insert(QStringLiteral("fitness"), QStringLiteral("0.95"));
    result.output.metrics.insert(QStringLiteral("rmse"), QStringLiteral("0.012"));
    result.output.warnings << QStringLiteral("配准测试警告");
    if (progress) {
        progress(1.0f, QStringLiteral("完成"));
    }
    return result;
}

void registerTestAlgorithms()
{
    auto& registry = algo::AlgorithmRegistry::instance();

    algo::AlgorithmSpec filterSpec;
    filterSpec.id = QString::fromLatin1(kFilterId);
    filterSpec.name = QStringLiteral("测试滤波");
    filterSpec.category = QStringLiteral("filter");
    filterSpec.description = QStringLiteral("用于界面测试的假滤波算法");
    filterSpec.requiresTargetLayer = false;
    filterSpec.supportsPreviewTransform = false;
    {
        algo::ParamSpec p;
        p.id = QStringLiteral("threshold");
        p.label = QStringLiteral("阈值");
        p.type = algo::ParamType::Double;
        p.defaultValue = 1.5;
        p.minimum = 0.0;
        p.maximum = 10.0;
        p.step = 0.1;
        p.unit = QStringLiteral("m");
        p.tooltip = QStringLiteral("阈值提示");
        filterSpec.params.append(p);
    }
    {
        algo::ParamSpec p;
        p.id = QStringLiteral("k");
        p.label = QStringLiteral("邻域点数");
        p.type = algo::ParamType::Int;
        p.defaultValue = 5;
        p.minimum = 1;
        p.maximum = 100;
        p.step = 1;
        p.tooltip = QStringLiteral("邻域点数提示");
        filterSpec.params.append(p);
    }
    {
        algo::ParamSpec p;
        p.id = QStringLiteral("flag");
        p.label = QStringLiteral("启用选项");
        p.type = algo::ParamType::Bool;
        p.defaultValue = true;
        p.tooltip = QStringLiteral("布尔提示");
        filterSpec.params.append(p);
    }
    {
        algo::ParamSpec p;
        p.id = QStringLiteral("mode");
        p.label = QStringLiteral("模式");
        p.type = algo::ParamType::Enum;
        p.defaultValue = 1;
        p.enumLabels = {QStringLiteral("甲"), QStringLiteral("乙"), QStringLiteral("丙")};
        p.tooltip = QStringLiteral("枚举提示");
        filterSpec.params.append(p);
    }
    registry.registerAlgorithm(filterSpec, fakeFilterFactory);

    algo::AlgorithmSpec regSpec;
    regSpec.id = QString::fromLatin1(kRegId);
    regSpec.name = QStringLiteral("测试配准");
    regSpec.category = QStringLiteral("registration");
    regSpec.description = QStringLiteral("用于界面测试的假配准算法");
    regSpec.requiresTargetLayer = true;
    regSpec.supportsPreviewTransform = true;
    registry.registerAlgorithm(regSpec, fakeRegistrationFactory);
}

} // namespace

class InspectorProcessTest : public QObject {
    Q_OBJECT
private slots:
    void initTestCase();
    void filterAlgorithmFormAndResult();
    void registrationPreviewApplyAndInitialTransform();
};

void InspectorProcessTest::initTestCase()
{
    registerTestAlgorithms();
}

void InspectorProcessTest::filterAlgorithmFormAndResult()
{
    Document doc;
    const PointCloudData::Ptr data = makeData(6, 0.0);
    QVERIFY(data != nullptr);
    Layer layer;
    layer.name = QStringLiteral("输入点云");
    layer.kind = LayerKind::Imported;
    layer.data = data;
    const LayerId inputId = doc.addLayer(layer, true);
    QVERIFY(inputId != kInvalidLayerId);

    InspectorPanel panel;
    panel.resize(380, 760);
    panel.show();
    panel.setDocument(&doc);
    algo::AlgorithmRunner runner;
    panel.setRunner(&runner);
    flushUi();

    panel.selectAlgorithm(QString::fromLatin1(kFilterId));
    flushUi();
    QCOMPARE(panel.selectedAlgorithm(), QString::fromLatin1(kFilterId));

    auto* thresholdSpin = panel.findChild<QDoubleSpinBox*>(QStringLiteral("paramDouble_threshold"));
    auto* kSpin = panel.findChild<QSpinBox*>(QStringLiteral("paramInt_k"));
    auto* flagCheck = panel.findChild<QCheckBox*>(QStringLiteral("paramBool_flag"));
    auto* modeCombo = panel.findChild<QComboBox*>(QStringLiteral("paramEnum_mode"));
    QVERIFY(thresholdSpin != nullptr);
    QVERIFY(kSpin != nullptr);
    QVERIFY(flagCheck != nullptr);
    QVERIFY(modeCombo != nullptr);
    QCOMPARE(modeCombo->count(), 3);
    QCOMPARE(modeCombo->currentIndex(), 1);
    QVERIFY(thresholdSpin->toolTip().contains(QStringLiteral("阈值提示")));

    thresholdSpin->setValue(2.5);
    kSpin->setValue(7);
    flagCheck->setChecked(false);
    modeCombo->setCurrentIndex(2);
    flushUi();

    auto* runButton = panel.findChild<QPushButton*>(QStringLiteral("runButton"));
    QVERIFY(runButton != nullptr);
    QVERIFY(runButton->isEnabled());
    runButton->click();

    QTRY_VERIFY_WITH_TIMEOUT(doc.layerCount() == 2, 10000);
    flushUi();
    QCOMPARE(doc.layerCount(), 2);
    QVERIFY(!doc.layer(inputId)->visible);
    const LayerId resultId = doc.activeLayerId();
    QVERIFY(resultId != inputId);
    QVERIFY(doc.layer(resultId) != nullptr);
    QCOMPARE(doc.layer(resultId)->name, QStringLiteral("假滤波结果"));
    QCOMPARE(doc.layer(resultId)->kind, LayerKind::Filtered);

    auto* summary = panel.findChild<QLabel*>(QStringLiteral("resultSummaryLabel"));
    QVERIFY(summary != nullptr);
    QVERIFY(summary->text().contains(QStringLiteral("threshold=2.5")));
    QVERIFY(summary->text().contains(QStringLiteral("k=7")));
    QVERIFY(summary->text().contains(QStringLiteral("flag=false")));
    QVERIFY(summary->text().contains(QStringLiteral("mode=2")));
    auto* fitness = panel.findChild<QLabel*>(QStringLiteral("metric_fitness"));
    QVERIFY(fitness != nullptr);
    QVERIFY(fitness->text().contains(QStringLiteral("0.9")));

    runner.waitForIdle();
}

void InspectorProcessTest::registrationPreviewApplyAndInitialTransform()
{
    Document doc;
    const PointCloudData::Ptr sourceData = makeData(5, 0.0);
    const PointCloudData::Ptr targetData = makeData(5, 10.0);
    QVERIFY(sourceData != nullptr && targetData != nullptr);

    Layer sourceLayer;
    sourceLayer.name = QStringLiteral("源点云");
    sourceLayer.kind = LayerKind::Imported;
    sourceLayer.data = sourceData;
    const LayerId sourceId = doc.addLayer(sourceLayer, true);
    Layer targetLayer;
    targetLayer.name = QStringLiteral("目标点云");
    targetLayer.kind = LayerKind::Imported;
    targetLayer.data = targetData;
    const LayerId targetId = doc.addLayer(targetLayer, false);
    QVERIFY(sourceId != kInvalidLayerId && targetId != kInvalidLayerId);
    doc.setActiveLayer(sourceId);

    InspectorPanel panel;
    panel.resize(380, 760);
    panel.show();
    panel.setDocument(&doc);
    algo::AlgorithmRunner runner;
    panel.setRunner(&runner);
    flushUi();

    panel.selectAlgorithm(QString::fromLatin1(kRegId));
    flushUi();

    auto* targetCombo = panel.findChild<QComboBox*>(QStringLiteral("targetLayerCombo"));
    QVERIFY(targetCombo != nullptr);
    const int targetIdx = targetCombo->findData(static_cast<qulonglong>(targetId));
    QVERIFY(targetIdx >= 0);
    targetCombo->setCurrentIndex(targetIdx);
    flushUi();

    auto* initCheck = panel.findChild<QCheckBox*>(QStringLiteral("initialTransformCheck"));
    QVERIFY(initCheck != nullptr);
    QVERIFY(!initCheck->isEnabled());
    auto* runButton = panel.findChild<QPushButton*>(QStringLiteral("runButton"));
    QVERIFY(runButton != nullptr && runButton->isEnabled());
    runButton->click();

    QTRY_VERIFY_WITH_TIMEOUT(panel.findChild<QPushButton*>(QStringLiteral("applyRegistrationButton")) != nullptr,
                             10000);
    flushUi();
    // Registration results are not committed automatically.
    QCOMPARE(doc.layerCount(), 2);
    QVERIFY(!doc.layer(sourceId)->hasPreviewTransform);
    auto* matrixLabel = panel.findChild<QLabel*>(QStringLiteral("resultMatrix"));
    QVERIFY(matrixLabel != nullptr);
    QVERIFY(matrixLabel->text().contains(QStringLiteral("3.000000")));
    QVERIFY(matrixLabel->text().contains(QStringLiteral("4.000000")));

    // Preview toggle sets and clears the non-destructive layer transform.
    auto* previewCheck = panel.findChild<QCheckBox*>(QStringLiteral("previewTransformCheck"));
    QVERIFY(previewCheck != nullptr);
    previewCheck->setChecked(true);
    flushUi();
    QVERIFY(doc.layer(sourceId)->hasPreviewTransform);
    QVERIFY(qFuzzyCompare(doc.layer(sourceId)->previewTransform(0, 3), 3.0));
    QVERIFY(qFuzzyCompare(doc.layer(sourceId)->previewTransform(1, 3), 4.0));
    previewCheck = panel.findChild<QCheckBox*>(QStringLiteral("previewTransformCheck"));
    QVERIFY(previewCheck != nullptr);
    previewCheck->setChecked(false);
    flushUi();
    QVERIFY(!doc.layer(sourceId)->hasPreviewTransform);

    // Apply commits the result as a new layer, hides the source and clears preview.
    previewCheck = panel.findChild<QCheckBox*>(QStringLiteral("previewTransformCheck"));
    QVERIFY(previewCheck != nullptr);
    previewCheck->setChecked(true);
    flushUi();
    auto* applyButton = panel.findChild<QPushButton*>(QStringLiteral("applyRegistrationButton"));
    QVERIFY(applyButton != nullptr && applyButton->isEnabled());
    applyButton->click();
    flushUi();
    QCOMPARE(doc.layerCount(), 3);
    QVERIFY(!doc.layer(sourceId)->hasPreviewTransform);
    QVERIFY(!doc.layer(sourceId)->visible);
    const LayerId newId = doc.activeLayerId();
    QVERIFY(newId != sourceId && newId != targetId);
    QVERIFY(doc.layer(newId) != nullptr);
    QVERIFY(doc.layer(newId)->name.contains(QStringLiteral("已配准"))
            || doc.layer(newId)->name.contains(QStringLiteral("配准测试结果")));
    QVERIFY(doc.layer(targetId)->visible);

    // Reactivating the source enables initial transform reuse (coarse-to-fine).
    doc.setActiveLayer(sourceId);
    flushUi();
    panel.selectAlgorithm(QString::fromLatin1(kRegId));
    flushUi();
    targetCombo = panel.findChild<QComboBox*>(QStringLiteral("targetLayerCombo"));
    QVERIFY(targetCombo != nullptr);
    const int targetIdx2 = targetCombo->findData(static_cast<qulonglong>(targetId));
    if (targetIdx2 >= 0) {
        targetCombo->setCurrentIndex(targetIdx2);
    }
    flushUi();
    initCheck = panel.findChild<QCheckBox*>(QStringLiteral("initialTransformCheck"));
    QVERIFY(initCheck != nullptr);
    QVERIFY(initCheck->isEnabled());
    initCheck->setChecked(true);
    flushUi();
    runButton = panel.findChild<QPushButton*>(QStringLiteral("runButton"));
    QVERIFY(runButton != nullptr && runButton->isEnabled());
    runButton->click();
    QTRY_VERIFY_WITH_TIMEOUT(
        panel.findChild<QLabel*>(QStringLiteral("resultSummaryLabel")) != nullptr
            && panel.findChild<QLabel*>(QStringLiteral("resultSummaryLabel"))->text().contains(
                QStringLiteral("hasInitial=true")),
        10000);
    flushUi();
    auto* summary = panel.findChild<QLabel*>(QStringLiteral("resultSummaryLabel"));
    QVERIFY(summary != nullptr);
    QVERIFY(summary->text().contains(QStringLiteral("requestTx=3")));

    // Cancel discards the pending registration and clears the preview.
    previewCheck = panel.findChild<QCheckBox*>(QStringLiteral("previewTransformCheck"));
    QVERIFY(previewCheck != nullptr);
    previewCheck->setChecked(true);
    flushUi();
    QVERIFY(doc.layer(sourceId)->hasPreviewTransform);
    auto* cancelButton = panel.findChild<QPushButton*>(QStringLiteral("cancelRegistrationButton"));
    QVERIFY(cancelButton != nullptr);
    cancelButton->click();
    flushUi();
    QVERIFY(!doc.layer(sourceId)->hasPreviewTransform);
    QCOMPARE(doc.layerCount(), 3);
    QTRY_VERIFY(panel.findChild<QPushButton*>(QStringLiteral("cancelRegistrationButton")) == nullptr);

    runner.waitForIdle();
}

QTEST_MAIN(InspectorProcessTest)
#include "test_inspector_process.moc"
