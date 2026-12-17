#include "algo_test_utils.h"

#include "pcv/algorithms/runner.h"
#include "pcv/core/document.h"
#include "pcv/core/layer.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QSignalSpy>
#include <QThread>

#include <atomic>

using namespace pcv;
using namespace pcv::algo;
using namespace testutil;

namespace {

LayerId addCloudLayer(Document& doc, const PointCloudData::Ptr& cloud, const QString& name)
{
    Layer layer;
    layer.name = name;
    layer.kind = LayerKind::Imported;
    layer.data = cloud;
    return doc.addLayer(layer);
}

} // namespace

class TestRunner : public QObject {
    Q_OBJECT

private slots:
    void initTestCase()
    {
        registerBuiltinAlgorithms(AlgorithmRegistry::instance());

        // Cooperative blocking algorithm used to observe cancellation deterministically.
        AlgorithmSpec spec;
        spec.id = QStringLiteral("test.wait_cancel");
        spec.name = QStringLiteral("等待取消");
        spec.category = QStringLiteral("test");
        spec.description = QStringLiteral("测试用阻塞算法");
        AlgorithmRegistry::instance().registerAlgorithm(
            spec, [](const AlgorithmRequest&, const PointCloudData::Ptr&, const PointCloudData::Ptr&,
                     const ProgressCallback& progress, const CancelCallback& cancel) {
                progress(0.0f, QStringLiteral("准备数据"));
                for (int i = 0; i < 5000; ++i) {
                    if (cancel())
                        return AlgorithmResult::canceledResult();
                    QThread::msleep(1);
                }
                AlgorithmOutput output;
                output.data = buildCloud({{0, 0, 0}});
                return AlgorithmResult::ok(output);
            });
    }

    void invalidRequestsRejected()
    {
        AlgorithmRunner runner;
        Document doc;
        const LayerId layerId = addCloudLayer(doc, buildCloud(planeGrid(3, 3, 0.1)), "grid");

        AlgorithmRequest request;
        request.inputLayer = layerId;
        request.params = makeParams({{"leafSize", 0.1}});

        QSignalSpy startedSpy(&runner, &AlgorithmRunner::taskStarted);
        QSignalSpy finishedSpy(&runner, &AlgorithmRunner::taskFinished);
        QSignalSpy failedSpy(&runner, &AlgorithmRunner::taskFailed);

        QCOMPARE(runner.enqueue(nullptr, "filter.voxel_grid", request), quint64(0));
        QVERIFY(!runner.lastError().isEmpty());

        QCOMPARE(runner.enqueue(&doc, "no.such.algorithm", request), quint64(0));
        QVERIFY(!runner.lastError().isEmpty());

        QCOMPARE(runner.enqueue(&doc, QString(), request), quint64(0));
        QVERIFY(!runner.lastError().isEmpty());

        AlgorithmRequest missingLayer = request;
        missingLayer.inputLayer = 9999;
        QCOMPARE(runner.enqueue(&doc, "filter.voxel_grid", missingLayer), quint64(0));
        QVERIFY(!runner.lastError().isEmpty());

        AlgorithmRequest badParams = request;
        badParams.params = makeParams({{"leafSize", -1.0}});
        QCOMPARE(runner.enqueue(&doc, "filter.voxel_grid", badParams), quint64(0));
        QVERIFY(!runner.lastError().isEmpty());

        const LayerId emptyLayer = addCloudLayer(doc, buildCloud({}), "empty");
        AlgorithmRequest emptyRequest;
        emptyRequest.inputLayer = emptyLayer;
        emptyRequest.params = makeParams({{"leafSize", 0.1}});
        QCOMPARE(runner.enqueue(&doc, "filter.voxel_grid", emptyRequest), quint64(0));
        QVERIFY(!runner.lastError().isEmpty());

        QCOMPARE(startedSpy.count(), 0);
        QCOMPARE(finishedSpy.count(), 0);
        QCOMPARE(failedSpy.count(), 0);
        QVERIFY(!runner.isBusy());
        QCOMPARE(runner.pendingCount(), 0);
    }

    void executesTaskAndSignalsOnGuiThread()
    {
        AlgorithmRunner runner;
        Document doc;
        const PointCloudData::Ptr cloud = buildCloud(planeGrid(10, 10, 0.1));
        const LayerId layerId = addCloudLayer(doc, cloud, "grid");

        QSignalSpy startedSpy(&runner, &AlgorithmRunner::taskStarted);
        QSignalSpy progressSpy(&runner, &AlgorithmRunner::progress);
        QSignalSpy finishedSpy(&runner, &AlgorithmRunner::taskFinished);
        QSignalSpy failedSpy(&runner, &AlgorithmRunner::taskFailed);
        QSignalSpy canceledSpy(&runner, &AlgorithmRunner::taskCanceled);
        QSignalSpy busySpy(&runner, &AlgorithmRunner::busyChanged);

        QList<QString> eventOrder;
        bool allOnGuiThread = true;
        QObject::connect(&runner, &AlgorithmRunner::progress, this,
                         [&](quint64, float fraction, const QString& stage) {
                             eventOrder.append(QStringLiteral("progress"));
                             allOnGuiThread = allOnGuiThread
                                              && QThread::currentThread() == qApp->thread();
                             QVERIFY(fraction >= 0.0f && fraction <= 1.0f);
                             QVERIFY(!stage.isEmpty());
                         });
        QObject::connect(&runner, &AlgorithmRunner::taskFinished, this,
                         [&](quint64, const QString&, const AlgorithmRequest&,
                             const AlgorithmOutput& output) {
                             eventOrder.append(QStringLiteral("finished"));
                             allOnGuiThread = allOnGuiThread
                                              && QThread::currentThread() == qApp->thread();
                             QVERIFY(output.data != nullptr);
                         });

        AlgorithmRequest request;
        request.inputLayer = layerId;
        request.params = makeParams({{"leafSize", 0.15}});

        const quint64 taskId = runner.enqueue(&doc, "filter.voxel_grid", request);
        QVERIFY(taskId > 0);
        // taskStarted and busyChanged(true) are emitted synchronously.
        QCOMPARE(startedSpy.count(), 1);
        QCOMPARE(startedSpy.at(0).at(0).toULongLong(), taskId);
        QCOMPARE(startedSpy.at(0).at(1).toString(), QStringLiteral("filter.voxel_grid"));
        QCOMPARE(busySpy.count(), 1);
        QCOMPARE(busySpy.at(0).at(0).toBool(), true);
        QVERIFY(runner.isBusy());
        QCOMPARE(runner.currentTaskId(), taskId);
        QCOMPARE(runner.pendingCount(), 1);
        QVERIFY(runner.lastError().isEmpty());

        QTRY_VERIFY_WITH_TIMEOUT(finishedSpy.count() == 1, 5000);
        QTRY_VERIFY_WITH_TIMEOUT(!runner.isBusy(), 5000);

        QCOMPARE(failedSpy.count(), 0);
        QCOMPARE(canceledSpy.count(), 0);
        QCOMPARE(finishedSpy.at(0).at(0).toULongLong(), taskId);
        QCOMPARE(finishedSpy.at(0).at(1).toString(), QStringLiteral("filter.voxel_grid"));
        const AlgorithmOutput output =
            qvariant_cast<AlgorithmOutput>(finishedSpy.at(0).at(3));
        QVERIFY(output.data != nullptr);
        QVERIFY(output.data->size() > 0);
        QVERIFY(output.data->size() < cloud->size());
        QCOMPARE(output.kind, LayerKind::Filtered);
        QCOMPARE(output.suggestedName, QStringLiteral("体素降采样"));

        QVERIFY(progressSpy.count() >= 1);
        QVERIFY(!eventOrder.isEmpty());
        QCOMPARE(eventOrder.back(), QStringLiteral("finished"));
        for (const QString& e : eventOrder) {
            Q_UNUSED(e);
        }
        // last progress event must precede finished
        const QStringList expectedOrder = [&]() {
            QStringList v;
            for (int i = 0; i < eventOrder.size() - 1; ++i)
                v << QStringLiteral("progress");
            v << QStringLiteral("finished");
            return v;
        }();
        QCOMPARE(eventOrder, expectedOrder);
        QVERIFY(allOnGuiThread);

        QCOMPARE(busySpy.count(), 2);
        QCOMPARE(busySpy.at(1).at(0).toBool(), false);
        QCOMPARE(runner.pendingCount(), 0);
        QCOMPARE(runner.currentTaskId(), quint64(0));

        // Results are not committed into Document and input data is untouched.
        QCOMPARE(doc.layerCount(), 1);
        QCOMPARE(doc.layer(layerId)->data.get(), cloud.get());
        QCOMPARE(doc.layer(layerId)->data->size(), size_t(100));
    }

    void queuesTasksSequentially()
    {
        AlgorithmRunner runner;
        Document doc;
        const LayerId layerId = addCloudLayer(doc, buildCloud(planeGrid(10, 10, 0.1)), "grid");

        QSignalSpy startedSpy(&runner, &AlgorithmRunner::taskStarted);
        QSignalSpy finishedSpy(&runner, &AlgorithmRunner::taskFinished);
        QSignalSpy busySpy(&runner, &AlgorithmRunner::busyChanged);

        AlgorithmRequest r1;
        r1.inputLayer = layerId;
        r1.params = makeParams({{"leafSize", 0.15}});
        AlgorithmRequest r2;
        r2.inputLayer = layerId;
        r2.params = makeParams({{"axis", 2}, {"lower", -0.5}, {"upper", 0.5}});

        const quint64 id1 = runner.enqueue(&doc, "filter.voxel_grid", r1);
        const quint64 id2 = runner.enqueue(&doc, "filter.passthrough", r2);
        QVERIFY(id1 > 0 && id2 > 0 && id2 > id1);
        QCOMPARE(startedSpy.count(), 2);
        QCOMPARE(runner.pendingCount(), 2);
        QCOMPARE(runner.currentTaskId(), id1);

        QTRY_VERIFY_WITH_TIMEOUT(finishedSpy.count() == 2, 5000);
        QTRY_VERIFY_WITH_TIMEOUT(!runner.isBusy(), 5000);

        QCOMPARE(finishedSpy.at(0).at(0).toULongLong(), id1);
        QCOMPARE(finishedSpy.at(0).at(1).toString(), QStringLiteral("filter.voxel_grid"));
        QCOMPARE(finishedSpy.at(1).at(0).toULongLong(), id2);
        QCOMPARE(finishedSpy.at(1).at(1).toString(), QStringLiteral("filter.passthrough"));
        const AlgorithmOutput out1 = qvariant_cast<AlgorithmOutput>(finishedSpy.at(0).at(3));
        const AlgorithmOutput out2 = qvariant_cast<AlgorithmOutput>(finishedSpy.at(1).at(3));
        QVERIFY(out1.data != nullptr && out2.data != nullptr);
        QCOMPARE(out2.data->size(), size_t(100));
        // busyChanged: true on first enqueue, false only after all tasks done.
        QCOMPARE(busySpy.count(), 2);
        QCOMPARE(busySpy.at(0).at(0).toBool(), true);
        QCOMPARE(busySpy.at(1).at(0).toBool(), false);

        // waitForIdle on an idle runner returns immediately.
        runner.waitForIdle();
        QVERIFY(!runner.isBusy());
        QCOMPARE(runner.pendingCount(), 0);
    }

    void failureReportedOnGuiThread()
    {
        AlgorithmRunner runner;
        Document doc;
        const LayerId layerId =
            addCloudLayer(doc, buildCloud({{0, 0, 0}, {1, 0, 0}}), "tiny");

        QSignalSpy failedSpy(&runner, &AlgorithmRunner::taskFailed);
        QSignalSpy finishedSpy(&runner, &AlgorithmRunner::taskFinished);

        AlgorithmRequest request;
        request.inputLayer = layerId;
        request.params = makeParams({{"knn", 10}});

        const quint64 taskId = runner.enqueue(&doc, "normals.estimate", request);
        QVERIFY(taskId > 0);
        QTRY_VERIFY_WITH_TIMEOUT(failedSpy.count() == 1, 5000);
        QTRY_VERIFY_WITH_TIMEOUT(!runner.isBusy(), 5000);

        QCOMPARE(finishedSpy.count(), 0);
        QCOMPARE(failedSpy.at(0).at(0).toULongLong(), taskId);
        QCOMPARE(failedSpy.at(0).at(1).toString(), QStringLiteral("normals.estimate"));
        QVERIFY(!failedSpy.at(0).at(3).toString().isEmpty());
    }

    void cancelCurrentCancelsTask()
    {
        AlgorithmRunner runner;
        Document doc;
        const LayerId layerId = addCloudLayer(doc, buildCloud(planeGrid(5, 5, 0.1)), "grid");

        QSignalSpy progressSpy(&runner, &AlgorithmRunner::progress);
        QSignalSpy canceledSpy(&runner, &AlgorithmRunner::taskCanceled);
        QSignalSpy finishedSpy(&runner, &AlgorithmRunner::taskFinished);
        QSignalSpy failedSpy(&runner, &AlgorithmRunner::taskFailed);
        QSignalSpy busySpy(&runner, &AlgorithmRunner::busyChanged);

        AlgorithmRequest request;
        request.inputLayer = layerId;

        const quint64 taskId = runner.enqueue(&doc, "test.wait_cancel", request);
        QVERIFY(taskId > 0);
        QTRY_VERIFY_WITH_TIMEOUT(progressSpy.count() >= 1, 5000);

        runner.cancelCurrent();
        QTRY_VERIFY_WITH_TIMEOUT(canceledSpy.count() == 1, 5000);
        QTRY_VERIFY_WITH_TIMEOUT(!runner.isBusy(), 5000);

        QCOMPARE(canceledSpy.at(0).at(0).toULongLong(), taskId);
        QCOMPARE(canceledSpy.at(0).at(1).toString(), QStringLiteral("test.wait_cancel"));
        QCOMPARE(finishedSpy.count(), 0);
        QCOMPARE(failedSpy.count(), 0);
        QCOMPARE(busySpy.count(), 2);
        QCOMPARE(busySpy.at(1).at(0).toBool(), false);
    }

    void destructorStopsWorkerSafely()
    {
        Document doc;
        const LayerId layerId = addCloudLayer(doc, buildCloud(planeGrid(5, 5, 0.1)), "grid");
        AlgorithmRequest request;
        request.inputLayer = layerId;

        QElapsedTimer timer;
        timer.start();
        {
            AlgorithmRunner runner;
            const quint64 id1 = runner.enqueue(&doc, "test.wait_cancel", request);
            const quint64 id2 = runner.enqueue(&doc, "test.wait_cancel", request);
            QVERIFY(id1 > 0 && id2 > 0);
        }
        QVERIFY2(timer.elapsed() < 5000, "runner destructor blocked too long");

        // Destroying while a queued task is pending must also be safe.
        {
            AlgorithmRunner runner;
            QVERIFY(runner.enqueue(&doc, "test.wait_cancel", request) > 0);
            QVERIFY(runner.enqueue(&doc, "test.wait_cancel", request) > 0);
            runner.cancelCurrent();
        }
        QVERIFY(true);
    }
};

QTEST_GUILESS_MAIN(TestRunner)
#include "test_runner.moc"
