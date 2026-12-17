#include "pcv/core/point_cloud.h"
#include "pcv/algorithms/runner.h"

#include "pcv/algorithms/registry.h"
#include "pcv/core/document.h"
#include "pcv/core/layer.h"

#include <QCoreApplication>
#include <QEventLoop>
#include <QHash>
#include <QList>
#include <QMetaObject>
#include <QMetaType>
#include <QMutex>
#include <QMutexLocker>
#include <QThread>
#include <QWaitCondition>

#include <atomic>
#include <exception>
#include <memory>

namespace pcv::algo {

namespace {

class AlgorithmWorker : public QObject {
    Q_OBJECT
public:
    explicit AlgorithmWorker(QObject* parent = nullptr) : QObject(parent) { }

    void runTask(quint64 taskId, const QString& algorithmId, const AlgorithmRequest& request,
                 const PointCloudData::Ptr& input, const PointCloudData::Ptr& target,
                 std::shared_ptr<std::atomic_bool> cancelFlag)
    {
        if (cancelFlag && cancelFlag->load()) {
            emit taskWasCanceled(taskId, algorithmId);
            return;
        }

        ProgressCallback progressCallback = [this, taskId, cancelFlag](float fraction,
                                                                      const QString& stage) {
            if (cancelFlag && cancelFlag->load())
                return;
            emit progressReady(taskId, fraction, stage);
        };
        CancelCallback cancelCallback = [cancelFlag]() {
            return cancelFlag && cancelFlag->load();
        };

        AlgorithmResult result;
        try {
            result = AlgorithmRegistry::instance().execute(algorithmId, request, input, target,
                                                           progressCallback, cancelCallback);
        } catch (const std::exception& ex) {
            result = AlgorithmResult::failure(
                QStringLiteral("算法执行异常：%1").arg(QString::fromUtf8(ex.what())));
        } catch (...) {
            result = AlgorithmResult::failure(QStringLiteral("算法执行发生未知异常"));
        }

        if ((cancelFlag && cancelFlag->load()) || result.canceled) {
            emit taskWasCanceled(taskId, algorithmId);
            return;
        }
        if (result.success) {
            emit taskSucceeded(taskId, algorithmId, request, result.output);
        } else {
            const QString error = result.error.isEmpty() ? QStringLiteral("算法执行失败")
                                                         : result.error;
            emit taskErrored(taskId, algorithmId, request, error);
        }
    }

signals:
    void progressReady(quint64 taskId, float fraction, const QString& stage);
    void taskSucceeded(quint64 taskId, const QString& algorithmId,
                       const pcv::algo::AlgorithmRequest& request,
                       const pcv::algo::AlgorithmOutput& output);
    void taskErrored(quint64 taskId, const QString& algorithmId,
                     const pcv::algo::AlgorithmRequest& request, const QString& error);
    void taskWasCanceled(quint64 taskId, const QString& algorithmId);
};

} // namespace

struct AlgorithmRunner::Private {
    QThread* thread = nullptr;
    AlgorithmWorker* worker = nullptr;
    mutable QMutex mutex;
    QWaitCondition idleCond;
    QList<quint64> outstanding;
    QHash<quint64, std::shared_ptr<std::atomic_bool>> cancelFlags;
    quint64 nextTaskId = 1;
    QString lastError;
    bool busyFlag = false;
    bool shuttingDown = false;
};

AlgorithmRunner::AlgorithmRunner(QObject* parent) : QObject(parent), d(new Private)
{
    qRegisterMetaType<pcv::Mat4d>("pcv::Mat4d");
    qRegisterMetaType<pcv::algo::AlgorithmRequest>("pcv::algo::AlgorithmRequest");
    qRegisterMetaType<pcv::algo::AlgorithmOutput>("pcv::algo::AlgorithmOutput");
    qRegisterMetaType<pcv::algo::AlgorithmResult>("pcv::algo::AlgorithmResult");

    d->thread = new QThread;
    d->thread->setObjectName(QStringLiteral("pcv-algorithm-worker"));
    d->worker = new AlgorithmWorker;
    d->worker->moveToThread(d->thread);
    connect(d->thread, &QThread::finished, d->worker, &QObject::deleteLater);

    auto removeOutstanding = [this](quint64 taskId) -> bool {
        QMutexLocker locker(&d->mutex);
        if (!d->outstanding.contains(taskId))
            return false;
        d->outstanding.removeAll(taskId);
        d->cancelFlags.remove(taskId);
        d->idleCond.wakeAll();
        return true;
    };

    auto maybeGoIdle = [this]() {
        bool emitIdle = false;
        {
            QMutexLocker locker(&d->mutex);
            if (!d->shuttingDown && d->outstanding.isEmpty() && d->busyFlag) {
                d->busyFlag = false;
                emitIdle = true;
            }
            d->idleCond.wakeAll();
        }
        if (emitIdle)
            emit busyChanged(false);
    };

    AlgorithmWorker* worker = d->worker;

    connect(worker, &AlgorithmWorker::progressReady, this,
            [this](quint64 taskId, float fraction, const QString& stage) {
                emit progress(taskId, fraction, stage);
            },
            Qt::QueuedConnection);

    connect(worker, &AlgorithmWorker::taskSucceeded, this,
            [this, removeOutstanding, maybeGoIdle](
                quint64 taskId, const QString& algorithmId, const AlgorithmRequest& request,
                const AlgorithmOutput& output) {
                if (!removeOutstanding(taskId))
                    return;
                emit taskFinished(taskId, algorithmId, request, output);
                maybeGoIdle();
            },
            Qt::QueuedConnection);

    connect(worker, &AlgorithmWorker::taskErrored, this,
            [this, removeOutstanding, maybeGoIdle](quint64 taskId, const QString& algorithmId,
                                                   const AlgorithmRequest& request,
                                                   const QString& error) {
                if (!removeOutstanding(taskId))
                    return;
                emit taskFailed(taskId, algorithmId, request, error);
                maybeGoIdle();
            },
            Qt::QueuedConnection);

    connect(worker, &AlgorithmWorker::taskWasCanceled, this,
            [this, removeOutstanding, maybeGoIdle](quint64 taskId, const QString& algorithmId) {
                if (!removeOutstanding(taskId))
                    return;
                emit taskCanceled(taskId, algorithmId);
                maybeGoIdle();
            },
            Qt::QueuedConnection);

    d->thread->start();
}

AlgorithmRunner::~AlgorithmRunner()
{
    {
        QMutexLocker locker(&d->mutex);
        d->shuttingDown = true;
        for (auto& flag : d->cancelFlags) {
            if (flag)
                flag->store(true);
        }
        d->idleCond.wakeAll();
    }

    if (d->worker)
        QObject::disconnect(d->worker, nullptr, this, nullptr);

    if (d->thread) {
        d->thread->quit();
        d->thread->wait();
    }
    if (QCoreApplication::instance())
        QCoreApplication::removePostedEvents(this);
    delete d->thread;
    d->thread = nullptr;
    d->worker = nullptr; // deleted via deleteLater when the worker thread finished
}

quint64 AlgorithmRunner::enqueue(Document* document, const QString& algorithmId,
                                 const AlgorithmRequest& request)
{
    auto fail = [this](const QString& message) -> quint64 {
        QMutexLocker locker(&d->mutex);
        d->lastError = message;
        return 0;
    };

    if (!document)
        return fail(QStringLiteral("文档为空，无法提交任务"));

    const Layer* inputLayer = document->layer(request.inputLayer);
    if (!inputLayer || !inputLayer->data)
        return fail(QStringLiteral("输入图层不存在或没有点云数据"));
    PointCloudData::Ptr input = inputLayer->data;

    const AlgorithmRegistry& registry = AlgorithmRegistry::instance();
    const AlgorithmSpec* spec = registry.specification(algorithmId);
    if (!spec) {
        return fail(algorithmId.trimmed().isEmpty()
                        ? QStringLiteral("算法标识不能为空")
                        : QStringLiteral("未知算法：%1").arg(algorithmId));
    }

    PointCloudData::Ptr target;
    if (spec->requiresTargetLayer) {
        const Layer* targetLayer = document->layer(request.targetLayer);
        if (!targetLayer || !targetLayer->data)
            return fail(QStringLiteral("目标图层不存在或没有点云数据"));
        target = targetLayer->data;
    }

    QString validationError;
    if (!registry.validateRequest(algorithmId, request.params, input, target, &validationError)) {
        if (validationError.isEmpty())
            validationError = QStringLiteral("算法请求校验失败");
        return fail(validationError);
    }
    if (input->empty())
        return fail(QStringLiteral("输入点云为空"));
    if (spec->requiresTargetLayer && target && target->empty())
        return fail(QStringLiteral("目标点云为空"));

    auto cancelFlag = std::make_shared<std::atomic_bool>(false);
    quint64 taskId = 0;
    bool wasBusy = false;
    {
        QMutexLocker locker(&d->mutex);
        taskId = d->nextTaskId++;
        d->lastError.clear();
        wasBusy = d->busyFlag;
        d->busyFlag = true;
        d->outstanding.append(taskId);
        d->cancelFlags.insert(taskId, cancelFlag);
    }

    emit taskStarted(taskId, algorithmId);
    if (!wasBusy)
        emit busyChanged(true);

    if (d->worker) {
        AlgorithmWorker* worker = d->worker;
        QMetaObject::invokeMethod(
            worker,
            [worker, taskId, algorithmId, request, input, target, cancelFlag]() {
                worker->runTask(taskId, algorithmId, request, input, target, cancelFlag);
            },
            Qt::QueuedConnection);
    }

    return taskId;
}

QString AlgorithmRunner::lastError() const
{
    QMutexLocker locker(&d->mutex);
    return d->lastError;
}

bool AlgorithmRunner::isBusy() const
{
    QMutexLocker locker(&d->mutex);
    return d->busyFlag || !d->outstanding.isEmpty();
}

int AlgorithmRunner::pendingCount() const
{
    QMutexLocker locker(&d->mutex);
    return d->outstanding.size();
}

quint64 AlgorithmRunner::currentTaskId() const
{
    QMutexLocker locker(&d->mutex);
    return d->outstanding.isEmpty() ? 0 : d->outstanding.first();
}

void AlgorithmRunner::cancelCurrent()
{
    QMutexLocker locker(&d->mutex);
    for (auto& flag : d->cancelFlags) {
        if (flag)
            flag->store(true);
    }
}

void AlgorithmRunner::waitForIdle()
{
    for (;;) {
        {
            QMutexLocker locker(&d->mutex);
            if (d->outstanding.isEmpty())
                return;
        }
        QCoreApplication* app = QCoreApplication::instance();
        if (app && QThread::currentThread() == app->thread()) {
            QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
            QThread::msleep(1);
        } else {
            QMutexLocker locker(&d->mutex);
            d->idleCond.wait(&d->mutex, 50);
        }
    }
}

} // namespace pcv::algo

#include "algorithm_runner.moc"
