#pragma once

#include "pcv/algorithms/algorithm.h"

#include <QObject>
#include <QString>
#include <memory>

namespace pcv {
class Document;
}

namespace pcv::algo {

/**
 * Background algorithm task queue (single worker thread).
 *
 * Threading contract:
 * - Construct and call enqueue()/cancelCurrent() on the GUI thread.
 * - Worker thread only sees immutable PointCloudData snapshots and AlgorithmRequest copies;
 *   it never touches Document, Layer, VTK or UI.
 * - taskStarted is emitted synchronously in enqueue() before the task is posted.
 * - progress/taskFinished/taskFailed/taskCanceled/busyChanged are emitted on the GUI thread
 *   (queued from the worker), in that order per task. Cancellation is cooperative: if the
 *   algorithm does not poll the cancel callback, cancellation takes effect when it returns and
 *   the result is discarded with taskCanceled.
 * - Results are NOT written into Document; the UI commits them.
 */
class AlgorithmRunner : public QObject {
    Q_OBJECT
public:
    explicit AlgorithmRunner(QObject* parent = nullptr);
    ~AlgorithmRunner() override;

    /**
     * Captures input (and target when required) shared_ptr snapshots from document, validates
     * via AlgorithmRegistry::validateRequest(), assigns a task id and queues the task.
     * Returns 0 and sets lastError() on failure (null document, missing layer, validation
     * failure, empty input); no signals are emitted in that case.
     */
    quint64 enqueue(Document* document, const QString& algorithmId,
                    const AlgorithmRequest& request);

    QString lastError() const;
    bool isBusy() const;
    int pendingCount() const;
    quint64 currentTaskId() const;
    /** Requests cancellation of the currently running task and all queued tasks. */
    void cancelCurrent();
    /** Blocks until the worker has finished outstanding work (tests/shutdown). */
    void waitForIdle();

signals:
    void taskStarted(quint64 taskId, const QString& algorithmId);
    void progress(quint64 taskId, float fraction, const QString& stage);
    void taskFinished(quint64 taskId, const QString& algorithmId,
                      const pcv::algo::AlgorithmRequest& request,
                      const pcv::algo::AlgorithmOutput& output);
    void taskFailed(quint64 taskId, const QString& algorithmId,
                    const pcv::algo::AlgorithmRequest& request, const QString& error);
    void taskCanceled(quint64 taskId, const QString& algorithmId);
    void busyChanged(bool busy);

private:
    struct Private;
    std::unique_ptr<Private> d;
};

} // namespace pcv::algo
