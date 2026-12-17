#include "mainwindow.h"

#include "pcv/algorithms/algorithm.h"
#include "pcv/algorithms/registry.h"
#include "pcv/algorithms/runner.h"
#include "pcv/core/document.h"
#include "pcv/io/cloud_io.h"
#include "pcv/platform/app_settings.h"
#include "pcv/platform/logging.h"
#include "pcv/platform/theme.h"
#include "pcv/render/viewport_widget.h"
#include "src/dialogs/csvmappingdialog.h"
#include "src/dialogs/helpdialogs.h"
#include "src/panels/inspectorpanel.h"
#include "src/panels/logpanel.h"
#include "src/panels/scenepanel.h"
#include "src/widgets/colorpalette.h"
#include "src/widgets/icons.h"
#include "src/widgets/uihelpers.h"

#include <QAction>
#include <QApplication>
#include <QCloseEvent>
#include <QDir>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QFileInfo>
#include <QFrame>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QKeySequence>
#include <QLabel>
#include <QMap>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QMimeData>
#include <QProgressBar>
#include <QProgressDialog>
#include <QPushButton>
#include <QRegularExpression>
#include <QScreen>
#include <QSignalBlocker>
#include <QSplitter>
#include <QStatusBar>
#include <QThread>
#include <QTimer>
#include <QToolButton>
#include <QUndoStack>
#include <QUrl>
#include <QVBoxLayout>
#include <atomic>
#include <cmath>
#include <memory>

namespace pcv {

namespace {

QString toolDisplayName(render::ViewportWidget::Tool tool)
{
    switch (tool) {
    case render::ViewportWidget::Tool::Browse:
        return QStringLiteral("浏览");
    case render::ViewportWidget::Tool::Pick:
        return QStringLiteral("点选");
    case render::ViewportWidget::Tool::RectSelect:
        return QStringLiteral("矩形选择");
    case render::ViewportWidget::Tool::LassoSelect:
        return QStringLiteral("套索选择");
    case render::ViewportWidget::Tool::CropBox:
        return QStringLiteral("裁剪盒");
    }
    return QStringLiteral("浏览");
}

QString extensionFromFilter(const QString& filter)
{
    static const QRegularExpression re(QStringLiteral("\\*\\.([A-Za-z0-9]+)"));
    const auto match = re.match(filter);
    if (!match.hasMatch()) {
        return QString();
    }
    return match.captured(1).toLower();
}

QString sanitizeFileName(const QString& name)
{
    QString out = name.trimmed();
    if (out.isEmpty()) {
        out = QStringLiteral("layer");
    }
    static const QString bad = QStringLiteral("/\\:*?\"<>|");
    for (int i = 0; i < out.size(); ++i) {
        if (bad.contains(out.at(i))) {
            out[i] = QLatin1Char('_');
        }
    }
    return out;
}

} // namespace

struct MainWindow::Private {
    MainWindow* q = nullptr;
    Document* document = nullptr;
    render::ViewportWidget* viewport = nullptr;
    algo::AlgorithmRunner* runner = nullptr;
    ui::ScenePanel* scenePanel = nullptr;
    ui::InspectorPanel* inspectorPanel = nullptr;
    ui::LogPanel* logPanel = nullptr;

    QSplitter* hSplitter = nullptr;
    QSplitter* vSplitter = nullptr;
    QWidget* topBar = nullptr;
    QMenuBar* inlineMenuBar = nullptr;
    QMenu* processMenu = nullptr;

    QAction* actOpen = nullptr;
    QAction* actExport = nullptr;
    QAction* actQuit = nullptr;
    QAction* actUndo = nullptr;
    QAction* actRedo = nullptr;
    QAction* actRemoveSelected = nullptr;
    QAction* actClearSelection = nullptr;
    QAction* actFitAll = nullptr;
    QAction* actFitSelection = nullptr;
    QAction* actOrtho = nullptr;
    QAction* actTheme = nullptr;
    QAction* actResetLayout = nullptr;
    QAction* actShortcuts = nullptr;
    QAction* actAbout = nullptr;
    QAction* actScenePanel = nullptr;
    QAction* actInspectorPanel = nullptr;
    QAction* actLogPanel = nullptr;

    QVector<QPair<QAction*, QString>> iconActions;

    QLabel* statusLayerLabel = nullptr;
    QLabel* statusCountsLabel = nullptr;
    QLabel* statusCoordsLabel = nullptr;
    QLabel* statusToolLabel = nullptr;
    QLabel* statusViewLabel = nullptr;
    QLabel* statusTaskLabel = nullptr;
    QProgressBar* statusProgress = nullptr;

    bool darkMode = true;
    bool themeInitialized = false;
    bool firstShow = true;
    bool restoredMain = false;
    bool restoredVertical = false;
    bool closing = false;

    // Background IO state (only one IO job runs at a time).
    QThread* loadThread = nullptr;
    QThread* exportThread = nullptr;
    std::shared_ptr<std::atomic_bool> loadCancel;
    std::shared_ptr<std::atomic_bool> exportCancel;
    QProgressDialog* ioProgressDlg = nullptr;
    QString ioProgressBaseLabel;
    int ioSerial = 0;
    QString loadingPath;
    QString exportingPath;
    QString exportingLayerName;
    QElapsedTimer loadTimer;
    QElapsedTimer exportTimer;

    quint64 currentTaskId = 0;
    QString currentTaskName;

    // ------------------------------------------------------------ helpers
    QAction* makeAction(const QString& text, const QString& iconName = QString(),
                        const QKeySequence& shortcut = QKeySequence())
    {
        auto* action = new QAction(text, q);
        if (!iconName.isEmpty()) {
            action->setIcon(ui::uiIcon(iconName));
            iconActions.append(qMakePair(action, iconName));
        }
        if (!shortcut.isEmpty()) {
            action->setShortcut(shortcut);
        }
        action->setShortcutContext(Qt::WindowShortcut);
        return action;
    }

    void logInfo(const QString& category, const QString& message)
    {
        platform::logInfo(category, message);
    }

    void logWarning(const QString& category, const QString& message)
    {
        platform::logWarning(category, message);
    }

    void logError(const QString& category, const QString& message)
    {
        platform::logError(category, message);
    }

    bool ioBusy() const
    {
        return loadThread != nullptr || exportThread != nullptr;
    }

    void notifyIoBusy()
    {
        if (q->statusBar()) {
            q->statusBar()->showMessage(tr("已有后台任务正在运行，请等待完成或取消。"), 4000);
        }
        logWarning(QStringLiteral("IO"), tr("已有后台任务正在运行，忽略新的 IO 请求。"));
    }

    // ------------------------------------------------------------ theme
    void applyTheme(bool dark, bool persist)
    {
        if (persist) {
            platform::AppSettings::instance().setDarkTheme(dark);
        }
        platform::ThemeManager::instance().applyTheme(
            dark ? platform::ThemeMode::Dark : platform::ThemeMode::Light,
            qobject_cast<QApplication*>(QCoreApplication::instance()));
    }

    void onThemeChanged(platform::ThemeMode mode)
    {
        darkMode = (mode == platform::ThemeMode::Dark);
        if (actTheme) {
            QSignalBlocker blocker(actTheme);
            actTheme->setChecked(!darkMode);
        }
        if (viewport) {
            viewport->setTheme(darkMode);
        }
        for (const auto& entry : iconActions) {
            if (entry.first) {
                entry.first->setIcon(ui::uiIcon(entry.second));
            }
        }
        if (themeInitialized) {
            logInfo(QStringLiteral("界面"), tr("已切换到%1主题").arg(darkMode ? tr("深色") : tr("浅色")));
        }
    }

    void onThemeActionToggled(bool lightChecked)
    {
        const bool wantDark = !lightChecked;
        if (wantDark == darkMode) {
            return;
        }
        applyTheme(wantDark, true);
    }

    // ------------------------------------------------------------ panels/layout
    void applyDefaultMainSizes()
    {
        if (!hSplitter) {
            return;
        }
        int width = hSplitter->width();
        if (width <= 0) {
            width = q->width();
        }
        const int left = scenePanel && scenePanel->isVisible() ? 272 : 0;
        const int right = inspectorPanel && inspectorPanel->isVisible() ? 336 : 0;
        const int center = std::max(240, width - left - right);
        hSplitter->setSizes({left, center, right});
    }

    void applyDefaultVerticalSizes()
    {
        if (!vSplitter) {
            return;
        }
        int height = vSplitter->height();
        if (height <= 0) {
            height = std::max(240, q->height() - 48 - 28);
        }
        const int bottom = logPanel && logPanel->isVisible() ? 150 : 0;
        const int top = std::max(160, height - bottom);
        vSplitter->setSizes({top, bottom});
    }

    void applyDefaultSplitterSizes()
    {
        applyDefaultMainSizes();
        applyDefaultVerticalSizes();
    }

    void onScenePanelToggled(bool visible)
    {
        if (!scenePanel) {
            return;
        }
        scenePanel->setVisible(visible);
        if (visible) {
            const QList<int> sizes = hSplitter->sizes();
            if (sizes.value(0) < 80) {
                applyDefaultMainSizes();
            }
        }
    }

    void onInspectorPanelToggled(bool visible)
    {
        if (!inspectorPanel) {
            return;
        }
        inspectorPanel->setVisible(visible);
        if (visible) {
            const QList<int> sizes = hSplitter->sizes();
            if (sizes.value(2) < 80) {
                applyDefaultMainSizes();
            }
        }
    }

    void onLogPanelToggled(bool visible)
    {
        if (!logPanel) {
            return;
        }
        logPanel->setVisible(visible);
        if (visible) {
            const QList<int> sizes = vSplitter->sizes();
            if (sizes.value(1) < 60) {
                applyDefaultVerticalSizes();
            }
        }
    }

    void showLogPanel(bool visible, bool updateAction = true)
    {
        if (!logPanel) {
            return;
        }
        if (updateAction && actLogPanel) {
            QSignalBlocker blocker(actLogPanel);
            actLogPanel->setChecked(visible);
        }
        logPanel->setVisible(visible);
        if (visible) {
            const QList<int> sizes = vSplitter->sizes();
            if (sizes.value(1) < 60) {
                applyDefaultVerticalSizes();
            }
        }
    }

    void expandLogPanelOnError()
    {
        if (logPanel && !logPanel->isVisible()) {
            showLogPanel(true);
        }
    }

    void setAllPanelsVisible()
    {
        if (actScenePanel) {
            QSignalBlocker blocker(actScenePanel);
            actScenePanel->setChecked(true);
        }
        if (actInspectorPanel) {
            QSignalBlocker blocker(actInspectorPanel);
            actInspectorPanel->setChecked(true);
        }
        if (actLogPanel) {
            QSignalBlocker blocker(actLogPanel);
            actLogPanel->setChecked(true);
        }
        if (scenePanel) {
            scenePanel->setVisible(true);
        }
        if (inspectorPanel) {
            inspectorPanel->setVisible(true);
        }
        if (logPanel) {
            logPanel->setVisible(true);
        }
    }

    // ------------------------------------------------------------ status bar
    void updateStatusBar(bool recomputeCounts)
    {
        const Layer* active = (document && document->activeLayerId() != kInvalidLayerId)
            ? document->layer(document->activeLayerId())
            : nullptr;
        if (statusLayerLabel) {
            statusLayerLabel->setText(active ? tr("图层：%1").arg(active->name) : tr("无激活图层"));
        }
        if (recomputeCounts && statusCountsLabel && document) {
            const quint64 total = static_cast<quint64>(document->totalPointCount());
            const quint64 visible = static_cast<quint64>(document->visiblePointCount());
            const quint64 selected = active ? static_cast<quint64>(document->selectedCount(active->id)) : 0;
            statusCountsLabel->setText(tr("总点数 %1 / 可见点数 %2 / 选中 %3")
                                           .arg(ui::formatCount(total), ui::formatCount(visible),
                                                ui::formatCount(selected)));
        }
        if (statusViewLabel && viewport) {
            statusViewLabel->setText(viewport->isOrthographic() ? tr("投影：正交") : tr("投影：透视"));
        }
    }

    void updateToolStatus(render::ViewportWidget::Tool tool)
    {
        if (statusToolLabel) {
            statusToolLabel->setText(tr("工具：%1").arg(toolDisplayName(tool)));
        }
    }

    void updateViewStatus()
    {
        const bool ortho = viewport && viewport->isOrthographic();
        if (statusViewLabel) {
            statusViewLabel->setText(ortho ? tr("投影：正交") : tr("投影：透视"));
        }
        if (actOrtho) {
            QSignalBlocker blocker(actOrtho);
            actOrtho->setChecked(ortho);
        }
    }

    // ------------------------------------------------------------ task status
    void updateTaskStatus(bool active, const QString& name, float fraction, const QString& stage)
    {
        if (logPanel) {
            logPanel->setTaskState(active, name, fraction, stage);
        }
        if (!active) {
            currentTaskId = 0;
            currentTaskName.clear();
            if (statusProgress) {
                statusProgress->setVisible(false);
                statusProgress->setValue(0);
            }
            if (statusTaskLabel) {
                statusTaskLabel->setVisible(false);
                statusTaskLabel->clear();
            }
            return;
        }
        const int percent = qBound(0, static_cast<int>(fraction * 100.0f + 0.5f), 100);
        if (statusProgress) {
            statusProgress->setVisible(true);
            statusProgress->setValue(percent);
        }
        if (statusTaskLabel) {
            statusTaskLabel->setVisible(true);
            QString text = tr("任务：%1 %2%").arg(name).arg(percent);
            if (!stage.isEmpty()) {
                text += tr(" · %1").arg(stage);
            }
            statusTaskLabel->setText(text);
            statusTaskLabel->setToolTip(text);
        }
    }

    // ------------------------------------------------------------ actions
    void onUndo()
    {
        if (!document) {
            return;
        }
        QUndoStack* stack = document->undoStack();
        if (stack && stack->canUndo()) {
            const QString text = stack->undoText();
            stack->undo();
            logInfo(QStringLiteral("编辑"), text.isEmpty() ? tr("撤销") : tr("撤销：%1").arg(text));
        }
    }

    void onRedo()
    {
        if (!document) {
            return;
        }
        QUndoStack* stack = document->undoStack();
        if (stack && stack->canRedo()) {
            const QString text = stack->redoText();
            stack->redo();
            logInfo(QStringLiteral("编辑"), text.isEmpty() ? tr("重做") : tr("重做：%1").arg(text));
        }
    }

    void onRemoveSelected()
    {
        if (!document) {
            return;
        }
        const LayerId id = document->activeLayerId();
        if (id == kInvalidLayerId || !document->layer(id)) {
            if (q->statusBar()) {
                q->statusBar()->showMessage(tr("没有激活图层"), 3000);
            }
            return;
        }
        const size_t selected = document->selectedCount(id);
        if (selected == 0) {
            if (q->statusBar()) {
                q->statusBar()->showMessage(tr("当前没有选中的点"), 3000);
            }
            return;
        }
        logInfo(QStringLiteral("编辑"), tr("移除选中点：%1 个").arg(ui::formatCount(selected)));
        document->removeSelectedPoints(id);
    }

    void onClearSelectionAction()
    {
        if (viewport && viewport->tool() == render::ViewportWidget::Tool::CropBox) {
            viewport->cancelCropBox();
            return;
        }
        if (!document) {
            return;
        }
        const LayerId id = document->activeLayerId();
        if (id != kInvalidLayerId && document->layer(id) && document->selectedCount(id) > 0) {
            document->clearSelection(id);
            logInfo(QStringLiteral("编辑"), tr("清除选择"));
        }
    }

    void exportLayerFor(LayerId id)
    {
        if (!document || !document->layer(id)) {
            return;
        }
        if (document->activeLayerId() != id) {
            document->setActiveLayer(id);
        }
        q->exportActiveLayer();
    }

    // ------------------------------------------------------------ background IO
    void beginIoProgress(const QString& title, const QString& baseLabel,
                         const std::shared_ptr<std::atomic_bool>& cancelFlag)
    {
        closeIoProgress();
        ioProgressBaseLabel = baseLabel;
        auto* dlg = new QProgressDialog(baseLabel, tr("取消"), 0, 100, q);
        dlg->setObjectName(QStringLiteral("ioProgressDialog"));
        dlg->setWindowTitle(title);
        dlg->setWindowModality(Qt::NonModal);
        dlg->setMinimumDuration(0);
        dlg->setAutoClose(false);
        dlg->setAutoReset(false);
        dlg->setValue(0);
        dlg->setMinimumWidth(360);
        dlg->show();
        ioProgressDlg = dlg;
        connect(dlg, &QProgressDialog::canceled, q, [this, dlg, cancelFlag]() {
            if (cancelFlag) {
                cancelFlag->store(true);
            }
            if (dlg && ioProgressDlg == dlg) {
                dlg->setLabelText(tr("正在取消…"));
            }
        });
    }

    void updateIoProgress(float fraction, const QString& stage)
    {
        if (!ioProgressDlg) {
            return;
        }
        const int percent = qBound(0, static_cast<int>(fraction * 100.0f + 0.5f), 100);
        ioProgressDlg->setValue(percent);
        QString label = tr("%1… %2%").arg(ioProgressBaseLabel).arg(percent);
        if (!stage.isEmpty()) {
            label += tr("（%1）").arg(stage);
        }
        ioProgressDlg->setLabelText(label);
    }

    void closeIoProgress()
    {
        if (!ioProgressDlg) {
            return;
        }
        QProgressDialog* dlg = ioProgressDlg;
        ioProgressDlg = nullptr;
        QSignalBlocker blocker(dlg);
        dlg->close();
        dlg->deleteLater();
    }

    void cancelAndWaitThreads()
    {
        if (loadCancel) {
            loadCancel->store(true);
        }
        if (exportCancel) {
            exportCancel->store(true);
        }
        closeIoProgress();
        if (loadThread) {
            QThread* t = loadThread;
            loadThread = nullptr;
            t->wait();
            delete t;
        }
        if (exportThread) {
            QThread* t = exportThread;
            exportThread = nullptr;
            t->wait();
            delete t;
        }
    }

    void startLoadTask(const QString& path, const io::LoadOptions& options)
    {
        const int serial = ++ioSerial;
        loadingPath = path;
        loadCancel = std::make_shared<std::atomic_bool>(false);
        const auto cancelFlag = loadCancel;
        loadTimer.start();
        beginIoProgress(tr("加载点云"), tr("正在加载 %1").arg(QFileInfo(path).fileName()), cancelFlag);
        logInfo(QStringLiteral("IO"), tr("开始加载：%1").arg(path));

        MainWindow* self = q;
        QThread* thread = QThread::create([this, self, path, options, cancelFlag, serial]() {
            double lastFraction = -1.0;
            QString lastStage;
            auto progress = [&](float fraction, const QString& stage) {
                if (fraction - lastFraction < 0.01f && stage == lastStage && fraction < 1.0f) {
                    return;
                }
                lastFraction = fraction;
                lastStage = stage;
                QMetaObject::invokeMethod(self, [this, serial, fraction, stage]() {
                    onLoadProgress(serial, fraction, stage);
                }, Qt::QueuedConnection);
            };
            auto cancel = [cancelFlag]() { return cancelFlag->load(); };
            io::LoadResult result = io::CloudIO::load(path, options, progress, cancel);
            QMetaObject::invokeMethod(self, [this, serial, path, result]() {
                onLoadFinished(serial, path, result);
            }, Qt::QueuedConnection);
        });
        loadThread = thread;
        connect(thread, &QThread::finished, thread, &QObject::deleteLater);
        thread->start();
    }

    void onLoadProgress(int serial, float fraction, const QString& stage)
    {
        if (closing || serial != ioSerial) {
            return;
        }
        updateIoProgress(fraction, stage);
    }

    void onLoadFinished(int serial, const QString& path, const io::LoadResult& result)
    {
        if (closing || serial != ioSerial) {
            return;
        }
        loadThread = nullptr;
        closeIoProgress();
        const qint64 elapsed = loadTimer.elapsed();
        if (result.canceled) {
            logInfo(QStringLiteral("IO"), tr("加载已取消：%1").arg(path));
            if (q->statusBar()) {
                q->statusBar()->showMessage(tr("加载已取消"), 3000);
            }
            return;
        }
        if (!result.error.isEmpty() || !result.data) {
            const QString error = result.error.isEmpty() ? tr("加载失败：未知错误") : result.error;
            logError(QStringLiteral("IO"), tr("加载失败：%1：%2").arg(path, error));
            QMessageBox::warning(q, tr("加载失败"), error);
            return;
        }
        if (!document) {
            return;
        }
        const QFileInfo fi(path);
        QString baseName = fi.completeBaseName();
        if (baseName.isEmpty()) {
            baseName = fi.fileName();
        }
        Layer layer;
        layer.name = document->uniqueLayerName(baseName);
        layer.kind = LayerKind::Imported;
        layer.data = result.data;
        layer.visible = true;
        layer.pointSize = 2.0f;
        layer.color = ColorConfig();
        if (result.data->hasColors()) {
            layer.color.mode = ColorMode::Rgb;
        } else {
            layer.color.mode = ColorMode::Scalar;
            layer.color.scalarField = QString::fromLatin1(kElevationField);
            layer.color.colormap = Colormap::Viridis;
            layer.color.autoRange = true;
        }
        const QStringList labelFields = result.data->labelFields();
        if (!labelFields.isEmpty()) {
            layer.color.labelField = labelFields.first();
        }
        const LayerId newId = document->addLayer(layer, true);
        if (newId == kInvalidLayerId) {
            const QString error = tr("无法添加图层：点云为空或数据无效。");
            logError(QStringLiteral("IO"), tr("加载失败：%1：%2").arg(path, error));
            QMessageBox::warning(q, tr("加载失败"), error);
            return;
        }
        const QString finalName = document->layer(newId) ? document->layer(newId)->name : layer.name;
        if (viewport) {
            viewport->fitAll();
        }
        platform::AppSettings::instance().setLastOpenDirectory(fi.absolutePath());
        logInfo(QStringLiteral("IO"),
                tr("加载成功：%1（%2 点，耗时 %3 ms）")
                    .arg(fi.fileName(), ui::formatCount(static_cast<quint64>(result.data->size())))
                    .arg(elapsed));
        if (q->statusBar()) {
            q->statusBar()->showMessage(tr("加载完成：%1").arg(finalName), 4000);
        }
        updateStatusBar(true);
    }

    void startExportTask(const QString& path, const PointCloudData::Ptr& data, const QString& layerName)
    {
        const int serial = ++ioSerial;
        exportingPath = path;
        exportingLayerName = layerName;
        exportCancel = std::make_shared<std::atomic_bool>(false);
        const auto cancelFlag = exportCancel;
        exportTimer.start();
        beginIoProgress(tr("导出点云"), tr("正在导出 %1").arg(QFileInfo(path).fileName()), cancelFlag);
        logInfo(QStringLiteral("IO"), tr("开始导出：%1 → %2").arg(layerName, path));

        MainWindow* self = q;
        QThread* thread = QThread::create([this, self, path, data, cancelFlag, serial]() {
            double lastFraction = -1.0;
            QString lastStage;
            auto progress = [&](float fraction, const QString& stage) {
                if (fraction - lastFraction < 0.01f && stage == lastStage && fraction < 1.0f) {
                    return;
                }
                lastFraction = fraction;
                lastStage = stage;
                QMetaObject::invokeMethod(self, [this, serial, fraction, stage]() {
                    onExportProgress(serial, fraction, stage);
                }, Qt::QueuedConnection);
            };
            auto cancel = [cancelFlag]() { return cancelFlag->load(); };
            QString error;
            const bool ok = io::CloudIO::save(path, *data, &error, progress, cancel);
            QMetaObject::invokeMethod(self, [this, serial, path, ok, error]() {
                onExportFinished(serial, path, ok, error);
            }, Qt::QueuedConnection);
        });
        exportThread = thread;
        connect(thread, &QThread::finished, thread, &QObject::deleteLater);
        thread->start();
    }

    void onExportProgress(int serial, float fraction, const QString& stage)
    {
        if (closing || serial != ioSerial) {
            return;
        }
        updateIoProgress(fraction, stage);
    }

    void onExportFinished(int serial, const QString& path, bool ok, const QString& error)
    {
        if (closing || serial != ioSerial) {
            return;
        }
        exportThread = nullptr;
        const bool cancelRequested = exportCancel && exportCancel->load();
        closeIoProgress();
        exportCancel.reset();
        const qint64 elapsed = exportTimer.elapsed();
        if (ok) {
            logInfo(QStringLiteral("IO"), tr("导出成功：%1（耗时 %2 ms）").arg(path).arg(elapsed));
            platform::AppSettings::instance().setLastOpenDirectory(QFileInfo(path).absolutePath());
            if (q->statusBar()) {
                q->statusBar()->showMessage(tr("导出成功：%1").arg(QFileInfo(path).fileName()), 4000);
            }
            QMessageBox::information(q, tr("导出完成"), tr("已成功导出到：\n%1").arg(path));
        } else if (cancelRequested) {
            logInfo(QStringLiteral("IO"), tr("导出已取消：%1").arg(path));
            if (q->statusBar()) {
                q->statusBar()->showMessage(tr("导出已取消"), 3000);
            }
        } else {
            const QString err = error.isEmpty() ? tr("未知错误") : error;
            logError(QStringLiteral("IO"), tr("导出失败：%1：%2").arg(path, err));
            QMessageBox::warning(q, tr("导出失败"), err);
        }
    }

    // ------------------------------------------------------------ process menu
    void rebuildProcessMenu()
    {
        if (!processMenu) {
            return;
        }
        processMenu->clear();
        const QList<algo::AlgorithmSpec> specs = algo::AlgorithmRegistry::instance().specifications();
        if (specs.isEmpty()) {
            QAction* empty = processMenu->addAction(tr("尚无可用算法"));
            empty->setEnabled(false);
            return;
        }
        QMap<QString, QList<algo::AlgorithmSpec>> grouped;
        QStringList order = {QStringLiteral("normals"), QStringLiteral("filter"),
                             QStringLiteral("segmentation"), QStringLiteral("registration")};
        for (const auto& spec : specs) {
            const QString cat = spec.category.isEmpty() ? QStringLiteral("other") : spec.category;
            if (!order.contains(cat)) {
                order << cat;
            }
            grouped[cat].append(spec);
        }
        for (const QString& cat : order) {
            if (!grouped.contains(cat)) {
                continue;
            }
            QMenu* sub = processMenu->addMenu(ui::categoryDisplayName(cat));
            for (const auto& spec : grouped.value(cat)) {
                QAction* action = sub->addAction(spec.name);
                action->setToolTip(spec.description);
                connect(action, &QAction::triggered, q, [this, id = spec.id]() {
                    if (inspectorPanel) {
                        inspectorPanel->selectAlgorithm(id);
                    }
                });
            }
        }
    }

    // ------------------------------------------------------------ settings
    void saveSettings()
    {
        auto& settings = platform::AppSettings::instance();
        settings.setValue(QStringLiteral("windowGeometry"), q->saveGeometry());
        settings.setValue(QStringLiteral("windowState"), q->saveState());
        if (hSplitter) {
            settings.setValue(QStringLiteral("splitterMain"), hSplitter->saveState());
        }
        if (vSplitter) {
            settings.setValue(QStringLiteral("splitterVertical"), vSplitter->saveState());
        }
        settings.sync();
    }
};

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
    , d(std::make_unique<Private>())
{
    d->q = this;
    ui::ensureUiResources();
    setObjectName(QStringLiteral("mainWindow"));
    setAcceptDrops(true);
    setMinimumSize(1100, 700);
    setWindowTitle(QStringLiteral("PCViewer"));

    d->darkMode = platform::AppSettings::instance().darkTheme();
    platform::ThemeManager::instance().applyTheme(
        d->darkMode ? platform::ThemeMode::Dark : platform::ThemeMode::Light,
        qobject_cast<QApplication*>(QCoreApplication::instance()));

    d->document = new Document(this);
    d->runner = new algo::AlgorithmRunner(this);

    // Central layout: horizontal splitter (scene | viewport | inspector) above log panel.
    d->vSplitter = new QSplitter(Qt::Vertical, this);
    d->vSplitter->setObjectName(QStringLiteral("verticalSplitter"));
    d->vSplitter->setChildrenCollapsible(false);
    d->hSplitter = new QSplitter(Qt::Horizontal, d->vSplitter);
    d->hSplitter->setObjectName(QStringLiteral("mainSplitter"));
    d->hSplitter->setChildrenCollapsible(false);

    d->scenePanel = new ui::ScenePanel(d->hSplitter);
    d->viewport = new render::ViewportWidget(d->hSplitter);
    d->viewport->setObjectName(QStringLiteral("viewportWidget"));
    d->inspectorPanel = new ui::InspectorPanel(d->hSplitter);
    d->hSplitter->addWidget(d->scenePanel);
    d->hSplitter->addWidget(d->viewport);
    d->hSplitter->addWidget(d->inspectorPanel);
    d->hSplitter->setStretchFactor(0, 0);
    d->hSplitter->setStretchFactor(1, 1);
    d->hSplitter->setStretchFactor(2, 0);
    d->hSplitter->setCollapsible(0, false);
    d->hSplitter->setCollapsible(1, false);
    d->hSplitter->setCollapsible(2, false);

    d->logPanel = new ui::LogPanel(d->vSplitter);
    d->vSplitter->addWidget(d->hSplitter);
    d->vSplitter->addWidget(d->logPanel);
    d->vSplitter->setStretchFactor(0, 1);
    d->vSplitter->setStretchFactor(1, 0);
    d->vSplitter->setCollapsible(0, false);
    d->vSplitter->setCollapsible(1, false);
    setCentralWidget(d->vSplitter);

    d->scenePanel->setDocument(d->document);
    d->inspectorPanel->setDocument(d->document);
    d->inspectorPanel->setRunner(d->runner);
    d->viewport->setDocument(d->document);
    d->viewport->setTheme(d->darkMode);

    // ---- Status bar ----
    QStatusBar* sb = statusBar();
    sb->setObjectName(QStringLiteral("mainStatusBar"));
    sb->setSizeGripEnabled(false);
    d->statusLayerLabel = new QLabel(tr("无激活图层"), sb);
    d->statusLayerLabel->setObjectName(QStringLiteral("statusLayerLabel"));
    d->statusCountsLabel = new QLabel(QString(), sb);
    d->statusCountsLabel->setObjectName(QStringLiteral("statusCountsLabel"));
    sb->addWidget(d->statusLayerLabel);
    sb->addWidget(d->statusCountsLabel);
    d->statusCoordsLabel = new QLabel(tr("X —  Y —  Z —"), sb);
    d->statusCoordsLabel->setObjectName(QStringLiteral("statusCoordsLabel"));
    sb->addPermanentWidget(d->statusCoordsLabel);
    d->statusToolLabel = new QLabel(tr("工具：浏览"), sb);
    d->statusToolLabel->setObjectName(QStringLiteral("statusToolLabel"));
    sb->addPermanentWidget(d->statusToolLabel);
    d->statusViewLabel = new QLabel(tr("投影：透视"), sb);
    d->statusViewLabel->setObjectName(QStringLiteral("statusViewLabel"));
    sb->addPermanentWidget(d->statusViewLabel);
    d->statusTaskLabel = new QLabel(sb);
    d->statusTaskLabel->setObjectName(QStringLiteral("statusTaskLabel"));
    d->statusTaskLabel->setVisible(false);
    sb->addPermanentWidget(d->statusTaskLabel);
    d->statusProgress = new QProgressBar(sb);
    d->statusProgress->setObjectName(QStringLiteral("statusProgress"));
    d->statusProgress->setRange(0, 100);
    d->statusProgress->setValue(0);
    d->statusProgress->setTextVisible(false);
    d->statusProgress->setFixedWidth(120);
    d->statusProgress->setFixedHeight(12);
    d->statusProgress->setVisible(false);
    sb->addPermanentWidget(d->statusProgress);

    // ---- Actions ----
    d->actOpen = d->makeAction(tr("打开…"), QStringLiteral("open"), QKeySequence::Open);
    d->actOpen->setToolTip(tr("打开点云文件 (Ctrl+O)"));
    d->actExport = d->makeAction(tr("导出当前图层…"), QStringLiteral("export"),
                                 QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_E));
    d->actExport->setToolTip(tr("导出当前激活图层 (Ctrl+Shift+E)"));
    d->actQuit = d->makeAction(tr("退出"), QString(), QKeySequence::Quit);

    d->actUndo = d->makeAction(tr("撤销"), QStringLiteral("undo"), QKeySequence::Undo);
    d->actRedo = d->makeAction(tr("重做"), QStringLiteral("redo"));
    d->actRedo->setShortcuts({QKeySequence(Qt::CTRL | Qt::Key_Y),
                              QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_Z)});
    d->actUndo->setEnabled(false);
    d->actRedo->setEnabled(false);

    d->actRemoveSelected = d->makeAction(tr("移除选中点"), QStringLiteral("delete"));
    d->actRemoveSelected->setShortcut(QKeySequence(Qt::Key_Delete));
    d->actRemoveSelected->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    d->actRemoveSelected->setToolTip(tr("移除当前图层中选中的点 (Delete)"));
    d->actClearSelection = d->makeAction(tr("清除选择"));
    d->actClearSelection->setShortcut(QKeySequence(Qt::Key_Escape));
    d->actClearSelection->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    d->actClearSelection->setToolTip(tr("清除选择 / 取消裁剪 (Esc)"));
    d->actFitAll = d->makeAction(tr("适应全部"), QStringLiteral("fit"));
    d->actFitAll->setShortcut(QKeySequence(Qt::Key_F));
    d->actFitAll->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    d->actFitAll->setToolTip(tr("适应全部图层 (F)"));
    d->actFitSelection = d->makeAction(tr("适应选中"));
    d->actFitSelection->setShortcut(QKeySequence(Qt::Key_F, Qt::ShiftModifier));
    d->actFitSelection->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    d->actFitSelection->setToolTip(tr("适应选中点 (Shift+F)"));

    d->actOrtho = d->makeAction(tr("正交投影"));
    d->actOrtho->setCheckable(true);
    d->actOrtho->setChecked(d->viewport->isOrthographic());
    d->actOrtho->setToolTip(tr("在正交与透视投影之间切换"));
    d->actTheme = d->makeAction(tr("浅色主题"), QStringLiteral("theme"));
    d->actTheme->setCheckable(true);
    d->actTheme->setChecked(!d->darkMode);
    d->actTheme->setToolTip(tr("切换深色/浅色主题"));
    d->actResetLayout = d->makeAction(tr("重置布局"), QStringLiteral("reset"));
    d->actResetLayout->setToolTip(tr("恢复默认面板尺寸并显示所有面板"));
    d->actShortcuts = d->makeAction(tr("快捷键与操作说明"));
    d->actAbout = d->makeAction(tr("关于 PCViewer"));

    // ---- Top bar + menus ----
    d->topBar = new QWidget(this);
    d->topBar->setObjectName(QStringLiteral("appTopBar"));
    d->topBar->setProperty("topBar", true);
    d->topBar->setFixedHeight(48);
    auto* topLayout = new QHBoxLayout(d->topBar);
    topLayout->setContentsMargins(12, 0, 12, 0);
    topLayout->setSpacing(4);

    auto* brand = new QLabel(QStringLiteral("PCViewer"), d->topBar);
    brand->setObjectName(QStringLiteral("brandLabel"));
    brand->setProperty("role", QStringLiteral("title"));
    topLayout->addWidget(brand);
    topLayout->addSpacing(8);

    d->inlineMenuBar = new QMenuBar(d->topBar);
    d->inlineMenuBar->setObjectName(QStringLiteral("inlineMenuBar"));
    d->inlineMenuBar->setNativeMenuBar(false);
    d->inlineMenuBar->setSizePolicy(QSizePolicy::Minimum, QSizePolicy::Fixed);
    d->inlineMenuBar->setStyleSheet(QStringLiteral(
        "QMenuBar { background: transparent; border: none; padding: 0; }"
        "QMenuBar::item { padding: 6px 10px; }"));
    topLayout->addWidget(d->inlineMenuBar, 0, Qt::AlignVCenter);

    QMenu* fileMenu = d->inlineMenuBar->addMenu(tr("文件"));
    fileMenu->addAction(d->actOpen);
    fileMenu->addAction(d->actExport);
    fileMenu->addSeparator();
    fileMenu->addAction(d->actQuit);

    QMenu* editMenu = d->inlineMenuBar->addMenu(tr("编辑"));
    editMenu->addAction(d->actUndo);
    editMenu->addAction(d->actRedo);
    editMenu->addSeparator();
    editMenu->addAction(d->actRemoveSelected);
    editMenu->addAction(d->actClearSelection);

    QMenu* viewMenu = d->inlineMenuBar->addMenu(tr("视图"));
    QMenu* presetMenu = viewMenu->addMenu(tr("视角预设"));
    const struct {
        render::ViewportWidget::ViewPreset preset;
        const char* label;
    } presets[] = {
        {render::ViewportWidget::ViewPreset::Top, QT_TR_NOOP("顶视图")},
        {render::ViewportWidget::ViewPreset::Bottom, QT_TR_NOOP("底视图")},
        {render::ViewportWidget::ViewPreset::Front, QT_TR_NOOP("前视图")},
        {render::ViewportWidget::ViewPreset::Back, QT_TR_NOOP("后视图")},
        {render::ViewportWidget::ViewPreset::Left, QT_TR_NOOP("左视图")},
        {render::ViewportWidget::ViewPreset::Right, QT_TR_NOOP("右视图")},
        {render::ViewportWidget::ViewPreset::Iso, QT_TR_NOOP("等轴视图")},
    };
    for (const auto& entry : presets) {
        const QString label = tr(entry.label);
        QAction* action = presetMenu->addAction(label);
        connect(action, &QAction::triggered, this, [this, preset = entry.preset, label]() {
            if (d->viewport) {
                d->viewport->setViewPreset(preset);
            }
            platform::logDebug(QStringLiteral("视图"), tr("切换视角：%1").arg(label));
        });
    }
    viewMenu->addSeparator();
    viewMenu->addAction(d->actOrtho);
    viewMenu->addAction(d->actFitAll);
    viewMenu->addAction(d->actFitSelection);
    viewMenu->addSeparator();
    viewMenu->addAction(d->actTheme);
    viewMenu->addSeparator();
    d->actScenePanel = viewMenu->addAction(tr("场景面板"));
    d->actScenePanel->setCheckable(true);
    d->actScenePanel->setChecked(true);
    d->actInspectorPanel = viewMenu->addAction(tr("检查器面板"));
    d->actInspectorPanel->setCheckable(true);
    d->actInspectorPanel->setChecked(true);
    d->actLogPanel = viewMenu->addAction(tr("日志面板"));
    d->actLogPanel->setCheckable(true);
    d->actLogPanel->setChecked(true);
    viewMenu->addSeparator();
    viewMenu->addAction(d->actResetLayout);

    d->processMenu = d->inlineMenuBar->addMenu(tr("处理"));
    d->processMenu->setObjectName(QStringLiteral("processMenu"));
    connect(d->processMenu, &QMenu::aboutToShow, this, [this]() { d->rebuildProcessMenu(); });
    d->rebuildProcessMenu();

    QMenu* helpMenu = d->inlineMenuBar->addMenu(tr("帮助"));
    helpMenu->addAction(d->actShortcuts);
    helpMenu->addAction(d->actAbout);

    topLayout->addStretch(1);

    auto addQuickButton = [&](QAction* action, const QString& objectName) {
        auto* button = new QToolButton(d->topBar);
        button->setObjectName(objectName);
        button->setDefaultAction(action);
        button->setToolButtonStyle(Qt::ToolButtonIconOnly);
        button->setIconSize(QSize(18, 18));
        button->setFixedSize(34, 34);
        button->setCursor(Qt::PointingHandCursor);
        topLayout->addWidget(button);
        return button;
    };
    addQuickButton(d->actOpen, QStringLiteral("quickOpenButton"));
    addQuickButton(d->actExport, QStringLiteral("quickExportButton"));
    addQuickButton(d->actUndo, QStringLiteral("quickUndoButton"));
    addQuickButton(d->actRedo, QStringLiteral("quickRedoButton"));
    topLayout->addSpacing(6);
    addQuickButton(d->actTheme, QStringLiteral("quickThemeButton"));
    addQuickButton(d->actResetLayout, QStringLiteral("quickResetButton"));
    setMenuWidget(d->topBar);

    // Single-key shortcuts only fire while the viewport (or its child) has focus.
    d->viewport->addAction(d->actRemoveSelected);
    d->viewport->addAction(d->actClearSelection);
    d->viewport->addAction(d->actFitAll);
    d->viewport->addAction(d->actFitSelection);

    // ---- Restore window geometry / splitter layout ----
    auto& settings = platform::AppSettings::instance();
    const QByteArray geometry = settings.value(QStringLiteral("windowGeometry")).toByteArray();
    bool geometryRestored = false;
    if (!geometry.isEmpty()) {
        geometryRestored = restoreGeometry(geometry);
    }
    if (!geometryRestored) {
        resize(1440, 900);
        QScreen* scr = screen() ? screen() : QGuiApplication::primaryScreen();
        if (scr) {
            const QRect avail = scr->availableGeometry();
            move(avail.center() - rect().center());
        }
    }
    const QByteArray windowState = settings.value(QStringLiteral("windowState")).toByteArray();
    if (!windowState.isEmpty()) {
        restoreState(windowState);
    }
    const QByteArray mainState = settings.value(QStringLiteral("splitterMain")).toByteArray();
    if (!mainState.isEmpty()) {
        d->restoredMain = d->hSplitter->restoreState(mainState);
    }
    const QByteArray verticalState = settings.value(QStringLiteral("splitterVertical")).toByteArray();
    if (!verticalState.isEmpty()) {
        d->restoredVertical = d->vSplitter->restoreState(verticalState);
    }
    d->hSplitter->setSizes({272, 900, 336});
    d->vSplitter->setSizes({680, 150});

    // ---- Action wiring ----
    connect(d->actOpen, &QAction::triggered, this, [this]() { openFileInteractive(); });
    connect(d->actExport, &QAction::triggered, this, [this]() { exportActiveLayer(); });
    connect(d->actQuit, &QAction::triggered, this, [this]() { close(); });
    connect(d->actUndo, &QAction::triggered, this, [this]() { d->onUndo(); });
    connect(d->actRedo, &QAction::triggered, this, [this]() { d->onRedo(); });
    connect(d->actRemoveSelected, &QAction::triggered, this, [this]() { d->onRemoveSelected(); });
    connect(d->actClearSelection, &QAction::triggered, this, [this]() { d->onClearSelectionAction(); });
    connect(d->actOrtho, &QAction::toggled, this, [this](bool checked) {
        if (d->viewport) {
            d->viewport->setOrthographic(checked);
        }
        d->updateViewStatus();
    });
    connect(d->actFitAll, &QAction::triggered, this, [this]() {
        if (d->viewport) {
            d->viewport->fitAll();
        }
    });
    connect(d->actFitSelection, &QAction::triggered, this, [this]() {
        if (d->viewport) {
            d->viewport->fitSelection();
        }
    });
    connect(d->actTheme, &QAction::toggled, this, [this](bool checked) { d->onThemeActionToggled(checked); });
    connect(d->actResetLayout, &QAction::triggered, this, [this]() { resetLayout(); });
    connect(d->actShortcuts, &QAction::triggered, this, [this]() {
        ui::ShortcutsDialog dlg(this);
        dlg.exec();
    });
    connect(d->actAbout, &QAction::triggered, this, [this]() {
        ui::AboutDialog dlg(this);
        dlg.exec();
    });
    connect(d->actScenePanel, &QAction::toggled, this, [this](bool checked) { d->onScenePanelToggled(checked); });
    connect(d->actInspectorPanel, &QAction::toggled, this, [this](bool checked) { d->onInspectorPanelToggled(checked); });
    connect(d->actLogPanel, &QAction::toggled, this, [this](bool checked) { d->onLogPanelToggled(checked); });

    // ---- Document / undo stack wiring ----
    QUndoStack* stack = d->document->undoStack();
    if (stack) {
        connect(stack, &QUndoStack::canUndoChanged, this, [this](bool can) {
            if (d->actUndo) {
                d->actUndo->setEnabled(can);
            }
        });
        connect(stack, &QUndoStack::canRedoChanged, this, [this](bool can) {
            if (d->actRedo) {
                d->actRedo->setEnabled(can);
            }
        });
        connect(stack, &QUndoStack::undoTextChanged, this, [this](const QString& text) {
            if (d->actUndo) {
                d->actUndo->setToolTip(text.isEmpty() ? tr("撤销 (Ctrl+Z)") : tr("撤销：%1 (Ctrl+Z)").arg(text));
            }
        });
        connect(stack, &QUndoStack::redoTextChanged, this, [this](const QString& text) {
            if (d->actRedo) {
                d->actRedo->setToolTip(text.isEmpty() ? tr("重做 (Ctrl+Y)") : tr("重做：%1 (Ctrl+Y)").arg(text));
            }
        });
    }
    connect(d->document, &Document::layerAdded, this, [this](LayerId) { d->updateStatusBar(true); });
    connect(d->document, &Document::layerRemoved, this, [this](LayerId) { d->updateStatusBar(true); });
    connect(d->document, &Document::activeLayerChanged, this, [this](LayerId) { d->updateStatusBar(true); });
    connect(d->document, &Document::selectionChanged, this, [this](LayerId) { d->updateStatusBar(true); });
    connect(d->document, &Document::layerChanged, this, [this](LayerId id, LayerChangeFlags flags) {
        if (!d->document) {
            return;
        }
        const bool isActive = (id == d->document->activeLayerId());
        if (isActive) {
            if (flags.testFlag(LayerChange::Visibility) || flags.testFlag(LayerChange::Geometry)
                || flags.testFlag(LayerChange::Selection)) {
                d->updateStatusBar(true);
            } else if (flags.testFlag(LayerChange::Metadata)) {
                d->updateStatusBar(false);
            }
        } else if (flags.testFlag(LayerChange::Visibility) || flags.testFlag(LayerChange::Geometry)) {
            d->updateStatusBar(true);
        }
    });

    // ---- Viewport wiring ----
    connect(d->viewport, &render::ViewportWidget::toolChanged, this,
            [this](render::ViewportWidget::Tool tool) {
                d->updateToolStatus(tool);
                platform::logDebug(QStringLiteral("视口"), tr("切换工具：%1").arg(toolDisplayName(tool)));
            });
    connect(d->viewport, &render::ViewportWidget::cursorWorldPositionChanged, this,
            [this](bool valid, double x, double y, double z, LayerId, qint64) {
                if (!d->statusCoordsLabel) {
                    return;
                }
                if (valid) {
                    d->statusCoordsLabel->setText(tr("X %1  Y %2  Z %3")
                                                      .arg(ui::formatCoord(x, 3), ui::formatCoord(y, 3),
                                                           ui::formatCoord(z, 3)));
                } else {
                    d->statusCoordsLabel->setText(tr("X —  Y —  Z —"));
                }
            });
    connect(d->viewport, &render::ViewportWidget::cropRegionChanged, this,
            [this](const Bounds&, qint64 insideCount, qint64 totalCount) {
                if (statusBar()) {
                    statusBar()->showMessage(tr("裁剪区域：内部 %1 / 总 %2 点").arg(insideCount).arg(totalCount),
                                             4000);
                }
            });
    connect(d->viewport, &render::ViewportWidget::cameraChanged, this, [this]() { d->updateViewStatus(); });

    // ---- Panels wiring ----
    connect(d->scenePanel, &ui::ScenePanel::exportLayerRequested, this,
            [this](LayerId id) { d->exportLayerFor(id); });
    connect(d->scenePanel, &ui::ScenePanel::fitLayerRequested, this, [this](LayerId id) {
        if (d->viewport) {
            d->viewport->fitLayer(id);
        }
    });
    connect(d->scenePanel, &ui::ScenePanel::openFileRequested, this, [this]() { openFileInteractive(); });
    connect(d->logPanel, &ui::LogPanel::collapseRequested, this, [this]() {
        if (d->actLogPanel) {
            d->actLogPanel->setChecked(false);
        } else {
            d->showLogPanel(false);
        }
    });
    connect(d->logPanel, &ui::LogPanel::cancelTaskRequested, this, [this]() {
        if (d->runner) {
            platform::logInfo(QStringLiteral("任务"), tr("请求取消当前任务"));
            d->runner->cancelCurrent();
        }
    });

    // ---- Algorithm runner wiring (task status row + status bar + log panel) ----
    connect(d->runner, &algo::AlgorithmRunner::taskStarted, this,
            [this](quint64 taskId, const QString& algorithmId) {
                d->currentTaskId = taskId;
                const algo::AlgorithmSpec* spec = algo::AlgorithmRegistry::instance().specification(algorithmId);
                d->currentTaskName = (spec && !spec->name.isEmpty()) ? spec->name : algorithmId;
                d->updateTaskStatus(true, d->currentTaskName, 0.0f, tr("准备中"));
            });
    connect(d->runner, &algo::AlgorithmRunner::progress, this,
            [this](quint64 taskId, float fraction, const QString& stage) {
                if (taskId != d->currentTaskId) {
                    return;
                }
                d->updateTaskStatus(true, d->currentTaskName, fraction, stage);
            });
    auto finishTask = [this]() { d->updateTaskStatus(false, QString(), 0.0f, QString()); };
    connect(d->runner, &algo::AlgorithmRunner::taskFinished, this,
            [finishTask](quint64, const QString&, const algo::AlgorithmRequest&, const algo::AlgorithmOutput&) {
                finishTask();
            });
    connect(d->runner, &algo::AlgorithmRunner::taskFailed, this,
            [finishTask](quint64, const QString&, const algo::AlgorithmRequest&, const QString&) { finishTask(); });
    connect(d->runner, &algo::AlgorithmRunner::taskCanceled, this,
            [finishTask](quint64, const QString&) { finishTask(); });
    connect(d->runner, &algo::AlgorithmRunner::busyChanged, this, [this, finishTask](bool busy) {
        if (!busy && d->currentTaskId == 0) {
            finishTask();
        }
    });

    // ---- Logger / theme wiring ----
    connect(&platform::Logger::instance(), &platform::Logger::entryLogged, this,
            [this](const platform::LogEntry& entry) {
                if (entry.level == platform::LogLevel::Error) {
                    d->expandLogPanelOnError();
                }
            });
    connect(&platform::ThemeManager::instance(), &platform::ThemeManager::themeChanged, this,
            [this](platform::ThemeMode mode) { d->onThemeChanged(mode); });

    d->themeInitialized = true;
    d->updateStatusBar(true);
    d->updateToolStatus(d->viewport->tool());
    d->updateViewStatus();
}

MainWindow::~MainWindow()
{
    d->closing = true;
    d->cancelAndWaitThreads();
    if (d->runner && d->runner->isBusy()) {
        d->runner->cancelCurrent();
    }
}

Document* MainWindow::document() const
{
    return d->document;
}

render::ViewportWidget* MainWindow::viewport() const
{
    return d->viewport;
}

algo::AlgorithmRunner* MainWindow::algorithmRunner() const
{
    return d->runner;
}

ui::ScenePanel* MainWindow::scenePanel() const
{
    return d->scenePanel;
}

ui::InspectorPanel* MainWindow::inspectorPanel() const
{
    return d->inspectorPanel;
}

ui::LogPanel* MainWindow::logPanel() const
{
    return d->logPanel;
}

void MainWindow::openFileInteractive()
{
    if (d->ioBusy()) {
        d->notifyIoBusy();
        return;
    }
    QString dir = platform::AppSettings::instance().lastOpenDirectory();
    if (dir.isEmpty()) {
        dir = QDir::homePath();
    }
    const QString filters = io::importNameFilters().join(QStringLiteral(";;"));
    const QString path = QFileDialog::getOpenFileName(this, tr("打开点云文件"), dir, filters);
    if (path.isEmpty()) {
        return;
    }
    openFile(path);
}

void MainWindow::openFile(const QString& path)
{
    if (path.isEmpty()) {
        return;
    }
    if (d->ioBusy()) {
        d->notifyIoBusy();
        return;
    }
    const QFileInfo fi(path);
    if (!fi.exists() || !fi.isFile()) {
        const QString error = tr("文件不存在：%1").arg(path);
        d->logError(QStringLiteral("IO"), error);
        QMessageBox::warning(this, tr("打开失败"), error);
        return;
    }
    platform::AppSettings::instance().setLastOpenDirectory(fi.absolutePath());

    io::LoadOptions options;
    const io::FileFormat format = io::formatFromPath(path);
    if (format == io::FileFormat::Csv || format == io::FileFormat::Xyz) {
        QString previewError;
        const io::CsvPreview preview = io::CloudIO::previewCsv(path, &previewError);
        if (previewError.isEmpty()) {
            ui::CsvMappingDialog dialog(preview, this);
            if (dialog.exec() != QDialog::Accepted) {
                d->logInfo(QStringLiteral("IO"), tr("已取消打开：%1").arg(fi.fileName()));
                return;
            }
            options.csv = dialog.mapping();
        } else {
            d->logWarning(QStringLiteral("IO"),
                          tr("CSV/文本预览失败，将尝试自动识别列：%1").arg(previewError));
        }
    }
    d->startLoadTask(path, options);
}

void MainWindow::exportActiveLayer()
{
    if (d->ioBusy()) {
        d->notifyIoBusy();
        return;
    }
    if (!d->document) {
        return;
    }
    const LayerId activeId = d->document->activeLayerId();
    const Layer* layer = d->document->layer(activeId);
    if (!layer || !layer->data) {
        d->logWarning(QStringLiteral("IO"), tr("导出失败：当前没有激活图层。"));
        QMessageBox::information(this, tr("导出"), tr("当前没有激活图层，无法导出。"));
        return;
    }
    const PointCloudData::Ptr snapshot = layer->data;
    const QString layerName = layer->name;

    QString dir = platform::AppSettings::instance().lastOpenDirectory();
    if (dir.isEmpty()) {
        dir = QDir::homePath();
    }
    QStringList filters = io::exportNameFilters();
    if (filters.isEmpty()) {
        filters << tr("PCD 点云 (*.pcd)");
    }
    QString preferred = filters.first();
    for (const QString& filter : filters) {
        if (extensionFromFilter(filter) == QLatin1String("pcd")) {
            preferred = filter;
            break;
        }
    }
    QString ext = extensionFromFilter(preferred);
    if (ext.isEmpty()) {
        ext = QStringLiteral("pcd");
    }

    QFileDialog dialog(this, tr("导出当前图层"), dir);
    dialog.setObjectName(QStringLiteral("exportFileDialog"));
    dialog.setAcceptMode(QFileDialog::AcceptSave);
    dialog.setFileMode(QFileDialog::AnyFile);
    dialog.setNameFilters(filters);
    dialog.selectNameFilter(preferred);
    dialog.setDefaultSuffix(ext);
    const QString safeName = sanitizeFileName(layerName);
    dialog.selectFile(QDir(dir).filePath(QStringLiteral("%1.%2").arg(safeName, ext)));
    connect(&dialog, &QFileDialog::filterSelected, &dialog, [&dialog](const QString& filter) {
        const QString newExt = extensionFromFilter(filter);
        if (!newExt.isEmpty()) {
            dialog.setDefaultSuffix(newExt);
        }
    });
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    QString path = dialog.selectedFiles().value(0);
    if (path.isEmpty()) {
        return;
    }
    if (QFileInfo(path).suffix().isEmpty()) {
        const QString suffix = extensionFromFilter(dialog.selectedNameFilter());
        path += QLatin1Char('.') + (suffix.isEmpty() ? ext : suffix);
    }
    d->startExportTask(path, snapshot, layerName);
}

void MainWindow::resetLayout()
{
    d->setAllPanelsVisible();
    d->applyDefaultSplitterSizes();
    QTimer::singleShot(0, this, [this]() { d->applyDefaultSplitterSizes(); });
    d->logInfo(QStringLiteral("界面"), tr("已重置界面布局"));
}

void MainWindow::closeEvent(QCloseEvent* event)
{
    d->closing = true;
    if (d->runner && d->runner->isBusy()) {
        d->runner->cancelCurrent();
    }
    d->cancelAndWaitThreads();
    d->saveSettings();
    event->accept();
}

void MainWindow::showEvent(QShowEvent* event)
{
    QMainWindow::showEvent(event);
    if (d->firstShow) {
        d->firstShow = false;
        d->closing = false;
        if (!d->restoredMain) {
            d->applyDefaultMainSizes();
        }
        if (!d->restoredVertical) {
            d->applyDefaultVerticalSizes();
        }
        QTimer::singleShot(0, this, [this]() {
            if (!d->restoredMain) {
                d->applyDefaultMainSizes();
                d->restoredMain = true;
            }
            if (!d->restoredVertical) {
                d->applyDefaultVerticalSizes();
                d->restoredVertical = true;
            }
        });
        if (d->viewport) {
            d->viewport->setFocus(Qt::OtherFocusReason);
        }
    }
}

void MainWindow::dragEnterEvent(QDragEnterEvent* event)
{
    if (event->mimeData() && event->mimeData()->hasUrls()) {
        for (const QUrl& url : event->mimeData()->urls()) {
            if (url.isLocalFile()) {
                event->acceptProposedAction();
                return;
            }
        }
    }
    event->ignore();
}

void MainWindow::dropEvent(QDropEvent* event)
{
    if (event->mimeData() && event->mimeData()->hasUrls()) {
        for (const QUrl& url : event->mimeData()->urls()) {
            if (!url.isLocalFile()) {
                continue;
            }
            const QString path = url.toLocalFile();
            if (QFileInfo(path).isFile()) {
                event->acceptProposedAction();
                openFile(path);
                return;
            }
        }
    }
    event->ignore();
}

} // namespace pcv
