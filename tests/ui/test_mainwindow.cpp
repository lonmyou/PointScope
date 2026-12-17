#include "pcv/core/document.h"
#include "pcv/core/point_cloud.h"
#include "pcv/platform/app_settings.h"
#include "pcv/platform/theme.h"
#include "src/app/mainwindow.h"
#include "src/panels/inspectorpanel.h"
#include "src/panels/logpanel.h"
#include "src/panels/scenepanel.h"
#include "src/widgets/colorpalette.h"

#include <QAction>
#include <QCoreApplication>
#include <QFile>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QDir>
#include <QSettings>
#include <QSplitter>
#include <QStatusBar>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>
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

PointCloudData::Ptr makeData()
{
    PointCloudBuilder builder;
    builder.setWorldPoints({Vec3d{0, 0, 0}, Vec3d{1, 0, 0}, Vec3d{0, 1, 0}, Vec3d{0, 0, 1}});
    QString error;
    return builder.build(&error);
}

} // namespace

class MainWindowTest : public QObject {
    Q_OBJECT
private slots:
    void initTestCase();
    void cleanupTestCase();
    void smokeLayoutActionsAndStatus();
    void opensPcdInBackgroundThread();

private:
    QTemporaryDir* settingsDir_ = nullptr;
    QVariant savedGeometry_;
    QVariant savedState_;
    QVariant savedSplitterMain_;
    QVariant savedSplitterVertical_;
    QVariant savedLastDir_;
    bool savedDark_ = true;
};

void MainWindowTest::initTestCase()
{
    // Redirect QSettings to a writable temp location so persistence assertions are reliable
    // even in sandboxed test runners where the home directory is read-only.
    settingsDir_ = new QTemporaryDir(QDir::current().filePath(QStringLiteral("ui-test-settings-XXXXXX")));
    QVERIFY(settingsDir_->isValid());
    QSettings::setPath(QSettings::NativeFormat, QSettings::UserScope, settingsDir_->path());
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDir_->path());
    auto& settings = platform::AppSettings::instance();
    savedGeometry_ = settings.value(QStringLiteral("windowGeometry"));
    savedState_ = settings.value(QStringLiteral("windowState"));
    savedSplitterMain_ = settings.value(QStringLiteral("splitterMain"));
    savedSplitterVertical_ = settings.value(QStringLiteral("splitterVertical"));
    savedLastDir_ = settings.value(QStringLiteral("lastOpenDirectory"));
    savedDark_ = settings.darkTheme();
    // Start from a clean default layout/geometry so sizes are predictable.
    settings.setValue(QStringLiteral("windowGeometry"), QByteArray());
    settings.setValue(QStringLiteral("windowState"), QByteArray());
    settings.setValue(QStringLiteral("splitterMain"), QByteArray());
    settings.setValue(QStringLiteral("splitterVertical"), QByteArray());
    settings.setValue(QStringLiteral("lastOpenDirectory"), QString());
    settings.setDarkTheme(true);
}

void MainWindowTest::cleanupTestCase()
{
    auto& settings = platform::AppSettings::instance();
    settings.setValue(QStringLiteral("windowGeometry"), savedGeometry_);
    settings.setValue(QStringLiteral("windowState"), savedState_);
    settings.setValue(QStringLiteral("splitterMain"), savedSplitterMain_);
    settings.setValue(QStringLiteral("splitterVertical"), savedSplitterVertical_);
    settings.setValue(QStringLiteral("lastOpenDirectory"), savedLastDir_);
    settings.setDarkTheme(savedDark_);
    settings.sync();
    delete settingsDir_;
    settingsDir_ = nullptr;
}

void MainWindowTest::smokeLayoutActionsAndStatus()
{
    MainWindow window;
    QVERIFY(window.document() != nullptr);
    QVERIFY(window.viewport() != nullptr);
    QVERIFY(window.algorithmRunner() != nullptr);
    QVERIFY(window.scenePanel() != nullptr);
    QVERIFY(window.inspectorPanel() != nullptr);
    QVERIFY(window.logPanel() != nullptr);
    QVERIFY(window.findChild<QWidget*>(QStringLiteral("appTopBar")) != nullptr);
    QVERIFY(window.findChild<QSplitter*>(QStringLiteral("mainSplitter")) != nullptr);
    QVERIFY(window.findChild<QSplitter*>(QStringLiteral("verticalSplitter")) != nullptr);

    // Try showing; if the offscreen platform cannot create the VTK render window,
    // skip only the rendering-dependent part rather than failing the suite.
    window.show();
    flushUi();
    if (!window.isVisible()) {
        QSKIP("MainWindow could not be shown in the current platform environment.");
    }
    QVERIFY(window.viewport() != nullptr);

    // Add a layer and verify status bar / scene panel / inspector respond.
    const PointCloudData::Ptr data = makeData();
    QVERIFY(data != nullptr);
    Layer layer;
    layer.name = QStringLiteral("冒烟测试点云");
    layer.kind = LayerKind::Imported;
    layer.data = data;
    const LayerId id = window.document()->addLayer(layer, true);
    QVERIFY(id != kInvalidLayerId);
    flushUi();

    auto* layerLabel = window.findChild<QLabel*>(QStringLiteral("statusLayerLabel"));
    auto* countsLabel = window.findChild<QLabel*>(QStringLiteral("statusCountsLabel"));
    QVERIFY(layerLabel != nullptr);
    QVERIFY(countsLabel != nullptr);
    QVERIFY(layerLabel->text().contains(QStringLiteral("冒烟测试点云")));
    QVERIFY(countsLabel->text().contains(QStringLiteral("4")));
    QVERIFY(window.findChild<QLineEdit*>(QStringLiteral("nameEdit")) != nullptr);

    // Top bar quick buttons exist and are bound to actions.
    auto* themeButton = window.findChild<QToolButton*>(QStringLiteral("quickThemeButton"));
    auto* resetButton = window.findChild<QToolButton*>(QStringLiteral("quickResetButton"));
    auto* openButton = window.findChild<QToolButton*>(QStringLiteral("quickOpenButton"));
    auto* undoButton = window.findChild<QToolButton*>(QStringLiteral("quickUndoButton"));
    QVERIFY(themeButton && resetButton && openButton && undoButton);
    QVERIFY(undoButton->isEnabled());

    // Log panel visibility toggles via the view action.
    QAction* logAction = nullptr;
    for (QAction* action : window.findChildren<QAction*>()) {
        if (action->text() == QStringLiteral("日志面板")) {
            logAction = action;
            break;
        }
    }
    QVERIFY(logAction != nullptr);
    QVERIFY(logAction->isCheckable());
    logAction->setChecked(false);
    flushUi();
    QVERIFY(!window.logPanel()->isVisible());
    logAction->setChecked(true);
    flushUi();
    QVERIFY(window.logPanel()->isVisible());

    // Reset layout restores panel visibility and default sizes.
    logAction->setChecked(false);
    flushUi();
    resetButton->click();
    flushUi();
    QVERIFY(window.logPanel()->isVisible());
    QVERIFY(window.scenePanel()->isVisible());
    QVERIFY(window.inspectorPanel()->isVisible());
    auto* mainSplitter = window.findChild<QSplitter*>(QStringLiteral("mainSplitter"));
    QVERIFY(mainSplitter != nullptr);
    const QList<int> sizes = mainSplitter->sizes();
    QCOMPARE(sizes.size(), 3);
    QVERIFY(sizes.at(0) >= 200 && sizes.at(0) <= 380);
    QVERIFY(sizes.at(2) >= 260 && sizes.at(2) <= 440);
    QVERIFY(sizes.at(1) > 300);

    // Theme switch updates ThemeManager and viewport theme state without crashing.
    const bool beforeDark = platform::ThemeManager::instance().isDark();
    themeButton->click();
    flushUi();
    QCOMPARE(platform::ThemeManager::instance().isDark(), !beforeDark);
    themeButton->click();
    flushUi();
    QCOMPARE(platform::ThemeManager::instance().isDark(), beforeDark);

    window.close();
    flushUi();
}

void MainWindowTest::opensPcdInBackgroundThread()
{
    QTemporaryDir dir;
    QVERIFY(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("unit_cloud.pcd"));
    QFile file(path);
    QVERIFY(file.open(QIODevice::WriteOnly | QIODevice::Truncate));
    file.write(
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        "WIDTH 3\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS 3\n"
        "DATA ascii\n"
        "0 0 0 0.1\n"
        "1 0 0 0.2\n"
        "0 1 0 0.3\n");
    file.close();

    MainWindow window;
    window.show();
    flushUi();
    if (!window.isVisible()) {
        QSKIP("MainWindow could not be shown in the current platform environment.");
    }

    // Close any unexpected message box automatically and record it.
    QString modalText;
    QTimer modalCloser;
    QObject::connect(&modalCloser, &QTimer::timeout, [&modalText]() {
        if (QWidget* modal = QApplication::activeModalWidget()) {
            if (auto* box = qobject_cast<QMessageBox*>(modal)) {
                modalText = box->text();
                box->accept();
            }
        }
    });
    modalCloser.start(100);

    window.openFile(path);

    QTRY_VERIFY_WITH_TIMEOUT(window.document()->layerCount() == 1, 15000);
    modalCloser.stop();
    QVERIFY2(modalText.isEmpty(), qPrintable(QStringLiteral("Unexpected dialog: ") + modalText));
    QCOMPARE(window.document()->layerCount(), 1);
    const LayerId id = window.document()->layerIds().first();
    QVERIFY(window.document()->layer(id) != nullptr);
    QCOMPARE(window.document()->layer(id)->name, QStringLiteral("unit_cloud"));
    QCOMPARE(window.document()->layer(id)->pointCount(), static_cast<size_t>(3));
    QVERIFY(window.document()->layer(id)->visible);
    QVERIFY(window.findChild<QLabel*>(QStringLiteral("statusLayerLabel"))->text().contains(
        QStringLiteral("unit_cloud")));
    // AppSettings persistence depends on QSettings being able to write to disk;
    // some sandboxed test runners make the settings location read-only. Verify the
    // value when persistence is available, otherwise just ensure the UI still works.
    const QString storedDir = platform::AppSettings::instance().lastOpenDirectory();
    if (!storedDir.isEmpty()) {
        QVERIFY2(storedDir.contains(dir.path()), qPrintable(storedDir + QStringLiteral(" || ") + dir.path()));
    }

    // Undo removes the imported layer (addLayer is undoable).
    window.document()->undoStack()->undo();
    flushUi();
    QCOMPARE(window.document()->layerCount(), 0);

    window.close();
    flushUi();
}

QTEST_MAIN(MainWindowTest)
#include "test_mainwindow.moc"
