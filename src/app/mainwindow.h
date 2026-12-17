#pragma once

#include <QMainWindow>
#include <QString>
#include <memory>

class QCloseEvent;
class QDragEnterEvent;
class QDropEvent;
class QShowEvent;

namespace pcv {
class Document;
}

namespace pcv::algo {
class AlgorithmRunner;
}

namespace pcv::render {
class ViewportWidget;
}

namespace pcv::ui {
class InspectorPanel;
class LogPanel;
class ScenePanel;
} // namespace pcv::ui

namespace pcv {

/**
 * PCViewer main window: custom top bar with menus/quick actions, scene panel, 3D viewport,
 * inspector (properties/processing), collapsible log/task panel and status bar.
 */
class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

    pcv::Document* document() const;
    pcv::render::ViewportWidget* viewport() const;
    pcv::algo::AlgorithmRunner* algorithmRunner() const;
    pcv::ui::ScenePanel* scenePanel() const;
    pcv::ui::InspectorPanel* inspectorPanel() const;
    pcv::ui::LogPanel* logPanel() const;

    /** Opens a point cloud file (CSV/TXT shows the mapping dialog first). */
    void openFile(const QString& path);
    void openFileInteractive();
    /** Exports the currently active layer in a background thread. */
    void exportActiveLayer();
    /** Restores default panel sizes and shows all panels. */
    void resetLayout();

protected:
    void closeEvent(QCloseEvent* event) override;
    void showEvent(QShowEvent* event) override;
    void dragEnterEvent(QDragEnterEvent* event) override;
    void dropEvent(QDropEvent* event) override;

private:
    struct Private;
    std::unique_ptr<Private> d;
};

} // namespace pcv

using MainWindow = pcv::MainWindow;
