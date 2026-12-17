#pragma once

#include <QWidget>
#include <memory>

namespace pcv {
class Document;
}

namespace pcv::algo {
class AlgorithmRunner;
}

namespace pcv::ui {

/**
 * Right-hand inspector with two tabs:
 *  - 属性: layer metadata, appearance, colour mode configuration and label/instance list.
 *  - 处理: algorithm list grouped by category, dynamic parameter form, task progress and
 *          result display (including registration preview/apply/cancel).
 */
class InspectorPanel : public QWidget {
    Q_OBJECT
public:
    explicit InspectorPanel(QWidget* parent = nullptr);
    ~InspectorPanel() override;

    void setDocument(pcv::Document* document);
    pcv::Document* document() const;
    void setRunner(pcv::algo::AlgorithmRunner* runner);
    pcv::algo::AlgorithmRunner* runner() const;

    /** Re-reads the algorithm registry and rebuilds the algorithm list when it changed. */
    void reloadAlgorithms();
    void showPropertiesTab();
    void showProcessTab();
    /** Switches to the process tab, selects the algorithm and builds its parameter form. */
    void selectAlgorithm(const QString& algorithmId);
    QString selectedAlgorithm() const;

    /** Refreshes both tabs from the document/theme state. */
    void refresh();

private:
    struct Private;
    std::unique_ptr<Private> d;
};

} // namespace pcv::ui
