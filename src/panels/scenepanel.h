#pragma once

#include "pcv/core/types.h"

#include <QWidget>
#include <memory>

namespace pcv {
class Document;
}

namespace pcv::ui {

/**
 * Left-hand scene panel listing layers as cards with visibility toggle, colour swatch,
 * name/type/point count, active highlight and a context menu.
 */
class ScenePanel : public QWidget {
    Q_OBJECT
public:
    explicit ScenePanel(QWidget* parent = nullptr);
    ~ScenePanel() override;

    void setDocument(pcv::Document* document);
    pcv::Document* document() const;
    /** Rebuilds the layer card list from the document. */
    void refresh();

signals:
    void exportLayerRequested(pcv::LayerId id);
    void fitLayerRequested(pcv::LayerId id);
    void openFileRequested();

private:
    struct Private;
    std::unique_ptr<Private> d;
};

} // namespace pcv::ui
