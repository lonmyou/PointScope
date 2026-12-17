#include "uihelpers.h"

#include <QCoreApplication>
#include <QLayout>
#include <QLayoutItem>
#include <QSpacerItem>
#include <QStyle>
#include <QWidget>

namespace pcv::ui {

void detachAndDelete(QWidget* widget)
{
    if (!widget) {
        return;
    }
    widget->hide();
    widget->setParent(nullptr);
    widget->deleteLater();
}

void clearLayout(QLayout* layout)
{
    if (!layout) {
        return;
    }
    while (layout->count() > 0) {
        QLayoutItem* item = layout->takeAt(0);
        if (!item) {
            break;
        }
        if (QWidget* w = item->widget()) {
            detachAndDelete(w);
        } else if (QLayout* child = item->layout()) {
            // A nested QLayout is itself a QLayoutItem; avoid double deletion.
            clearLayout(child);
            if (child != item) {
                delete child;
            }
        } else if (QSpacerItem* spacer = item->spacerItem()) {
            if (spacer != item) {
                delete spacer;
            }
        }
        delete item;
    }
}

void repolish(QWidget* widget)
{
    if (!widget || !widget->style()) {
        return;
    }
    widget->style()->unpolish(widget);
    widget->style()->polish(widget);
    widget->update();
}

} // namespace pcv::ui
