#pragma once

class QLayout;
class QWidget;

namespace pcv::ui {

/**
 * Removes and destroys all items in a layout. Widgets are detached and scheduled for deletion
 * with deleteLater() so it is safe to rebuild a layout from a child widget's own signal handler.
 */
void clearLayout(QLayout* layout);

/** Hides and detaches a widget immediately, then schedules its deletion. */
void detachAndDelete(QWidget* widget);

/** Re-applies the style sheet after a dynamic property changed. */
void repolish(QWidget* widget);

} // namespace pcv::ui
