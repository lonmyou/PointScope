#pragma once

#include <QIcon>
#include <QString>

namespace pcv::ui {

/** Ensures the compiled icon resource is initialized (safe to call multiple times). */
void ensureUiResources();

/** Returns a theme-aware linear SVG icon from resources/icons (empty QIcon when missing). */
QIcon uiIcon(const QString& name);

} // namespace pcv::ui
