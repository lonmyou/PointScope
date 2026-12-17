#pragma once

#include "pcv/core/layer.h"

#include <array>
#include <cmath>
#include <cstdint>

namespace pcv::render::detail {

inline constexpr int kLutSize = 256;
inline constexpr int kLabelPaletteSize = 20;

struct Rgb8 {
    quint8 r = 0;
    quint8 g = 0;
    quint8 b = 0;
};

/** 256-entry lookup table for a colormap. All five colormaps are available. */
const std::array<Rgb8, kLutSize>& colormapLut(Colormap cmap);

/** Samples a colormap at t in [0, 1]. Clamps out-of-range values; non-finite t maps to 0.5. */
Rgb8 sampleColormap(Colormap cmap, double t);

/** 20-color categorical palette used for label coloring, cycled by slot. */
const std::array<Rgb8, kLabelPaletteSize>& labelPalette();

/** Maps a scalar value to t in [0, 1]. Non-finite values and min == max map to 0.5. */
double normalizeScalar(double value, double minValue, double maxValue);

} // namespace pcv::render::detail
