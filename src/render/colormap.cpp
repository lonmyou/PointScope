#include "colormap.h"

#include <algorithm>
#include <vector>

namespace pcv::render::detail {

namespace {

struct Stop {
    double t;
    Rgb8 c;
};

Rgb8 lerpRgb(const Rgb8& a, const Rgb8& b, double f)
{
    f = std::clamp(f, 0.0, 1.0);
    auto ch = [f](quint8 x, quint8 y) {
        const double v = static_cast<double>(x) + (static_cast<double>(y) - static_cast<double>(x)) * f;
        return static_cast<quint8>(std::clamp(std::lround(v), 0l, 255l));
    };
    return {ch(a.r, b.r), ch(a.g, b.g), ch(a.b, b.b)};
}

std::array<Rgb8, kLutSize> buildFromStops(const std::vector<Stop>& stops)
{
    std::array<Rgb8, kLutSize> lut{};
    if (stops.empty()) {
        return lut;
    }
    for (int i = 0; i < kLutSize; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(kLutSize - 1);
        if (t <= stops.front().t) {
            lut[static_cast<size_t>(i)] = stops.front().c;
            continue;
        }
        if (t >= stops.back().t) {
            lut[static_cast<size_t>(i)] = stops.back().c;
            continue;
        }
        size_t seg = 0;
        while (seg + 2 < stops.size() && t > stops[seg + 1].t) {
            ++seg;
        }
        const Stop& a = stops[seg];
        const Stop& b = stops[seg + 1];
        const double span = b.t - a.t;
        const double f = span > 1e-12 ? (t - a.t) / span : 0.0;
        lut[static_cast<size_t>(i)] = lerpRgb(a.c, b.c, f);
    }
    return lut;
}

std::array<Rgb8, kLutSize> buildTurbo()
{
    std::array<Rgb8, kLutSize> lut{};
    for (int i = 0; i < kLutSize; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(kLutSize - 1);
        const double t2 = t * t;
        const double t3 = t2 * t;
        const double t4 = t2 * t2;
        const double t5 = t4 * t;
        double r = 0.13572138 + 4.61539260 * t - 42.66032258 * t2 + 132.13108234 * t3 -
                   152.94239396 * t4 + 59.28637943 * t5;
        double g = 0.09140261 + 2.19418839 * t + 4.84296658 * t2 - 14.18503333 * t3 +
                   4.27729857 * t4 + 2.82956604 * t5;
        double b = 0.10667330 + 12.64194608 * t - 60.58204836 * t2 + 110.36276771 * t3 -
                   89.90310912 * t4 + 27.34824973 * t5;
        auto to8 = [](double v) {
            return static_cast<quint8>(std::clamp(std::lround(v * 255.0), 0l, 255l));
        };
        lut[static_cast<size_t>(i)] = {to8(r), to8(g), to8(b)};
    }
    return lut;
}

} // namespace

const std::array<Rgb8, kLutSize>& colormapLut(Colormap cmap)
{
    static const std::array<Rgb8, kLutSize> viridis = buildFromStops({
        {0.00, {68, 1, 84}},
        {0.13, {72, 40, 120}},
        {0.25, {62, 74, 137}},
        {0.38, {49, 104, 142}},
        {0.50, {38, 130, 142}},
        {0.63, {31, 158, 137}},
        {0.75, {53, 183, 121}},
        {0.86, {109, 205, 89}},
        {0.94, {180, 222, 44}},
        {1.00, {253, 231, 37}},
    });
    static const std::array<Rgb8, kLutSize> turbo = buildTurbo();
    static const std::array<Rgb8, kLutSize> plasma = buildFromStops({
        {0.00, {13, 8, 135}},
        {0.14, {75, 3, 161}},
        {0.29, {125, 3, 168}},
        {0.43, {168, 34, 150}},
        {0.57, {203, 70, 120}},
        {0.71, {229, 107, 93}},
        {0.82, {248, 148, 65}},
        {0.92, {253, 195, 40}},
        {1.00, {240, 249, 33}},
    });
    static const std::array<Rgb8, kLutSize> thermal = buildFromStops({
        {0.00, {10, 10, 20}},
        {0.14, {60, 15, 90}},
        {0.29, {110, 25, 115}},
        {0.43, {160, 45, 110}},
        {0.57, {205, 80, 70}},
        {0.71, {240, 130, 40}},
        {0.86, {250, 190, 50}},
        {1.00, {252, 240, 180}},
    });
    static const std::array<Rgb8, kLutSize> grayscale = [] {
        std::array<Rgb8, kLutSize> lut{};
        for (int i = 0; i < kLutSize; ++i) {
            const auto v = static_cast<quint8>(std::lround(255.0 * static_cast<double>(i) /
                                                           static_cast<double>(kLutSize - 1)));
            lut[static_cast<size_t>(i)] = {v, v, v};
        }
        return lut;
    }();

    switch (cmap) {
    case Colormap::Viridis:
        return viridis;
    case Colormap::Turbo:
        return turbo;
    case Colormap::Plasma:
        return plasma;
    case Colormap::Thermal:
        return thermal;
    case Colormap::Grayscale:
        return grayscale;
    }
    return viridis;
}

Rgb8 sampleColormap(Colormap cmap, double t)
{
    if (!std::isfinite(t)) {
        t = 0.5;
    }
    t = std::clamp(t, 0.0, 1.0);
    const int idx = std::clamp(static_cast<int>(std::lround(t * (kLutSize - 1))), 0, kLutSize - 1);
    return colormapLut(cmap)[static_cast<size_t>(idx)];
}

const std::array<Rgb8, kLabelPaletteSize>& labelPalette()
{
    static const std::array<Rgb8, kLabelPaletteSize> palette = {{
        {31, 119, 180},  {255, 127, 14},  {44, 160, 44},   {214, 39, 40},   {148, 103, 189},
        {140, 86, 75},   {227, 119, 194}, {127, 127, 127}, {188, 189, 34},  {23, 190, 207},
        {174, 199, 232}, {255, 187, 120}, {152, 223, 138}, {255, 152, 150}, {197, 176, 213},
        {196, 156, 148}, {247, 182, 210}, {199, 199, 199}, {219, 219, 141}, {158, 218, 229},
    }};
    return palette;
}

double normalizeScalar(double value, double minValue, double maxValue)
{
    if (!std::isfinite(value) || !std::isfinite(minValue) || !std::isfinite(maxValue)) {
        return 0.5;
    }
    const double span = maxValue - minValue;
    if (std::abs(span) < 1e-30) {
        return 0.5;
    }
    const double t = (value - minValue) / span;
    return std::clamp(t, 0.0, 1.0);
}

} // namespace pcv::render::detail
