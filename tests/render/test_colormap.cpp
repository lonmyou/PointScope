#include "src/render/colormap.h"

#include <QSet>
#include <QtTest>

#include <cmath>
#include <limits>
#include <tuple>

using namespace pcv;
using namespace pcv::render::detail;

namespace {

int luminance(const Rgb8& c)
{
    return static_cast<int>(std::lround(0.2126 * c.r + 0.7152 * c.g + 0.0722 * c.b));
}

} // namespace

class TestColormap : public QObject {
    Q_OBJECT

private slots:
    void lutShapeAndEndpoints();
    void sampleClampAndNonFinite();
    void grayscaleMonotonic();
    void viridisBrightnessMonotonic();
    void labelPaletteUnique();
    void normalizeScalarCases();
};

void TestColormap::lutShapeAndEndpoints()
{
    QCOMPARE(kLutSize, 256);
    QCOMPARE(kLabelPaletteSize, 20);

    const Colormap all[] = {Colormap::Viridis, Colormap::Turbo, Colormap::Plasma,
                            Colormap::Thermal, Colormap::Grayscale};
    for (Colormap cmap : all) {
        const auto& lut = colormapLut(cmap);
        QCOMPARE(static_cast<int>(lut.size()), kLutSize);
        QSet<int> distinct;
        for (const Rgb8& c : lut) {
            distinct.insert((int(c.r) << 16) | (int(c.g) << 8) | int(c.b));
        }
        QVERIFY2(distinct.size() >= 100, qPrintable(QStringLiteral("cmap %1 has only %2 colors")
                                                       .arg(int(cmap))
                                                       .arg(distinct.size())));
    }

    // Piecewise-defined colormaps hit their declared endpoints exactly.
    QCOMPARE(colormapLut(Colormap::Viridis).front().r, quint8(68));
    QCOMPARE(colormapLut(Colormap::Viridis).front().g, quint8(1));
    QCOMPARE(colormapLut(Colormap::Viridis).front().b, quint8(84));
    QCOMPARE(colormapLut(Colormap::Viridis).back().r, quint8(253));
    QCOMPARE(colormapLut(Colormap::Viridis).back().g, quint8(231));
    QCOMPARE(colormapLut(Colormap::Viridis).back().b, quint8(37));

    QCOMPARE(colormapLut(Colormap::Plasma).front().r, quint8(13));
    QCOMPARE(colormapLut(Colormap::Plasma).front().b, quint8(135));
    QCOMPARE(colormapLut(Colormap::Plasma).back().g, quint8(249));

    QCOMPARE(colormapLut(Colormap::Thermal).front().r, quint8(10));
    QCOMPARE(colormapLut(Colormap::Thermal).back().r, quint8(252));

    QCOMPARE(colormapLut(Colormap::Grayscale).front().r, quint8(0));
    QCOMPARE(colormapLut(Colormap::Grayscale).back().r, quint8(255));

    QCOMPARE(colormapLut(Colormap::Turbo).front().r, quint8(35));
    QCOMPARE(colormapLut(Colormap::Turbo).front().g, quint8(23));
    QCOMPARE(colormapLut(Colormap::Turbo).front().b, quint8(27));
}

void TestColormap::sampleClampAndNonFinite()
{
    const Colormap all[] = {Colormap::Viridis, Colormap::Turbo, Colormap::Plasma,
                            Colormap::Thermal, Colormap::Grayscale};
    for (Colormap cmap : all) {
        const auto& lut = colormapLut(cmap);
        const Rgb8 at0 = sampleColormap(cmap, 0.0);
        const Rgb8 atHalf = sampleColormap(cmap, 0.5);
        const Rgb8 at1 = sampleColormap(cmap, 1.0);
        QCOMPARE(at0.r, lut[0].r);
        QCOMPARE(at0.g, lut[0].g);
        QCOMPARE(at0.b, lut[0].b);
        QCOMPARE(atHalf.r, lut[128].r);
        QCOMPARE(atHalf.g, lut[128].g);
        QCOMPARE(atHalf.b, lut[128].b);
        QCOMPARE(at1.r, lut[255].r);
        QCOMPARE(at1.g, lut[255].g);
        QCOMPARE(at1.b, lut[255].b);

        const Rgb8 low = sampleColormap(cmap, -3.5);
        const Rgb8 high = sampleColormap(cmap, 9.0);
        QCOMPARE(low.r, lut[0].r);
        QCOMPARE(high.r, lut[255].r);

        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();
        const Rgb8 fromNan = sampleColormap(cmap, nan);
        const Rgb8 fromInf = sampleColormap(cmap, inf);
        QCOMPARE(fromNan.r, lut[128].r);
        QCOMPARE(fromNan.g, lut[128].g);
        QCOMPARE(fromNan.b, lut[128].b);
        QCOMPARE(fromInf.r, lut[128].r);
    }
}

void TestColormap::grayscaleMonotonic()
{
    const auto& lut = colormapLut(Colormap::Grayscale);
    for (int i = 0; i < kLutSize; ++i) {
        QCOMPARE(lut[static_cast<size_t>(i)].r, lut[static_cast<size_t>(i)].g);
        QCOMPARE(lut[static_cast<size_t>(i)].r, lut[static_cast<size_t>(i)].b);
        if (i > 0) {
            QVERIFY(lut[static_cast<size_t>(i)].r >= lut[static_cast<size_t>(i - 1)].r);
        }
    }
    QCOMPARE(lut.front().r, quint8(0));
    QCOMPARE(lut.back().r, quint8(255));
}

void TestColormap::viridisBrightnessMonotonic()
{
    const auto& lut = colormapLut(Colormap::Viridis);
    int prev = -1;
    for (const Rgb8& c : lut) {
        const int l = luminance(c);
        // Interpolation rounding can create tiny local plateaus; overall trend must rise.
        if (prev >= 0) {
            QVERIFY(l >= prev - 3);
        }
        prev = l;
    }
    QVERIFY(luminance(lut.back()) > luminance(lut.front()) + 100);
}

void TestColormap::labelPaletteUnique()
{
    const auto& palette = labelPalette();
    QSet<int> unique;
    for (const Rgb8& c : palette) {
        unique.insert((int(c.r) << 16) | (int(c.g) << 8) | int(c.b));
    }
    QCOMPARE(unique.size(), kLabelPaletteSize);
}

void TestColormap::normalizeScalarCases()
{
    QCOMPARE(normalizeScalar(5.0, 0.0, 10.0), 0.5);
    QCOMPARE(normalizeScalar(-5.0, 0.0, 10.0), 0.0);
    QCOMPARE(normalizeScalar(15.0, 0.0, 10.0), 1.0);
    QCOMPARE(normalizeScalar(5.0, 5.0, 5.0), 0.5);
    QCOMPARE(normalizeScalar(0.0, 0.0, 0.0), 0.5);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    QCOMPARE(normalizeScalar(nan, 0.0, 1.0), 0.5);
    QCOMPARE(normalizeScalar(0.5, nan, 1.0), 0.5);
    QCOMPARE(normalizeScalar(0.5, 0.0, inf), 0.5);
    QCOMPARE(normalizeScalar(-2.0, -4.0, 4.0), 0.25);
}

QTEST_GUILESS_MAIN(TestColormap)

#include "test_colormap.moc"
