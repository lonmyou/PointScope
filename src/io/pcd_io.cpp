#include "io_internal.h"

#include <QByteArray>
#include <QFile>
#include <QRegularExpression>
#include <QSet>
#include <QStringList>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace pcv::io::detail {
namespace {

enum class Role { Ignored, X, Y, Z, NX, NY, NZ, Rgb, R, G, B, Scalar };

struct Field {
    QString name;
    char type = 'F'; // 'F', 'I' or 'U'
    int size = 4;
    int count = 1;
    int offset = 0;
    Role role = Role::Ignored;
    int scalarIndex = -1;

    int elementBytes() const { return size * count; }
};

struct Layout {
    std::vector<Field> fields;
    QStringList scalarNames;
    bool hasNormals = false;
    bool hasPackedRgb = false;
    bool hasSeparateRgb = false;
    bool hasColor = false;
    int recordSize = 0;
};

struct Value {
    double number = 0.0;
    quint32 bits = 0;
};

struct PointValues {
    double x = 0.0, y = 0.0, z = 0.0;
    float nx = 0.0f, ny = 0.0f, nz = 0.0f;
    quint32 packedRgb = 0;
    double r = 255.0, g = 255.0, b = 255.0;
    std::vector<float> scalars;

    void reset(int scalarCount)
    {
        x = y = z = 0.0;
        nx = ny = nz = 0.0f;
        packedRgb = 0;
        r = g = b = 255.0;
        scalars.assign(static_cast<size_t>(scalarCount), 0.0f);
    }
};

struct Accum {
    std::vector<Vec3d> points;
    std::vector<Vec3f> normals;
    std::vector<Color3u8> colors;
    std::vector<std::vector<float>> scalars;
};

quint8 clampColor(double v)
{
    if (!std::isfinite(v))
        return 0;
    const double r = std::floor(v + 0.5);
    if (r <= 0.0)
        return 0;
    if (r >= 255.0)
        return 255;
    return static_cast<quint8>(r);
}

bool parseDoubleValue(const Field& field, const QString& token, double* out, QString* err)
{
    if (field.type == 'F') {
        if (!parseDoubleToken(token, out)) {
            *err = QStringLiteral("字段 %1 的值 \"%2\" 不是有效浮点数").arg(field.name, token.left(40));
            return false;
        }
        return true;
    }
    if (field.type == 'I') {
        bool ok = false;
        const qlonglong v = token.trimmed().toLongLong(&ok, 10);
        if (!ok) {
            double d = 0.0;
            if (!parseDoubleToken(token, &d)) {
                *err = QStringLiteral("字段 %1 的值 \"%2\" 不是有效整数").arg(field.name, token.left(40));
                return false;
            }
            *out = d;
            return true;
        }
        *out = static_cast<double>(v);
        return true;
    }
    bool ok = false;
    const qulonglong v = token.trimmed().toULongLong(&ok, 10);
    if (ok) {
        *out = static_cast<double>(v);
        return true;
    }
    // Negative or decimal written into an unsigned field.
    double d = 0.0;
    if (!parseDoubleToken(token, &d)) {
        *err = QStringLiteral("字段 %1 的值 \"%2\" 不是有效无符号整数")
                   .arg(field.name, token.left(40));
        return false;
    }
    *out = d;
    return true;
}

bool decodeAsciiField(const Field& field, const QString& token, Value* out, QString* err)
{
    if (field.role == Role::Rgb) {
        const QString t = token.trimmed();
        if (field.size != 4 || (field.type != 'F' && field.type != 'U' && field.type != 'I')) {
            *err = QStringLiteral("字段 %1 的类型/大小不受支持（仅支持 4 字节 F/U/I）").arg(field.name);
            return false;
        }
        bool okInt = false;
        const qulonglong u = t.toULongLong(&okInt, 10);
        if (okInt) {
            if (u > 0xFFFFFFFFULL) {
                *err = QStringLiteral("字段 %1 的 RGB 值超出 32 位范围").arg(field.name);
                return false;
            }
            out->bits = static_cast<quint32>(u);
            out->number = static_cast<double>(out->bits);
            return true;
        }
        double d = 0.0;
        if (!parseDoubleToken(t, &d)) {
            *err = QStringLiteral("字段 %1 的值 \"%2\" 不是有效 RGB 数值")
                       .arg(field.name, t.left(40));
            return false;
        }
        if (field.type == 'F') {
            out->bits = floatToBits(static_cast<float>(d));
        } else {
            out->bits = static_cast<quint32>(static_cast<qint64>(d));
        }
        out->number = static_cast<double>(out->bits);
        return true;
    }

    double d = 0.0;
    if (!parseDoubleValue(field, token, &d, err))
        return false;
    out->number = d;
    if (field.type == 'F' && field.size == 4)
        out->bits = floatToBits(static_cast<float>(d));
    else if (field.type == 'F' && field.size == 8)
        out->bits = static_cast<quint32>(doubleToBits(d));
    else if (field.type == 'I')
        out->bits = static_cast<quint32>(static_cast<qint64>(d));
    else
        out->bits = static_cast<quint32>(static_cast<qulonglong>(d));
    return true;
}

bool decodeBinaryField(const Field& field, const uint8_t* ptr, Value* out, QString* err)
{
    if (field.role == Role::Rgb) {
        if (field.size != 4 || (field.type != 'F' && field.type != 'U' && field.type != 'I')) {
            *err = QStringLiteral("字段 %1 的类型/大小不受支持（仅支持 4 字节 F/U/I）").arg(field.name);
            return false;
        }
        out->bits = static_cast<quint32>(readUnsigned(ptr, 4, false));
        out->number = static_cast<double>(out->bits);
        return true;
    }
    if (field.type == 'F') {
        if (field.size == 4) {
            const quint32 bits = static_cast<quint32>(readUnsigned(ptr, 4, false));
            out->bits = bits;
            out->number = static_cast<double>(bitsToFloat(bits));
        } else if (field.size == 8) {
            const quint64 bits = readUnsigned(ptr, 8, false);
            out->bits = static_cast<quint32>(bits);
            out->number = bitsToDouble(bits);
        } else {
            *err = QStringLiteral("字段 %1 的浮点 SIZE=%2 不受支持").arg(field.name).arg(field.size);
            return false;
        }
        return true;
    }
    if (field.type == 'I') {
        const quint64 raw = readUnsigned(ptr, field.size, false);
        const qint64 v = signExtend(raw, field.size);
        out->bits = static_cast<quint32>(v);
        out->number = static_cast<double>(v);
        return true;
    }
    const quint64 v = readUnsigned(ptr, field.size, false);
    out->bits = static_cast<quint32>(v);
    out->number = static_cast<double>(v);
    return true;
}

bool applyValue(const Layout& layout, const Field& field, const Value& value, PointValues* pv)
{
    switch (field.role) {
    case Role::X:
        pv->x = value.number;
        break;
    case Role::Y:
        pv->y = value.number;
        break;
    case Role::Z:
        pv->z = value.number;
        break;
    case Role::NX:
        pv->nx = static_cast<float>(value.number);
        break;
    case Role::NY:
        pv->ny = static_cast<float>(value.number);
        break;
    case Role::NZ:
        pv->nz = static_cast<float>(value.number);
        break;
    case Role::Rgb:
        pv->packedRgb = value.bits;
        break;
    case Role::R:
        pv->r = value.number;
        break;
    case Role::G:
        pv->g = value.number;
        break;
    case Role::B:
        pv->b = value.number;
        break;
    case Role::Scalar:
        if (field.scalarIndex >= 0 &&
            static_cast<size_t>(field.scalarIndex) < pv->scalars.size())
            pv->scalars[static_cast<size_t>(field.scalarIndex)] = static_cast<float>(value.number);
        break;
    case Role::Ignored:
        break;
    }
    (void)layout;
    return true;
}

bool emitPoint(const Layout& layout, const PointValues& pv, qint64 pointIndex, Accum* acc,
               QString* err)
{
    if (!std::isfinite(pv.x) || !std::isfinite(pv.y) || !std::isfinite(pv.z)) {
        *err = QStringLiteral("第 %1 个点的坐标包含非有限值").arg(pointIndex + 1);
        return false;
    }
    if (layout.hasNormals &&
        (!std::isfinite(pv.nx) || !std::isfinite(pv.ny) || !std::isfinite(pv.nz))) {
        *err = QStringLiteral("第 %1 个点的法线包含非有限值").arg(pointIndex + 1);
        return false;
    }
    acc->points.push_back({pv.x, pv.y, pv.z});
    if (layout.hasNormals)
        acc->normals.push_back({pv.nx, pv.ny, pv.nz});
    if (layout.hasColor) {
        Color3u8 c;
        if (layout.hasPackedRgb) {
            c.r = static_cast<quint8>((pv.packedRgb >> 16) & 0xFFu);
            c.g = static_cast<quint8>((pv.packedRgb >> 8) & 0xFFu);
            c.b = static_cast<quint8>(pv.packedRgb & 0xFFu);
        } else {
            c.r = clampColor(pv.r);
            c.g = clampColor(pv.g);
            c.b = clampColor(pv.b);
        }
        acc->colors.push_back(c);
    }
    if (!layout.scalarNames.isEmpty()) {
        for (size_t i = 0; i < acc->scalars.size(); ++i)
            acc->scalars[i].push_back(pv.scalars[i]);
    }
    return true;
}

bool buildLayout(std::vector<Field>* fieldsInOut, Layout* layout, QString* err)
{
    layout->fields = std::move(*fieldsInOut);
    layout->scalarNames.clear();
    layout->hasNormals = false;
    layout->hasPackedRgb = false;
    layout->hasSeparateRgb = false;
    layout->hasColor = false;
    layout->recordSize = 0;

    QSet<QString> seen;
    bool hasX = false, hasY = false, hasZ = false;
    bool hasNx = false, hasNy = false, hasNz = false;
    bool hasR = false, hasG = false, hasB = false;
    quint64 offset = 0;

    for (Field& f : layout->fields) {
        f.offset = static_cast<int>(offset);
        offset += static_cast<quint64>(f.elementBytes());
        if (offset > (64ULL * 1024ULL * 1024ULL)) {
            *err = QStringLiteral("PCD 单点数据长度过大（字段 %1）").arg(f.name);
            return false;
        }
        const QString lower = f.name.toLower();
        if (f.name.isEmpty()) {
            *err = QStringLiteral("PCD 文件中存在空字段名");
            return false;
        }
        if (seen.contains(lower)) {
            f.role = Role::Ignored;
            f.scalarIndex = -1;
            continue;
        }
        seen.insert(lower);

        auto requireSingle = [&](Role role) -> bool {
            if (f.count != 1) {
                *err = QStringLiteral("PCD 字段 %1 的 COUNT 必须为 1").arg(f.name);
                return false;
            }
            f.role = role;
            return true;
        };

        if (lower == QLatin1String("x")) {
            if (!requireSingle(Role::X))
                return false;
            hasX = true;
        } else if (lower == QLatin1String("y")) {
            if (!requireSingle(Role::Y))
                return false;
            hasY = true;
        } else if (lower == QLatin1String("z")) {
            if (!requireSingle(Role::Z))
                return false;
            hasZ = true;
        } else if (lower == QLatin1String("normal_x") || lower == QLatin1String("nx")) {
            if (!hasNx) {
                if (!requireSingle(Role::NX))
                    return false;
                hasNx = true;
            } else {
                f.role = Role::Ignored;
            }
        } else if (lower == QLatin1String("normal_y") || lower == QLatin1String("ny")) {
            if (!hasNy) {
                if (!requireSingle(Role::NY))
                    return false;
                hasNy = true;
            } else {
                f.role = Role::Ignored;
            }
        } else if (lower == QLatin1String("normal_z") || lower == QLatin1String("nz")) {
            if (!hasNz) {
                if (!requireSingle(Role::NZ))
                    return false;
                hasNz = true;
            } else {
                f.role = Role::Ignored;
            }
        } else if (lower == QLatin1String("rgb") || lower == QLatin1String("rgba")) {
            if (layout->hasPackedRgb) {
                f.role = Role::Ignored;
            } else {
                if (!requireSingle(Role::Rgb))
                    return false;
                layout->hasPackedRgb = true;
            }
        } else if (lower == QLatin1String("r")) {
            if (!hasR) {
                if (!requireSingle(Role::R))
                    return false;
                hasR = true;
            } else {
                f.role = Role::Ignored;
            }
        } else if (lower == QLatin1String("g")) {
            if (!hasG) {
                if (!requireSingle(Role::G))
                    return false;
                hasG = true;
            } else {
                f.role = Role::Ignored;
            }
        } else if (lower == QLatin1String("b")) {
            if (!hasB) {
                if (!requireSingle(Role::B))
                    return false;
                hasB = true;
            } else {
                f.role = Role::Ignored;
            }
        } else {
            f.role = Role::Scalar;
            f.scalarIndex = layout->scalarNames.size();
            layout->scalarNames.append(f.name);
        }
    }

    if (!hasX || !hasY || !hasZ) {
        *err = QStringLiteral("PCD 文件缺少 x/y/z 坐标字段");
        return false;
    }
    layout->hasNormals = hasNx && hasNy && hasNz;
    layout->hasSeparateRgb = hasR && hasG && hasB;
    layout->hasColor = layout->hasPackedRgb || layout->hasSeparateRgb;
    layout->recordSize = static_cast<int>(offset);
    return true;
}

bool parseIntegerList(const QStringList& tokens, const QString& key, std::vector<int>* out,
                      QString* err)
{
    out->clear();
    out->reserve(static_cast<size_t>(tokens.size()));
    for (const QString& t : tokens) {
        bool ok = false;
        const int v = t.toInt(&ok, 10);
        if (!ok) {
            *err = QStringLiteral("PCD 头部 %1 行包含无效整数：%2").arg(key, t.left(40));
            return false;
        }
        out->push_back(v);
    }
    return true;
}

bool finishCloud(const Accum& acc, const Layout& layout, PointCloudData::Ptr* out,
                 QString* err)
{
    PointCloudBuilder builder;
    builder.setWorldPoints(acc.points, true);
    if (layout.hasNormals)
        builder.setNormals(acc.normals);
    if (layout.hasColor)
        builder.setColors(acc.colors);
    for (int i = 0; i < layout.scalarNames.size(); ++i)
        builder.setScalar(layout.scalarNames.at(i), acc.scalars[static_cast<size_t>(i)]);
    PointCloudData::Ptr data = builder.build(err);
    if (!data) {
        if (err && err->isEmpty())
            *err = QStringLiteral("构建点云数据失败");
        return false;
    }
    *out = data;
    return true;
}

bool lzfDecompress(const uint8_t* in, size_t inLen, uint8_t* out, size_t outLen,
                   size_t* produced, Reporter& rep, QString* err)
{
    const uint8_t* ip = in;
    const uint8_t* const inEnd = in + inLen;
    uint8_t* op = out;
    uint8_t* const outEnd = out + outLen;
    quint64 iterations = 0;
    while (ip < inEnd) {
        if ((++iterations & 0x3FFu) == 0) {
            if (rep.canceled())
                return false;
            if (outLen > 0) {
                const float frac = 0.05f + 0.4f * static_cast<float>(
                                                        static_cast<double>(op - out) /
                                                        static_cast<double>(outLen));
                rep.report(frac, QStringLiteral("解压 PCD 数据"));
            }
        }
        const quint8 ctrl = *ip++;
        if (ctrl < 32) {
            const size_t len = static_cast<size_t>(ctrl) + 1;
            if (static_cast<size_t>(inEnd - ip) < len) {
                *err = QStringLiteral("PCD LZF 解压失败：字面量数据越界");
                return false;
            }
            if (static_cast<size_t>(outEnd - op) < len) {
                *err = QStringLiteral("PCD LZF 解压失败：输出超出预期大小");
                return false;
            }
            std::memcpy(op, ip, len);
            op += len;
            ip += len;
        } else {
            size_t len = static_cast<size_t>(ctrl >> 5);
            if (len == 7) {
                if (ip >= inEnd) {
                    *err = QStringLiteral("PCD LZF 解压失败：回溯长度数据不完整");
                    return false;
                }
                len += static_cast<size_t>(*ip++);
            }
            if (ip >= inEnd) {
                *err = QStringLiteral("PCD LZF 解压失败：回溯偏移数据不完整");
                return false;
            }
            const size_t offset =
                ((static_cast<size_t>(ctrl & 0x1Fu) << 8) | static_cast<size_t>(*ip++)) + 1;
            len += 2;
            if (offset > static_cast<size_t>(op - out)) {
                *err = QStringLiteral("PCD LZF 解压失败：回溯引用超出已解压数据范围");
                return false;
            }
            if (static_cast<size_t>(outEnd - op) < len) {
                *err = QStringLiteral("PCD LZF 解压失败：回溯输出超出预期大小");
                return false;
            }
            const uint8_t* ref = op - offset;
            for (size_t i = 0; i < len; ++i)
                *op++ = *ref++;
        }
    }
    *produced = static_cast<size_t>(op - out);
    return true;
}

} // namespace

LoadResult loadPcd(const QString& path, const ProgressCallback& progress,
                   const CancelCallback& cancel)
{
    Reporter rep(progress, cancel);
    if (rep.canceled())
        return {nullptr, QString(), true};
    rep.report(0.0f, QStringLiteral("读取 PCD 文件"));

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        return {nullptr,
                QStringLiteral("无法打开 PCD 文件：%1（%2）").arg(path, file.errorString()), false};
    }

    QStringList fieldNames;
    QStringList typeTokens;
    QStringList sizeTokens;
    QStringList countTokens;
    bool hasPoints = false, hasWidth = false, hasHeight = false, hasData = false;
    qint64 pointsValue = -1;
    qint64 widthValue = -1;
    qint64 heightValue = -1;
    QString dataMode;
    int headerLines = 0;
    int lineNo = 0;

    const QRegularExpression wsRe(QStringLiteral("\\s+"));

    while (!file.atEnd()) {
        if (++headerLines > 10000) {
            return {nullptr, QStringLiteral("PCD 文件头部过长或缺少 DATA 行：%1").arg(path), false};
        }
        const QByteArray raw = file.readLine();
        ++lineNo;
        QString line = QString::fromUtf8(raw);
        line.remove(QLatin1Char('\r'));
        line.remove(QLatin1Char('\n'));
        line = line.trimmed();
        if (line.isEmpty())
            continue;
        const int hashPos = line.indexOf(QLatin1Char('#'));
        if (hashPos >= 0)
            line = line.left(hashPos).trimmed();
        if (line.isEmpty())
            continue;
        const QStringList tok = line.split(wsRe, Qt::SkipEmptyParts);
        if (tok.isEmpty())
            continue;
        const QString key = tok[0].toUpper();
        if (key == QLatin1String("FIELDS") || key == QLatin1String("FIELD")) {
            fieldNames = tok.mid(1);
        } else if (key == QLatin1String("TYPE")) {
            typeTokens = tok.mid(1);
        } else if (key == QLatin1String("SIZE")) {
            sizeTokens = tok.mid(1);
        } else if (key == QLatin1String("COUNT")) {
            countTokens = tok.mid(1);
        } else if (key == QLatin1String("WIDTH")) {
            if (tok.size() < 2) {
                return {nullptr, QStringLiteral("PCD 第 %1 行：WIDTH 缺少数值").arg(lineNo), false};
            }
            bool ok = false;
            widthValue = tok[1].toLongLong(&ok, 10);
            if (!ok || widthValue < 0) {
                return {nullptr, QStringLiteral("PCD 第 %1 行：WIDTH 数值无效").arg(lineNo), false};
            }
            hasWidth = true;
        } else if (key == QLatin1String("HEIGHT")) {
            if (tok.size() < 2) {
                return {nullptr, QStringLiteral("PCD 第 %1 行：HEIGHT 缺少数值").arg(lineNo), false};
            }
            bool ok = false;
            heightValue = tok[1].toLongLong(&ok, 10);
            if (!ok || heightValue < 0) {
                return {nullptr, QStringLiteral("PCD 第 %1 行：HEIGHT 数值无效").arg(lineNo), false};
            }
            hasHeight = true;
        } else if (key == QLatin1String("POINTS")) {
            if (tok.size() < 2) {
                return {nullptr, QStringLiteral("PCD 第 %1 行：POINTS 缺少数值").arg(lineNo), false};
            }
            bool ok = false;
            pointsValue = tok[1].toLongLong(&ok, 10);
            if (!ok || pointsValue < 0) {
                return {nullptr, QStringLiteral("PCD 第 %1 行：POINTS 数值无效").arg(lineNo), false};
            }
            hasPoints = true;
        } else if (key == QLatin1String("DATA")) {
            if (tok.size() < 2) {
                return {nullptr, QStringLiteral("PCD 第 %1 行：DATA 缺少数据类型").arg(lineNo), false};
            }
            dataMode = tok[1].toLower();
            hasData = true;
            break;
        }
        // VERSION / VIEWPOINT and unknown header entries are ignored.
    }

    if (!hasData) {
        return {nullptr, QStringLiteral("PCD 文件头部缺少 DATA 行：%1").arg(path), false};
    }
    if (fieldNames.isEmpty()) {
        return {nullptr, QStringLiteral("PCD 文件缺少 FIELDS 定义：%1").arg(path), false};
    }
    if (fieldNames.size() > 4096) {
        return {nullptr, QStringLiteral("PCD 字段数量过多：%1").arg(path), false};
    }
    if (typeTokens.isEmpty()) {
        return {nullptr, QStringLiteral("PCD 文件缺少 TYPE 定义：%1").arg(path), false};
    }
    if (sizeTokens.isEmpty()) {
        return {nullptr, QStringLiteral("PCD 文件缺少 SIZE 定义：%1").arg(path), false};
    }
    if (typeTokens.size() != fieldNames.size() || sizeTokens.size() != fieldNames.size()) {
        return {nullptr,
                QStringLiteral("PCD 头部 FIELDS/TYPE/SIZE 数量不一致（%1/%2/%3）")
                    .arg(fieldNames.size())
                    .arg(typeTokens.size())
                    .arg(sizeTokens.size()),
                false};
    }

    std::vector<int> counts;
    if (countTokens.isEmpty()) {
        counts.assign(static_cast<size_t>(fieldNames.size()), 1);
    } else {
        if (countTokens.size() != fieldNames.size()) {
            return {nullptr,
                    QStringLiteral("PCD 头部 FIELDS/COUNT 数量不一致（%1/%2）")
                        .arg(fieldNames.size())
                        .arg(countTokens.size()),
                    false};
        }
        QString err;
        if (!parseIntegerList(countTokens, QStringLiteral("COUNT"), &counts, &err))
            return {nullptr, err, false};
    }

    std::vector<Field> fields;
    fields.reserve(static_cast<size_t>(fieldNames.size()));
    for (int i = 0; i < fieldNames.size(); ++i) {
        Field f;
        f.name = fieldNames.at(i);
        const QString typeStr = typeTokens.at(i).trimmed().toUpper();
        if (typeStr.size() != 1 || (typeStr != QLatin1String("F") && typeStr != QLatin1String("I") &&
                                    typeStr != QLatin1String("U"))) {
            return {nullptr,
                    QStringLiteral("PCD 字段 %1 的 TYPE 无效：%2").arg(f.name, typeTokens.at(i)),
                    false};
        }
        f.type = typeStr.at(0).toLatin1();
        bool okSize = false;
        f.size = sizeTokens.at(i).toInt(&okSize, 10);
        if (!okSize || f.size <= 0) {
            return {nullptr,
                    QStringLiteral("PCD 字段 %1 的 SIZE 无效：%2").arg(f.name, sizeTokens.at(i)),
                    false};
        }
        if (f.type == 'F') {
            if (f.size != 4 && f.size != 8) {
                return {nullptr,
                        QStringLiteral("PCD 字段 %1 的浮点 SIZE=%2 不受支持").arg(f.name).arg(f.size),
                        false};
            }
        } else {
            if (f.size != 1 && f.size != 2 && f.size != 4 && f.size != 8) {
                return {nullptr,
                        QStringLiteral("PCD 字段 %1 的整数 SIZE=%2 不受支持").arg(f.name).arg(f.size),
                        false};
            }
        }
        f.count = counts[static_cast<size_t>(i)];
        if (f.count < 1 || f.count > 1024) {
            return {nullptr,
                    QStringLiteral("PCD 字段 %1 的 COUNT=%2 不受支持").arg(f.name).arg(f.count),
                    false};
        }
        fields.push_back(f);
    }

    Layout layout;
    QString layoutErr;
    if (!buildLayout(&fields, &layout, &layoutErr))
        return {nullptr, QStringLiteral("%1（%2）").arg(layoutErr, path), false};

    qint64 pointCount = -1;
    if (hasPoints) {
        pointCount = pointsValue;
    } else if (hasWidth && hasHeight) {
        const quint64 product = static_cast<quint64>(widthValue) * static_cast<quint64>(heightValue);
        if (product > kMaxPoints) {
            return {nullptr,
                    QStringLiteral("PCD 点数超过上限 %1（WIDTH×HEIGHT=%2）")
                        .arg(kMaxPoints)
                        .arg(product),
                    false};
        }
        pointCount = static_cast<qint64>(product);
    } else {
        return {nullptr,
                QStringLiteral("PCD 文件缺少 POINTS 或 WIDTH/HEIGHT 点数字段：%1").arg(path),
                false};
    }
    if (pointCount < 0) {
        return {nullptr, QStringLiteral("PCD 点数无效：%1").arg(path), false};
    }
    if (static_cast<quint64>(pointCount) > kMaxPoints) {
        return {nullptr,
                QStringLiteral("PCD 点数（%1）超过上限 %2").arg(pointCount).arg(kMaxPoints), false};
    }
    if (layout.recordSize <= 0) {
        return {nullptr, QStringLiteral("PCD 单点记录长度无效：%1").arg(path), false};
    }

    Accum acc;
    acc.scalars.resize(static_cast<size_t>(layout.scalarNames.size()));
    const qint64 reserveEstimate = std::min<qint64>(pointCount, 1000000);
    acc.points.reserve(static_cast<size_t>(reserveEstimate));
    if (layout.hasNormals)
        acc.normals.reserve(static_cast<size_t>(reserveEstimate));
    if (layout.hasColor)
        acc.colors.reserve(static_cast<size_t>(reserveEstimate));
    for (auto& v : acc.scalars)
        v.reserve(static_cast<size_t>(reserveEstimate));

    QString err;

    if (dataMode == QLatin1String("ascii")) {
        qint64 expectedTokens = 0;
        for (const Field& f : layout.fields)
            expectedTokens += f.count;

        PointValues pv;
        qint64 readCount = 0;
        while (!file.atEnd()) {
            if (rep.canceled())
                return {nullptr, QString(), true};
            const QByteArray raw = file.readLine();
            ++lineNo;
            QString line = QString::fromUtf8(raw);
            line.remove(QLatin1Char('\r'));
            line.remove(QLatin1Char('\n'));
            const int hashPos = line.indexOf(QLatin1Char('#'));
            if (hashPos >= 0)
                line = line.left(hashPos);
            line = line.trimmed();
            if (line.isEmpty())
                continue;
            if (readCount >= pointCount) {
                return {nullptr,
                        QStringLiteral("PCD 第 %1 行：数据点数超过头部 POINTS（%2）")
                            .arg(lineNo)
                            .arg(pointCount),
                        false};
            }
            const QStringList tokens = line.split(wsRe, Qt::SkipEmptyParts);
            if (tokens.size() != expectedTokens) {
                return {nullptr,
                        QStringLiteral("PCD 第 %1 行：字段数量不符（期望 %2，实际 %3）")
                            .arg(lineNo)
                            .arg(expectedTokens)
                            .arg(tokens.size()),
                        false};
            }
            pv.reset(layout.scalarNames.size());
            int ti = 0;
            for (const Field& f : layout.fields) {
                for (int c = 0; c < f.count; ++c) {
                    const QString& token = tokens.at(ti++);
                    if (c != 0 || f.role == Role::Ignored)
                        continue;
                    Value value;
                    QString fieldErr;
                    if (!decodeAsciiField(f, token, &value, &fieldErr)) {
                        return {nullptr,
                                QStringLiteral("PCD 第 %1 行%2").arg(lineNo).arg(fieldErr), false};
                    }
                    applyValue(layout, f, value, &pv);
                }
            }
            if (!emitPoint(layout, pv, readCount, &acc, &err))
                return {nullptr, QStringLiteral("PCD 文件 %1：%2").arg(path, err), false};
            ++readCount;
            if ((readCount & 0x3FF) == 0 && pointCount > 0) {
                const float frac = 0.05f + 0.9f * static_cast<float>(
                                                       static_cast<double>(readCount) /
                                                       static_cast<double>(pointCount));
                rep.report(frac, QStringLiteral("解析 PCD 数据"));
            }
        }
        if (readCount < pointCount) {
            return {nullptr,
                    QStringLiteral("PCD ASCII 数据不完整（期望 %1 个点，实际 %2 个）")
                        .arg(pointCount)
                        .arg(readCount),
                    false};
        }
    } else if (dataMode == QLatin1String("binary")) {
        const qint64 dataStart = file.pos();
        const quint64 needed =
            static_cast<quint64>(pointCount) * static_cast<quint64>(layout.recordSize);
        const quint64 available =
            dataStart <= file.size() ? static_cast<quint64>(file.size() - dataStart) : 0;
        if (needed > available) {
            return {nullptr,
                    QStringLiteral("PCD 二进制数据不完整（需要 %1 字节，实际 %2 字节）")
                        .arg(needed)
                        .arg(available),
                    false};
        }
        const int recordsPerChunk = std::max(1, std::min(4096, 65536 / layout.recordSize));
        std::vector<uint8_t> buffer(static_cast<size_t>(recordsPerChunk) *
                                    static_cast<size_t>(layout.recordSize));
        PointValues pv;
        qint64 processed = 0;
        while (processed < pointCount) {
            if (rep.canceled())
                return {nullptr, QString(), true};
            const qint64 records =
                std::min<qint64>(recordsPerChunk, pointCount - processed);
            const qint64 bytes = records * layout.recordSize;
            if (!readExact(file, reinterpret_cast<char*>(buffer.data()), bytes)) {
                return {nullptr,
                        QStringLiteral("PCD 二进制数据读取失败（已读取 %1/%2 个点）")
                            .arg(processed)
                            .arg(pointCount),
                        false};
            }
            for (qint64 r = 0; r < records; ++r) {
                if (rep.canceled())
                    return {nullptr, QString(), true};
                const uint8_t* base = buffer.data() + static_cast<size_t>(r) *
                                                          static_cast<size_t>(layout.recordSize);
                pv.reset(layout.scalarNames.size());
                for (const Field& f : layout.fields) {
                    if (f.role == Role::Ignored)
                        continue;
                    Value value;
                    if (!decodeBinaryField(f, base + f.offset, &value, &err)) {
                        return {nullptr,
                                QStringLiteral("PCD 第 %1 个点：%2")
                                    .arg(processed + r + 1)
                                    .arg(err),
                                false};
                    }
                    applyValue(layout, f, value, &pv);
                }
                if (!emitPoint(layout, pv, processed + r, &acc, &err)) {
                    return {nullptr, QStringLiteral("PCD 文件 %1：%2").arg(path, err), false};
                }
            }
            processed += records;
            if (pointCount > 0) {
                const float frac = 0.05f + 0.9f * static_cast<float>(
                                                       static_cast<double>(processed) /
                                                       static_cast<double>(pointCount));
                rep.report(frac, QStringLiteral("解析 PCD 数据"));
            }
        }
    } else if (dataMode == QLatin1String("binary_compressed")) {
        const qint64 dataStart = file.pos();
        const quint64 available =
            dataStart <= file.size() ? static_cast<quint64>(file.size() - dataStart) : 0;
        if (available < 8) {
            return {nullptr, QStringLiteral("PCD 压缩数据头部不完整（缺少 8 字节大小信息）"), false};
        }
        uint8_t sizeBuf[8] = {};
        if (!readExact(file, reinterpret_cast<char*>(sizeBuf), 8)) {
            return {nullptr, QStringLiteral("PCD 压缩数据头部读取失败"), false};
        }
        const quint32 compressedSize = static_cast<quint32>(readUnsigned(sizeBuf, 4, false));
        const quint32 uncompressedSize = static_cast<quint32>(readUnsigned(sizeBuf + 4, 4, false));
        const quint64 expected =
            static_cast<quint64>(pointCount) * static_cast<quint64>(layout.recordSize);
        if (static_cast<quint64>(uncompressedSize) != expected) {
            return {nullptr,
                    QStringLiteral("PCD 压缩数据大小不匹配（解压后应为 %1 字节，头部声明 %2 字节）")
                        .arg(expected)
                        .arg(uncompressedSize),
                    false};
        }
        const quint64 payloadAvailable = available - 8;
        if (static_cast<quint64>(compressedSize) > payloadAvailable) {
            return {nullptr,
                    QStringLiteral("PCD 压缩数据不完整（声明 %1 字节，实际剩余 %2 字节）")
                        .arg(compressedSize)
                        .arg(payloadAvailable),
                    false};
        }
        std::vector<uint8_t> compressed(static_cast<size_t>(compressedSize));
        if (compressedSize > 0 &&
            !readExact(file, reinterpret_cast<char*>(compressed.data()), compressedSize)) {
            return {nullptr, QStringLiteral("PCD 压缩数据读取失败"), false};
        }
        std::vector<uint8_t> uncompressed(static_cast<size_t>(uncompressedSize));
        size_t produced = 0;
        QString lzfErr;
        if (!lzfDecompress(compressed.data(), compressed.size(), uncompressed.data(),
                           uncompressed.size(), &produced, rep, &lzfErr)) {
            if (rep.canceled())
                return {nullptr, QString(), true};
            return {nullptr, lzfErr.isEmpty() ? QStringLiteral("PCD LZF 解压失败") : lzfErr, false};
        }
        if (produced != uncompressed.size()) {
            return {nullptr,
                    QStringLiteral("PCD LZF 解压失败：解压后大小不符（期望 %1，实际 %2）")
                        .arg(uncompressed.size())
                        .arg(produced),
                    false};
        }
        // SoA layout: each field plane has field.elementBytes() * pointCount bytes.
        std::vector<quint64> planeOffsets(layout.fields.size(), 0);
        quint64 soaOffset = 0;
        for (size_t i = 0; i < layout.fields.size(); ++i) {
            planeOffsets[i] = soaOffset;
            const Field& f = layout.fields[i];
            const quint64 planeBytes = static_cast<quint64>(f.elementBytes()) *
                                       static_cast<quint64>(pointCount);
            if (planeBytes > uncompressed.size() || soaOffset > uncompressed.size() - planeBytes) {
                return {nullptr, QStringLiteral("PCD 压缩数据布局超出解压缓冲区范围"), false};
            }
            soaOffset += planeBytes;
        }
        if (soaOffset != uncompressed.size()) {
            return {nullptr, QStringLiteral("PCD 压缩数据字段布局与解压大小不一致"), false};
        }
        PointValues pv;
        for (qint64 p = 0; p < pointCount; ++p) {
            if (rep.canceled())
                return {nullptr, QString(), true};
            pv.reset(layout.scalarNames.size());
            for (size_t fi = 0; fi < layout.fields.size(); ++fi) {
                const Field& f = layout.fields[fi];
                if (f.role == Role::Ignored)
                    continue;
                const quint64 pos = planeOffsets[fi] +
                                    static_cast<quint64>(p) * static_cast<quint64>(f.elementBytes());
                if (pos + static_cast<quint64>(f.size) > uncompressed.size()) {
                    return {nullptr, QStringLiteral("PCD 压缩数据字段越界"), false};
                }
                Value value;
                if (!decodeBinaryField(f, uncompressed.data() + pos, &value, &err)) {
                    return {nullptr,
                            QStringLiteral("PCD 第 %1 个点：%2").arg(p + 1).arg(err), false};
                }
                applyValue(layout, f, value, &pv);
            }
            if (!emitPoint(layout, pv, p, &acc, &err)) {
                return {nullptr, QStringLiteral("PCD 文件 %1：%2").arg(path, err), false};
            }
            if ((p & 0x3FF) == 0 && pointCount > 0) {
                const float frac = 0.45f + 0.5f * static_cast<float>(
                                                       static_cast<double>(p + 1) /
                                                       static_cast<double>(pointCount));
                rep.report(frac, QStringLiteral("解析 PCD 数据"));
            }
        }
    } else {
        return {nullptr,
                QStringLiteral("不支持的 PCD DATA 类型：%1（仅支持 ascii、binary、binary_compressed）")
                    .arg(dataMode),
                false};
    }

    if (rep.canceled())
        return {nullptr, QString(), true};

    PointCloudData::Ptr data;
    if (!finishCloud(acc, layout, &data, &err))
        return {nullptr, QStringLiteral("PCD 文件 %1：%2").arg(path, err), false};

    rep.report(1.0f, QStringLiteral("读取完成"));
    return {data, QString(), false};
}

bool savePcd(const QString& path, const PointCloudData& data, QString* error,
             const ProgressCallback& progress, const CancelCallback& cancel)
{
    Reporter rep(progress, cancel);
    if (rep.canceled()) {
        setError(error, QStringLiteral("已取消"));
        return false;
    }
    rep.report(0.0f, QStringLiteral("写入 PCD 文件"));

    const size_t n = data.size();
    const bool hasNormals = data.hasNormals() && data.normals().size() == n && n > 0;
    const bool hasColors = data.hasColors() && data.colors().size() == n && n > 0;
    const QStringList scalarFields = data.scalarFields();
    std::vector<QString> scalars;
    for (const QString& f : scalarFields) {
        if (data.scalars(f).size() == n)
            scalars.push_back(f);
    }

    QStringList names;
    names << QStringLiteral("x") << QStringLiteral("y") << QStringLiteral("z");
    if (hasNormals) {
        names << QStringLiteral("normal_x") << QStringLiteral("normal_y")
              << QStringLiteral("normal_z");
    }
    if (hasColors)
        names << QStringLiteral("rgb");
    for (const QString& f : scalars)
        names << f;

    const int fieldCount = names.size();
    QString header;
    header += QStringLiteral("# .PCD v0.7 - Point Cloud Data file format\n");
    header += QStringLiteral("VERSION 0.7\n");
    header += QStringLiteral("FIELDS ") + names.join(QLatin1Char(' ')) + QLatin1Char('\n');
    QStringList typesList;
    QStringList sizesList;
    QStringList countsList;
    for (int i = 0; i < fieldCount; ++i) {
        typesList << QStringLiteral("F");
        sizesList << QStringLiteral("4");
        countsList << QStringLiteral("1");
    }
    header += QStringLiteral("TYPE ") + typesList.join(QLatin1Char(' ')) + QLatin1Char('\n');
    header += QStringLiteral("SIZE ") + sizesList.join(QLatin1Char(' ')) + QLatin1Char('\n');
    header += QStringLiteral("COUNT ") + countsList.join(QLatin1Char(' ')) + QLatin1Char('\n');
    header += QStringLiteral("WIDTH %1\n").arg(n);
    header += QStringLiteral("HEIGHT 1\n");
    header += QStringLiteral("VIEWPOINT 0 0 0 1 0 0 0\n");
    header += QStringLiteral("POINTS %1\n").arg(n);
    header += QStringLiteral("DATA binary\n");

    AtomicFileWriter out(path);
    if (!out.open()) {
        setError(error, QStringLiteral("无法写入 PCD 文件：%1（%2）").arg(path, out.errorString()));
        return false;
    }
    const QByteArray headerBytes = header.toUtf8();
    if (!writeBytes(out.device(), headerBytes.constData(), headerBytes.size(), error)) {
        out.cancelWriting();
        return false;
    }

    const Vec3d origin = data.origin();
    const std::vector<Vec3f>& pts = data.points();
    const std::vector<Vec3f>* normals = hasNormals ? &data.normals() : nullptr;
    const std::vector<Color3u8>* colors = hasColors ? &data.colors() : nullptr;
    std::vector<const std::vector<float>*> scalarVecs;
    scalarVecs.reserve(scalars.size());
    for (const QString& f : scalars)
        scalarVecs.push_back(&data.scalars(f));

    QByteArray chunk;
    chunk.reserve(65536);
    auto flushChunk = [&]() -> bool {
        if (chunk.isEmpty())
            return true;
        if (!writeBytes(out.device(), chunk.constData(), chunk.size(), error))
            return false;
        chunk.clear();
        return true;
    };

    for (size_t i = 0; i < n; ++i) {
        if (rep.canceled()) {
            out.cancelWriting();
            setError(error, QStringLiteral("已取消"));
            return false;
        }
        const Vec3f& p = pts[i];
        const float wx = static_cast<float>(origin.x + static_cast<double>(p.x));
        const float wy = static_cast<float>(origin.y + static_cast<double>(p.y));
        const float wz = static_cast<float>(origin.z + static_cast<double>(p.z));
        appendLE32(chunk, floatToBits(wx));
        appendLE32(chunk, floatToBits(wy));
        appendLE32(chunk, floatToBits(wz));
        if (hasNormals) {
            const Vec3f& nrm = (*normals)[i];
            appendLE32(chunk, floatToBits(nrm.x));
            appendLE32(chunk, floatToBits(nrm.y));
            appendLE32(chunk, floatToBits(nrm.z));
        }
        if (hasColors) {
            const Color3u8& c = (*colors)[i];
            const quint32 packed = (static_cast<quint32>(c.r) << 16) |
                                   (static_cast<quint32>(c.g) << 8) |
                                   static_cast<quint32>(c.b);
            appendLE32(chunk, packed);
        }
        for (const std::vector<float>* vec : scalarVecs) {
            const float v = i < vec->size() ? (*vec)[i] : 0.0f;
            appendLE32(chunk, floatToBits(v));
        }
        if (chunk.size() >= 65536) {
            if (!flushChunk()) {
                out.cancelWriting();
                return false;
            }
            if (n > 0) {
                const float frac = 0.05f + 0.9f * static_cast<float>(
                                                       static_cast<double>(i + 1) /
                                                       static_cast<double>(n));
                rep.report(frac, QStringLiteral("写入 PCD 数据"));
            }
        }
    }
    if (!flushChunk()) {
        out.cancelWriting();
        return false;
    }
    if (rep.canceled()) {
        out.cancelWriting();
        setError(error, QStringLiteral("已取消"));
        return false;
    }
    if (!out.commit()) {
        setError(error, QStringLiteral("无法写入 PCD 文件：%1（%2）").arg(path, out.errorString()));
        return false;
    }
    rep.report(1.0f, QStringLiteral("写入完成"));
    return true;
}

} // namespace pcv::io::detail
