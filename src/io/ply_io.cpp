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

enum class PlyType { Unknown, I8, U8, I16, U16, I32, U32, F32, F64 };

int typeSize(PlyType t)
{
    switch (t) {
    case PlyType::I8:
    case PlyType::U8:
        return 1;
    case PlyType::I16:
    case PlyType::U16:
        return 2;
    case PlyType::I32:
    case PlyType::U32:
    case PlyType::F32:
        return 4;
    case PlyType::F64:
        return 8;
    case PlyType::Unknown:
        break;
    }
    return 0;
}

bool isFloatType(PlyType t)
{
    return t == PlyType::F32 || t == PlyType::F64;
}

bool isSignedType(PlyType t)
{
    return t == PlyType::I8 || t == PlyType::I16 || t == PlyType::I32;
}

PlyType parseType(const QString& token)
{
    const QString t = token.trimmed().toLower();
    if (t == QLatin1String("char") || t == QLatin1String("int8"))
        return PlyType::I8;
    if (t == QLatin1String("uchar") || t == QLatin1String("uint8"))
        return PlyType::U8;
    if (t == QLatin1String("short") || t == QLatin1String("int16"))
        return PlyType::I16;
    if (t == QLatin1String("ushort") || t == QLatin1String("uint16"))
        return PlyType::U16;
    if (t == QLatin1String("int") || t == QLatin1String("int32"))
        return PlyType::I32;
    if (t == QLatin1String("uint") || t == QLatin1String("uint32"))
        return PlyType::U32;
    if (t == QLatin1String("float") || t == QLatin1String("float32"))
        return PlyType::F32;
    if (t == QLatin1String("double") || t == QLatin1String("float64"))
        return PlyType::F64;
    return PlyType::Unknown;
}

QString typeDisplay(PlyType t)
{
    switch (t) {
    case PlyType::I8:
        return QStringLiteral("char");
    case PlyType::U8:
        return QStringLiteral("uchar");
    case PlyType::I16:
        return QStringLiteral("short");
    case PlyType::U16:
        return QStringLiteral("ushort");
    case PlyType::I32:
        return QStringLiteral("int");
    case PlyType::U32:
        return QStringLiteral("uint");
    case PlyType::F32:
        return QStringLiteral("float");
    case PlyType::F64:
        return QStringLiteral("double");
    case PlyType::Unknown:
        break;
    }
    return QStringLiteral("未知");
}

struct Property {
    QString name;
    PlyType type = PlyType::Unknown;
    bool isList = false;
    PlyType countType = PlyType::Unknown;
    PlyType itemType = PlyType::Unknown;
};

struct Element {
    QString name;
    quint64 count = 0;
    std::vector<Property> props;
};

enum class PlyFormat { Unknown, Ascii, BinaryLE, BinaryBE };

struct PropValue {
    double d = 0.0;
    qint64 i = 0;
    quint64 u = 0;
    bool isFloat = false;
};

bool parseAsciiPropValue(PlyType type, const QString& token, PropValue* out, QString* err)
{
    if (isFloatType(type)) {
        double d = 0.0;
        if (!parseDoubleToken(token, &d)) {
            *err = QStringLiteral("值 \"%1\" 不是有效浮点数").arg(token.left(40));
            return false;
        }
        if (type == PlyType::F32) {
            const float f = static_cast<float>(d);
            out->d = static_cast<double>(f);
        } else {
            out->d = d;
        }
        out->isFloat = true;
        return true;
    }
    if (isSignedType(type)) {
        bool ok = false;
        const qlonglong v = token.trimmed().toLongLong(&ok, 10);
        if (!ok) {
            *err = QStringLiteral("值 \"%1\" 不是有效整数").arg(token.left(40));
            return false;
        }
        qint64 lo = 0, hi = 0;
        switch (type) {
        case PlyType::I8:
            lo = -128;
            hi = 127;
            break;
        case PlyType::I16:
            lo = -32768;
            hi = 32767;
            break;
        default:
            lo = std::numeric_limits<qint32>::min();
            hi = std::numeric_limits<qint32>::max();
            break;
        }
        if (v < lo || v > hi) {
            *err = QStringLiteral("整数值 %1 超出 %2 类型范围").arg(v).arg(typeDisplay(type));
            return false;
        }
        out->i = v;
        out->d = static_cast<double>(v);
        return true;
    }
    bool ok = false;
    const qulonglong v = token.trimmed().toULongLong(&ok, 10);
    if (!ok) {
        *err = QStringLiteral("值 \"%1\" 不是有效无符号整数").arg(token.left(40));
        return false;
    }
    quint64 hi = 0;
    switch (type) {
    case PlyType::U8:
        hi = 255;
        break;
    case PlyType::U16:
        hi = 65535;
        break;
    default:
        hi = 4294967295ULL;
        break;
    }
    if (v > hi) {
        *err = QStringLiteral("整数值 %1 超出 %2 类型范围").arg(v).arg(typeDisplay(type));
        return false;
    }
    out->u = v;
    out->d = static_cast<double>(v);
    return true;
}

PropValue decodeBinaryPropValue(PlyType type, const uint8_t* p, bool bigEndian)
{
    PropValue out;
    const int sz = typeSize(type);
    if (isFloatType(type)) {
        if (type == PlyType::F32) {
            const quint32 bits = static_cast<quint32>(readUnsigned(p, 4, bigEndian));
            out.d = static_cast<double>(bitsToFloat(bits));
        } else {
            const quint64 bits = readUnsigned(p, 8, bigEndian);
            out.d = bitsToDouble(bits);
        }
        out.isFloat = true;
        return out;
    }
    if (isSignedType(type)) {
        out.i = signExtend(readUnsigned(p, sz, bigEndian), sz);
        out.d = static_cast<double>(out.i);
        return out;
    }
    out.u = readUnsigned(p, sz, bigEndian);
    out.d = static_cast<double>(out.u);
    return out;
}

quint8 plyColorFromValue(PlyType type, const PropValue& v)
{
    if (isFloatType(type)) {
        const double d = v.d;
        if (!std::isfinite(d) || d <= 0.0)
            return 0;
        if (d >= 255.0)
            return 255;
        return static_cast<quint8>(std::floor(d + 0.5));
    }
    if (isSignedType(type)) {
        if (v.i <= 0)
            return 0;
        if (v.i >= 255)
            return 255;
        return static_cast<quint8>(v.i);
    }
    if (v.u >= 255ULL)
        return 255;
    return static_cast<quint8>(v.u);
}

qint32 plyLabelFromValue(PlyType type, const PropValue& v)
{
    if (isSignedType(type)) {
        if (v.i < std::numeric_limits<qint32>::min())
            return std::numeric_limits<qint32>::min();
        if (v.i > std::numeric_limits<qint32>::max())
            return std::numeric_limits<qint32>::max();
        return static_cast<qint32>(v.i);
    }
    if (v.u > static_cast<quint64>(std::numeric_limits<qint32>::max()))
        return std::numeric_limits<qint32>::max();
    return static_cast<qint32>(v.u);
}

enum class VertexRole { Coord, Normal, Color, Scalar, Label };

struct VertexProp {
    QString name;
    QString lower;
    PlyType type = PlyType::Unknown;
    int size = 0;
    VertexRole role = VertexRole::Scalar;
    int slot = 0;
};

struct VertexLayout {
    std::vector<VertexProp> props;
    QStringList scalarNames;
    QStringList labelNames;
    bool hasNormals = false;
    bool hasColors = false;
    int recordSize = 0;
};

struct VertexPoint {
    double coord[3] = {0.0, 0.0, 0.0};
    float normal[3] = {0.0f, 0.0f, 0.0f};
    quint8 color[3] = {255, 255, 255};
    std::vector<float> scalars;
    std::vector<qint32> labels;

    void reset(int scalarCount, int labelCount)
    {
        coord[0] = coord[1] = coord[2] = 0.0;
        normal[0] = normal[1] = normal[2] = 0.0f;
        color[0] = color[1] = color[2] = 255;
        scalars.assign(static_cast<size_t>(scalarCount), 0.0f);
        labels.assign(static_cast<size_t>(labelCount), 0);
    }
};

struct PlyAccum {
    std::vector<Vec3d> points;
    std::vector<Vec3f> normals;
    std::vector<Color3u8> colors;
    std::vector<std::vector<float>> scalars;
    std::vector<std::vector<qint32>> labels;
};

void applyVertexProp(const VertexProp& vp, const PropValue& val, VertexPoint* out)
{
    switch (vp.role) {
    case VertexRole::Coord:
        out->coord[vp.slot] = val.d;
        break;
    case VertexRole::Normal:
        out->normal[vp.slot] = static_cast<float>(val.d);
        break;
    case VertexRole::Color:
        out->color[vp.slot] = plyColorFromValue(vp.type, val);
        break;
    case VertexRole::Scalar:
        if (static_cast<size_t>(vp.slot) < out->scalars.size())
            out->scalars[static_cast<size_t>(vp.slot)] = static_cast<float>(val.d);
        break;
    case VertexRole::Label:
        if (static_cast<size_t>(vp.slot) < out->labels.size())
            out->labels[static_cast<size_t>(vp.slot)] = plyLabelFromValue(vp.type, val);
        break;
    }
}

bool emitPlyPoint(const VertexLayout& layout, const VertexPoint& vp, qint64 index,
                  PlyAccum* acc, QString* err)
{
    if (!std::isfinite(vp.coord[0]) || !std::isfinite(vp.coord[1]) ||
        !std::isfinite(vp.coord[2])) {
        *err = QStringLiteral("第 %1 个顶点坐标包含非有限值").arg(index + 1);
        return false;
    }
    if (layout.hasNormals && (!std::isfinite(vp.normal[0]) || !std::isfinite(vp.normal[1]) ||
                              !std::isfinite(vp.normal[2]))) {
        *err = QStringLiteral("第 %1 个顶点法线包含非有限值").arg(index + 1);
        return false;
    }
    acc->points.push_back({vp.coord[0], vp.coord[1], vp.coord[2]});
    if (layout.hasNormals)
        acc->normals.push_back({vp.normal[0], vp.normal[1], vp.normal[2]});
    if (layout.hasColors)
        acc->colors.push_back({vp.color[0], vp.color[1], vp.color[2]});
    for (size_t i = 0; i < acc->scalars.size(); ++i)
        acc->scalars[i].push_back(vp.scalars[i]);
    for (size_t i = 0; i < acc->labels.size(); ++i)
        acc->labels[i].push_back(vp.labels[i]);
    return true;
}

bool readNextNonEmptyLine(QFile& file, int* lineNo, QString* out, QString* rawOut = nullptr)
{
    while (!file.atEnd()) {
        const QByteArray raw = file.readLine();
        ++(*lineNo);
        if (rawOut)
            *rawOut = QString::fromUtf8(raw);
        QString line = QString::fromUtf8(raw);
        line.remove(QLatin1Char('\r'));
        line.remove(QLatin1Char('\n'));
        line = line.trimmed();
        if (line.isEmpty())
            continue;
        *out = line;
        return true;
    }
    return false;
}

bool skipAsciiElement(QFile& file, const Element& elem, int* lineNo, Reporter& rep,
                      const QString& path, QString* err)
{
    QString line;
    for (quint64 i = 0; i < elem.count; ++i) {
        if (rep.canceled()) {
            *err = QStringLiteral("已取消");
            return false;
        }
        if (!readNextNonEmptyLine(file, lineNo, &line)) {
            *err = QStringLiteral("PLY 文件元素 %1 的 ASCII 数据不完整（期望 %2 行，实际 %3 行）：%4")
                       .arg(elem.name)
                       .arg(elem.count)
                       .arg(i)
                       .arg(path);
            return false;
        }
    }
    return true;
}

bool skipBinaryElement(QFile& file, const Element& elem, bool bigEndian, Reporter& rep,
                       const QString& path, QString* err)
{
    bool hasList = false;
    quint64 fixedSize = 0;
    for (const Property& p : elem.props) {
        if (p.isList) {
            hasList = true;
        } else {
            fixedSize += static_cast<quint64>(typeSize(p.type));
        }
    }
    if (fixedSize > (64ULL * 1024ULL * 1024ULL)) {
        *err = QStringLiteral("PLY 元素 %1 的二进制记录长度过大：%2").arg(elem.name, path);
        return false;
    }
    const qint64 fileSize = file.size();
    if (!hasList) {
        const quint64 total = elem.count * fixedSize;
        const qint64 pos = file.pos();
        if (pos < 0 || static_cast<quint64>(fileSize - pos) < total) {
            *err = QStringLiteral("PLY 文件元素 %1 的二进制数据不完整（需要 %2 字节）：%3")
                       .arg(elem.name)
                       .arg(total)
                       .arg(path);
            return false;
        }
        if (!file.seek(pos + static_cast<qint64>(total))) {
            *err = QStringLiteral("PLY 文件跳过元素 %1 失败：%2").arg(elem.name, path);
            return false;
        }
        return true;
    }

    // Variable-length records (list properties). Walk record by record.
    for (quint64 i = 0; i < elem.count; ++i) {
        if ((i & 0xFFu) == 0 && rep.canceled()) {
            *err = QStringLiteral("已取消");
            return false;
        }
        for (const Property& p : elem.props) {
            if (p.isList) {
                const int csz = typeSize(p.countType);
                uint8_t cntBuf[8] = {};
                if (csz <= 0 || !readExact(file, reinterpret_cast<char*>(cntBuf), csz)) {
                    *err = QStringLiteral("PLY 文件元素 %1 的二进制数据不完整：%2")
                               .arg(elem.name, path);
                    return false;
                }
                const PropValue cnt = decodeBinaryPropValue(p.countType, cntBuf, bigEndian);
                quint64 itemCount = 0;
                if (isSignedType(p.countType)) {
                    if (cnt.i < 0) {
                        *err = QStringLiteral("PLY 文件元素 %1 的列表长度无效：%2")
                                   .arg(elem.name, path);
                        return false;
                    }
                    itemCount = static_cast<quint64>(cnt.i);
                } else {
                    itemCount = cnt.u;
                }
                const quint64 bytes = itemCount * static_cast<quint64>(typeSize(p.itemType));
                const qint64 pos = file.pos();
                if (pos < 0 || itemCount > (1ULL << 40) ||
                    static_cast<quint64>(fileSize - pos) < bytes) {
                    *err = QStringLiteral("PLY 文件元素 %1 的列表数据不完整：%2")
                               .arg(elem.name, path);
                    return false;
                }
                if (!file.seek(pos + static_cast<qint64>(bytes))) {
                    *err = QStringLiteral("PLY 文件跳过元素 %1 失败：%2").arg(elem.name, path);
                    return false;
                }
            } else {
                const int sz = typeSize(p.type);
                const qint64 pos = file.pos();
                if (sz <= 0 || pos < 0 || fileSize - pos < sz) {
                    *err = QStringLiteral("PLY 文件元素 %1 的二进制数据不完整：%2")
                               .arg(elem.name, path);
                    return false;
                }
                if (!file.seek(pos + sz)) {
                    *err = QStringLiteral("PLY 文件跳过元素 %1 失败：%2").arg(elem.name, path);
                    return false;
                }
            }
        }
    }
    return true;
}

bool prepareVertexLayout(const Element& vertexElem, VertexLayout* layout, QString* err)
{
    layout->props.clear();
    layout->scalarNames.clear();
    layout->labelNames.clear();
    layout->hasNormals = false;
    layout->hasColors = false;
    layout->recordSize = 0;

    QSet<QString> seen;
    std::vector<VertexProp> props;
    props.reserve(vertexElem.props.size());
    for (const Property& p : vertexElem.props) {
        if (p.isList) {
            *err = QStringLiteral("PLY vertex 元素不支持列表属性：%1").arg(p.name);
            return false;
        }
        if (p.name.isEmpty()) {
            *err = QStringLiteral("PLY vertex 元素存在空属性名");
            return false;
        }
        const QString lower = p.name.toLower();
        if (seen.contains(lower)) {
            *err = QStringLiteral("PLY vertex 元素属性名重复：%1").arg(p.name);
            return false;
        }
        seen.insert(lower);
        VertexProp vp;
        vp.name = p.name;
        vp.lower = lower;
        vp.type = p.type;
        vp.size = typeSize(p.type);
        if (vp.size <= 0) {
            *err = QStringLiteral("PLY vertex 属性 %1 的类型无效").arg(p.name);
            return false;
        }
        props.push_back(vp);
    }

    auto findLower = [&](const QString& name) -> int {
        for (size_t i = 0; i < props.size(); ++i) {
            if (props[i].lower == name)
                return static_cast<int>(i);
        }
        return -1;
    };

    const int ix = findLower(QStringLiteral("x"));
    const int iy = findLower(QStringLiteral("y"));
    const int iz = findLower(QStringLiteral("z"));
    if (ix < 0 || iy < 0 || iz < 0) {
        *err = QStringLiteral("PLY vertex 元素缺少 x/y/z 坐标属性");
        return false;
    }

    const int inx = findLower(QStringLiteral("nx"));
    const int iny = findLower(QStringLiteral("ny"));
    const int inz = findLower(QStringLiteral("nz"));
    const bool normalsOk = inx >= 0 && iny >= 0 && inz >= 0 &&
                           isFloatType(props[static_cast<size_t>(inx)].type) &&
                           isFloatType(props[static_cast<size_t>(iny)].type) &&
                           isFloatType(props[static_cast<size_t>(inz)].type);

    const int ir = findLower(QStringLiteral("red"));
    const int ig = findLower(QStringLiteral("green"));
    const int ib = findLower(QStringLiteral("blue"));
    const bool colorsOk = ir >= 0 && ig >= 0 && ib >= 0 &&
                          !isFloatType(props[static_cast<size_t>(ir)].type) &&
                          !isFloatType(props[static_cast<size_t>(ig)].type) &&
                          !isFloatType(props[static_cast<size_t>(ib)].type);

    layout->hasNormals = normalsOk;
    layout->hasColors = colorsOk;

    // Default roles.
    for (VertexProp& vp : props) {
        if (isFloatType(vp.type))
            vp.role = VertexRole::Scalar;
        else
            vp.role = VertexRole::Label;
    }
    props[static_cast<size_t>(ix)].role = VertexRole::Coord;
    props[static_cast<size_t>(ix)].slot = 0;
    props[static_cast<size_t>(iy)].role = VertexRole::Coord;
    props[static_cast<size_t>(iy)].slot = 1;
    props[static_cast<size_t>(iz)].role = VertexRole::Coord;
    props[static_cast<size_t>(iz)].slot = 2;
    if (normalsOk) {
        props[static_cast<size_t>(inx)].role = VertexRole::Normal;
        props[static_cast<size_t>(inx)].slot = 0;
        props[static_cast<size_t>(iny)].role = VertexRole::Normal;
        props[static_cast<size_t>(iny)].slot = 1;
        props[static_cast<size_t>(inz)].role = VertexRole::Normal;
        props[static_cast<size_t>(inz)].slot = 2;
    }
    if (colorsOk) {
        props[static_cast<size_t>(ir)].role = VertexRole::Color;
        props[static_cast<size_t>(ir)].slot = 0;
        props[static_cast<size_t>(ig)].role = VertexRole::Color;
        props[static_cast<size_t>(ig)].slot = 1;
        props[static_cast<size_t>(ib)].role = VertexRole::Color;
        props[static_cast<size_t>(ib)].slot = 2;
    }

    quint64 recordSize = 0;
    for (VertexProp& vp : props) {
        recordSize += static_cast<quint64>(vp.size);
        if (vp.role == VertexRole::Scalar) {
            vp.slot = layout->scalarNames.size();
            layout->scalarNames.append(vp.name);
        } else if (vp.role == VertexRole::Label) {
            vp.slot = layout->labelNames.size();
            layout->labelNames.append(vp.name);
        }
    }
    if (recordSize > (64ULL * 1024ULL * 1024ULL)) {
        *err = QStringLiteral("PLY vertex 二进制记录长度过大");
        return false;
    }
    layout->recordSize = static_cast<int>(recordSize);
    layout->props = std::move(props);
    return true;
}

} // namespace

LoadResult loadPly(const QString& path, const ProgressCallback& progress,
                   const CancelCallback& cancel)
{
    Reporter rep(progress, cancel);
    if (rep.canceled())
        return {nullptr, QString(), true};
    rep.report(0.0f, QStringLiteral("读取 PLY 文件"));

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        return {nullptr,
                QStringLiteral("无法打开 PLY 文件：%1（%2）").arg(path, file.errorString()), false};
    }

    const QRegularExpression wsRe(QStringLiteral("\\s+"));
    int lineNo = 0;
    QByteArray firstRaw = file.readLine();
    ++lineNo;
    if (firstRaw.isEmpty()) {
        return {nullptr, QStringLiteral("不是有效的 PLY 文件（文件为空）：%1").arg(path), false};
    }
    QString firstLine = QString::fromUtf8(firstRaw);
    if (firstLine.startsWith(QChar(0xFEFF)))
        firstLine.remove(0, 1);
    firstLine.remove(QLatin1Char('\r'));
    firstLine.remove(QLatin1Char('\n'));
    if (firstLine.trimmed() != QLatin1String("ply")) {
        return {nullptr,
                QStringLiteral("不是有效的 PLY 文件（缺少 ply 文件头）：%1").arg(path), false};
    }

    PlyFormat format = PlyFormat::Unknown;
    bool formatSeen = false;
    bool endHeaderSeen = false;
    std::vector<Element> elements;
    int headerLines = 1;
    while (!file.atEnd()) {
        if (++headerLines > 100000) {
            return {nullptr, QStringLiteral("PLY 文件头部过长或缺少 end_header：%1").arg(path),
                    false};
        }
        const QByteArray raw = file.readLine();
        ++lineNo;
        QString line = QString::fromUtf8(raw);
        line.remove(QLatin1Char('\r'));
        line.remove(QLatin1Char('\n'));
        line = line.trimmed();
        if (line.isEmpty())
            continue;
        const QStringList tok = line.split(wsRe, Qt::SkipEmptyParts);
        if (tok.isEmpty())
            continue;
        const QString key = tok.at(0);
        if (key == QLatin1String("format")) {
            if (tok.size() < 2) {
                return {nullptr, QStringLiteral("PLY 第 %1 行：format 定义无效").arg(lineNo), false};
            }
            const QString mode = tok.at(1).toLower();
            if (mode == QLatin1String("ascii"))
                format = PlyFormat::Ascii;
            else if (mode == QLatin1String("binary_little_endian"))
                format = PlyFormat::BinaryLE;
            else if (mode == QLatin1String("binary_big_endian"))
                format = PlyFormat::BinaryBE;
            else {
                return {nullptr,
                        QStringLiteral("不支持的 PLY 格式：%1（仅支持 ascii、binary_little_endian、"
                                       "binary_big_endian）")
                            .arg(tok.at(1)),
                        false};
            }
            formatSeen = true;
        } else if (key == QLatin1String("comment") || key == QLatin1String("obj_info")) {
            // ignore
        } else if (key == QLatin1String("element")) {
            if (tok.size() < 3) {
                return {nullptr,
                        QStringLiteral("PLY 第 %1 行：element 定义不完整").arg(lineNo), false};
            }
            bool ok = false;
            const qulonglong count = tok.at(2).toULongLong(&ok, 10);
            if (!ok || count > 1000000000ULL) {
                return {nullptr,
                        QStringLiteral("PLY 第 %1 行：element 数量无效").arg(lineNo), false};
            }
            Element e;
            e.name = tok.at(1);
            e.count = count;
            elements.push_back(std::move(e));
        } else if (key == QLatin1String("property")) {
            if (elements.empty()) {
                return {nullptr,
                        QStringLiteral("PLY 第 %1 行：property 出现在 element 之前").arg(lineNo),
                        false};
            }
            Property p;
            if (tok.size() >= 2 && tok.at(1).toLower() == QLatin1String("list")) {
                if (tok.size() < 5) {
                    return {nullptr,
                            QStringLiteral("PLY 第 %1 行：list 属性定义不完整").arg(lineNo), false};
                }
                p.isList = true;
                p.countType = parseType(tok.at(2));
                p.itemType = parseType(tok.at(3));
                p.type = p.itemType;
                p.name = tok.at(4);
                if (p.countType == PlyType::Unknown || p.itemType == PlyType::Unknown) {
                    return {nullptr,
                            QStringLiteral("PLY 第 %1 行：不支持的列表属性类型").arg(lineNo),
                            false};
                }
            } else {
                if (tok.size() < 3) {
                    return {nullptr,
                            QStringLiteral("PLY 第 %1 行：property 定义不完整").arg(lineNo), false};
                }
                p.type = parseType(tok.at(1));
                p.name = tok.at(2);
                if (p.type == PlyType::Unknown) {
                    return {nullptr,
                            QStringLiteral("PLY 第 %1 行：不支持的属性类型 %2")
                                .arg(lineNo)
                                .arg(tok.at(1)),
                            false};
                }
            }
            if (p.name.isEmpty()) {
                return {nullptr, QStringLiteral("PLY 第 %1 行：属性名为空").arg(lineNo), false};
            }
            for (const Property& existing : elements.back().props) {
                if (existing.name == p.name) {
                    return {nullptr,
                            QStringLiteral("PLY 第 %1 行：属性名重复：%2").arg(lineNo).arg(p.name),
                            false};
                }
            }
            elements.back().props.push_back(std::move(p));
        } else if (key == QLatin1String("end_header")) {
            endHeaderSeen = true;
            break;
        }
        // Unknown header keywords are ignored.
    }

    if (!endHeaderSeen) {
        return {nullptr, QStringLiteral("PLY 文件缺少 end_header（文件损坏）：%1").arg(path), false};
    }
    if (!formatSeen) {
        return {nullptr, QStringLiteral("PLY 文件缺少 format 定义：%1").arg(path), false};
    }

    const Element* vertexElem = nullptr;
    for (const Element& e : elements) {
        if (e.name == QLatin1String("vertex")) {
            if (vertexElem != nullptr) {
                return {nullptr, QStringLiteral("PLY 文件存在多个 vertex 元素：%1").arg(path),
                        false};
            }
            vertexElem = &e;
        }
    }
    if (vertexElem == nullptr) {
        return {nullptr, QStringLiteral("PLY 文件缺少 vertex 元素：%1").arg(path), false};
    }
    if (vertexElem->count > kMaxPoints) {
        return {nullptr,
                QStringLiteral("PLY 顶点数（%1）超过上限 %2：%3")
                    .arg(vertexElem->count)
                    .arg(kMaxPoints)
                    .arg(path),
                false};
    }

    VertexLayout layout;
    QString layoutErr;
    if (!prepareVertexLayout(*vertexElem, &layout, &layoutErr))
        return {nullptr, QStringLiteral("%1（%2）").arg(layoutErr, path), false};

    PlyAccum acc;
    acc.scalars.resize(static_cast<size_t>(layout.scalarNames.size()));
    acc.labels.resize(static_cast<size_t>(layout.labelNames.size()));
    const qint64 reserveEstimate = static_cast<qint64>(
        std::min<quint64>(vertexElem->count, 1000000ULL));
    acc.points.reserve(static_cast<size_t>(reserveEstimate));
    if (layout.hasNormals)
        acc.normals.reserve(static_cast<size_t>(reserveEstimate));
    if (layout.hasColors)
        acc.colors.reserve(static_cast<size_t>(reserveEstimate));
    for (auto& v : acc.scalars)
        v.reserve(static_cast<size_t>(reserveEstimate));
    for (auto& v : acc.labels)
        v.reserve(static_cast<size_t>(reserveEstimate));

    QString err;
    VertexPoint vp;
    const bool binary = format != PlyFormat::Ascii;
    const bool bigEndian = format == PlyFormat::BinaryBE;
    qint64 vertexEmitted = 0;

    for (const Element& elem : elements) {
        if (rep.canceled())
            return {nullptr, QString(), true};
        if (elem.name == QLatin1String("vertex")) {
            const quint64 count = elem.count;
            if (!binary) {
                for (quint64 i = 0; i < count; ++i) {
                    if (rep.canceled())
                        return {nullptr, QString(), true};
                    QString line;
                    if (!readNextNonEmptyLine(file, &lineNo, &line)) {
                        return {nullptr,
                                QStringLiteral("PLY ASCII 顶点数据不完整（期望 %1 行，实际 %2 行）：%3")
                                    .arg(count)
                                    .arg(i)
                                    .arg(path),
                                false};
                    }
                    const QStringList tokens = line.split(wsRe, Qt::SkipEmptyParts);
                    if (tokens.size() != static_cast<int>(layout.props.size())) {
                        return {nullptr,
                                QStringLiteral("PLY 第 %1 行：顶点属性数量不符（期望 %2，实际 %3）")
                                    .arg(lineNo)
                                    .arg(layout.props.size())
                                    .arg(tokens.size()),
                                false};
                    }
                    vp.reset(layout.scalarNames.size(), layout.labelNames.size());
                    for (size_t pi = 0; pi < layout.props.size(); ++pi) {
                        PropValue pv;
                        QString perr;
                        if (!parseAsciiPropValue(layout.props[pi].type, tokens.at(static_cast<int>(pi)),
                                                &pv, &perr)) {
                            return {nullptr,
                                    QStringLiteral("PLY 第 %1 行属性 %2：%3")
                                        .arg(lineNo)
                                        .arg(layout.props[pi].name, perr),
                                    false};
                        }
                        applyVertexProp(layout.props[pi], pv, &vp);
                    }
                    if (!emitPlyPoint(layout, vp, static_cast<qint64>(i), &acc, &err))
                        return {nullptr, QStringLiteral("PLY 文件 %1：%2").arg(path, err), false};
                    ++vertexEmitted;
                    if ((vertexEmitted & 0x3FF) == 0 && count > 0) {
                        const float frac = 0.05f + 0.9f * static_cast<float>(
                                                               static_cast<double>(vertexEmitted) /
                                                               static_cast<double>(count));
                        rep.report(frac, QStringLiteral("解析 PLY 顶点"));
                    }
                }
            } else {
                const qint64 pos = file.pos();
                const quint64 needed =
                    count * static_cast<quint64>(layout.recordSize);
                if (layout.recordSize <= 0 ||
                    (count > 0 && (needed / static_cast<quint64>(layout.recordSize) != count ||
                                   pos < 0 || static_cast<quint64>(file.size() - pos) < needed))) {
                    return {nullptr,
                            QStringLiteral("PLY 二进制顶点数据不完整（需要 %1 字节，文件剩余 %2 字节）：%3")
                                .arg(needed)
                                .arg(pos >= 0 ? file.size() - pos : 0)
                                .arg(path),
                            false};
                }
                const int recordsPerChunk =
                    std::max(1, std::min(4096, 65536 / std::max(1, layout.recordSize)));
                std::vector<uint8_t> buffer(static_cast<size_t>(recordsPerChunk) *
                                            static_cast<size_t>(layout.recordSize));
                quint64 processed = 0;
                while (processed < count) {
                    if (rep.canceled())
                        return {nullptr, QString(), true};
                    const quint64 records =
                        std::min<quint64>(static_cast<quint64>(recordsPerChunk), count - processed);
                    const qint64 bytes =
                        static_cast<qint64>(records) * layout.recordSize;
                    if (!readExact(file, reinterpret_cast<char*>(buffer.data()), bytes)) {
                        return {nullptr,
                                QStringLiteral("PLY 二进制顶点数据读取失败（已读取 %1/%2 个顶点）：%3")
                                    .arg(processed)
                                    .arg(count)
                                    .arg(path),
                                false};
                    }
                    for (quint64 r = 0; r < records; ++r) {
                        if (rep.canceled())
                            return {nullptr, QString(), true};
                        const uint8_t* ptr = buffer.data() +
                                             static_cast<size_t>(r) *
                                                 static_cast<size_t>(layout.recordSize);
                        vp.reset(layout.scalarNames.size(), layout.labelNames.size());
                        for (const VertexProp& prop : layout.props) {
                            const PropValue pv = decodeBinaryPropValue(prop.type, ptr, bigEndian);
                            applyVertexProp(prop, pv, &vp);
                            ptr += prop.size;
                        }
                        if (!emitPlyPoint(layout, vp, static_cast<qint64>(processed + r), &acc,
                                          &err)) {
                            return {nullptr, QStringLiteral("PLY 文件 %1：%2").arg(path, err),
                                    false};
                        }
                    }
                    processed += records;
                    vertexEmitted += static_cast<qint64>(records);
                    if (count > 0) {
                        const float frac = 0.05f + 0.9f * static_cast<float>(
                                                               static_cast<double>(processed) /
                                                               static_cast<double>(count));
                        rep.report(frac, QStringLiteral("解析 PLY 顶点"));
                    }
                }
            }
        } else {
            // Skip non-vertex elements.
            if (!binary) {
                if (!skipAsciiElement(file, elem, &lineNo, rep, path, &err)) {
                    if (rep.canceled())
                        return {nullptr, QString(), true};
                    return {nullptr, err, false};
                }
            } else {
                if (!skipBinaryElement(file, elem, bigEndian, rep, path, &err)) {
                    if (rep.canceled())
                        return {nullptr, QString(), true};
                    return {nullptr, err, false};
                }
            }
        }
    }

    if (rep.canceled())
        return {nullptr, QString(), true};

    PointCloudBuilder builder;
    builder.setWorldPoints(acc.points, true);
    if (layout.hasNormals)
        builder.setNormals(acc.normals);
    if (layout.hasColors)
        builder.setColors(acc.colors);
    for (int i = 0; i < layout.scalarNames.size(); ++i)
        builder.setScalar(layout.scalarNames.at(i), acc.scalars[static_cast<size_t>(i)]);
    for (int i = 0; i < layout.labelNames.size(); ++i)
        builder.setLabels(layout.labelNames.at(i), acc.labels[static_cast<size_t>(i)]);

    PointCloudData::Ptr data = builder.build(&err);
    if (!data) {
        if (err.isEmpty())
            err = QStringLiteral("构建点云数据失败");
        return {nullptr, QStringLiteral("PLY 文件 %1：%2").arg(path, err), false};
    }
    rep.report(1.0f, QStringLiteral("读取完成"));
    return {data, QString(), false};
}

bool savePly(const QString& path, const PointCloudData& data, QString* error,
             const ProgressCallback& progress, const CancelCallback& cancel)
{
    Reporter rep(progress, cancel);
    if (rep.canceled()) {
        setError(error, QStringLiteral("已取消"));
        return false;
    }
    rep.report(0.0f, QStringLiteral("写入 PLY 文件"));

    const size_t n = data.size();
    const bool hasNormals = data.hasNormals() && data.normals().size() == n && n > 0;
    const bool hasColors = data.hasColors() && data.colors().size() == n && n > 0;

    QStringList scalarNames;
    for (const QString& f : data.scalarFields()) {
        if (data.scalars(f).size() == n)
            scalarNames.push_back(f);
    }
    QStringList labelNames;
    for (const QString& f : data.labelFields()) {
        if (data.labels(f).size() == n)
            labelNames.push_back(f);
    }

    QString header;
    header += QStringLiteral("ply\n");
    header += QStringLiteral("format binary_little_endian 1.0\n");
    header += QStringLiteral("comment Generated by PCViewer\n");
    header += QStringLiteral("element vertex %1\n").arg(n);
    auto addProp = [&header](const QString& type, const QString& name) {
        header += QStringLiteral("property %1 %2\n").arg(type, name);
    };
    addProp(QStringLiteral("double"), QStringLiteral("x"));
    addProp(QStringLiteral("double"), QStringLiteral("y"));
    addProp(QStringLiteral("double"), QStringLiteral("z"));
    if (hasNormals) {
        addProp(QStringLiteral("double"), QStringLiteral("nx"));
        addProp(QStringLiteral("double"), QStringLiteral("ny"));
        addProp(QStringLiteral("double"), QStringLiteral("nz"));
    }
    if (hasColors) {
        addProp(QStringLiteral("uchar"), QStringLiteral("red"));
        addProp(QStringLiteral("uchar"), QStringLiteral("green"));
        addProp(QStringLiteral("uchar"), QStringLiteral("blue"));
    }
    for (const QString& f : scalarNames)
        addProp(QStringLiteral("float"), f);
    for (const QString& f : labelNames)
        addProp(QStringLiteral("int"), f);
    header += QStringLiteral("end_header\n");

    AtomicFileWriter out(path);
    if (!out.open()) {
        setError(error, QStringLiteral("无法写入 PLY 文件：%1（%2）").arg(path, out.errorString()));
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
    for (const QString& f : scalarNames)
        scalarVecs.push_back(&data.scalars(f));
    std::vector<const std::vector<qint32>*> labelVecs;
    for (const QString& f : labelNames)
        labelVecs.push_back(&data.labels(f));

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
        appendLE64(chunk, doubleToBits(origin.x + static_cast<double>(p.x)));
        appendLE64(chunk, doubleToBits(origin.y + static_cast<double>(p.y)));
        appendLE64(chunk, doubleToBits(origin.z + static_cast<double>(p.z)));
        if (hasNormals) {
            const Vec3f& nrm = (*normals)[i];
            appendLE64(chunk, doubleToBits(static_cast<double>(nrm.x)));
            appendLE64(chunk, doubleToBits(static_cast<double>(nrm.y)));
            appendLE64(chunk, doubleToBits(static_cast<double>(nrm.z)));
        }
        if (hasColors) {
            const Color3u8& c = (*colors)[i];
            appendLE8(chunk, c.r);
            appendLE8(chunk, c.g);
            appendLE8(chunk, c.b);
        }
        for (const std::vector<float>* vec : scalarVecs) {
            const float v = i < vec->size() ? (*vec)[i] : 0.0f;
            appendLE32(chunk, floatToBits(v));
        }
        for (const std::vector<qint32>* vec : labelVecs) {
            const qint32 v = i < vec->size() ? (*vec)[i] : 0;
            appendLE32(chunk, static_cast<quint32>(static_cast<qint32>(v)));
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
                rep.report(frac, QStringLiteral("写入 PLY 数据"));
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
        setError(error, QStringLiteral("无法写入 PLY 文件：%1（%2）").arg(path, out.errorString()));
        return false;
    }
    rep.report(1.0f, QStringLiteral("写入完成"));
    return true;
}

} // namespace pcv::io::detail
