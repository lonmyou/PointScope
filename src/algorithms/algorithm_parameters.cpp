#include "pcv/core/point_cloud.h"
#include "pcv/algorithms/registry.h"

#include <cmath>

namespace pcv::algo {

namespace {

const ParamSpec* findParam(const AlgorithmSpec& spec, const QString& id)
{
    for (const ParamSpec& param : spec.params) {
        if (param.id == id)
            return &param;
    }
    return nullptr;
}

} // namespace

QVariant paramValue(const AlgorithmSpec& spec, const QVariantMap& params, const QString& id)
{
    const ParamSpec* specParam = findParam(spec, id);
    if (specParam) {
        if (params.contains(id)) {
            const QVariant value = params.value(id);
            if (value.isValid())
                return value;
        }
        return specParam->defaultValue;
    }
    return params.value(id);
}

double doubleParam(const AlgorithmSpec& spec, const QVariantMap& params, const QString& id)
{
    const QVariant value = paramValue(spec, params, id);
    bool ok = false;
    const double result = value.toDouble(&ok);
    if (ok && std::isfinite(result))
        return result;

    const ParamSpec* specParam = findParam(spec, id);
    if (specParam) {
        bool fallbackOk = false;
        const double fallback = specParam->defaultValue.toDouble(&fallbackOk);
        if (fallbackOk)
            return fallback;
    }
    return 0.0;
}

int intParam(const AlgorithmSpec& spec, const QVariantMap& params, const QString& id)
{
    const QVariant value = paramValue(spec, params, id);
    bool ok = false;
    const int result = value.toInt(&ok);
    if (ok)
        return result;

    const ParamSpec* specParam = findParam(spec, id);
    if (specParam) {
        bool fallbackOk = false;
        const int fallback = specParam->defaultValue.toInt(&fallbackOk);
        if (fallbackOk)
            return fallback;
    }
    return 0;
}

bool boolParam(const AlgorithmSpec& spec, const QVariantMap& params, const QString& id)
{
    const QVariant value = paramValue(spec, params, id);
    if (!value.isValid())
        return false;
    const int typeId = value.typeId();
    if (typeId == QMetaType::Bool)
        return value.toBool();
    if (typeId == QMetaType::Int || typeId == QMetaType::UInt || typeId == QMetaType::LongLong ||
        typeId == QMetaType::ULongLong || typeId == QMetaType::Short ||
        typeId == QMetaType::UShort || typeId == QMetaType::Long || typeId == QMetaType::ULong ||
        typeId == QMetaType::Float || typeId == QMetaType::Double) {
        bool ok = false;
        const double numeric = value.toDouble(&ok);
        if (ok)
            return numeric != 0.0;
    }
    return value.toBool();
}

} // namespace pcv::algo
