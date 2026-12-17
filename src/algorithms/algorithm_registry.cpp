#include "pcv/core/point_cloud.h"
#include "pcv/algorithms/registry.h"

#include <QHash>
#include <QMetaType>

#include <cmath>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>

namespace pcv::algo {

namespace {

QString formatNumber(double value)
{
    return QString::number(value, 'g', 12);
}

bool isIntegerType(int typeId)
{
    return typeId == QMetaType::Int || typeId == QMetaType::UInt ||
           typeId == QMetaType::LongLong || typeId == QMetaType::ULongLong ||
           typeId == QMetaType::Short || typeId == QMetaType::UShort ||
           typeId == QMetaType::Long || typeId == QMetaType::ULong ||
           typeId == QMetaType::Char || typeId == QMetaType::UChar ||
           typeId == QMetaType::SChar || typeId == QMetaType::Bool;
}

bool isFloatType(int typeId)
{
    return typeId == QMetaType::Double || typeId == QMetaType::Float;
}

bool toIntegral(const QVariant& value, qlonglong* out)
{
    const int typeId = value.typeId();
    if (typeId == QMetaType::Bool) {
        *out = value.toBool() ? 1 : 0;
        return true;
    }
    if (isIntegerType(typeId)) {
        bool ok = false;
        const qlonglong converted = value.toLongLong(&ok);
        if (!ok)
            return false;
        *out = converted;
        return true;
    }
    if (isFloatType(typeId)) {
        bool ok = false;
        const double d = value.toDouble(&ok);
        if (!ok || !std::isfinite(d) || std::floor(d) != d)
            return false;
        if (d < static_cast<double>(std::numeric_limits<qlonglong>::min()) ||
            d > static_cast<double>(std::numeric_limits<qlonglong>::max()))
            return false;
        *out = static_cast<qlonglong>(d);
        return true;
    }
    return false;
}

bool toDouble(const QVariant& value, double* out)
{
    const int typeId = value.typeId();
    if (!isIntegerType(typeId) && !isFloatType(typeId))
        return false;
    if (typeId == QMetaType::Bool)
        return false;
    bool ok = false;
    const double d = value.toDouble(&ok);
    if (!ok || !std::isfinite(d))
        return false;
    *out = d;
    return true;
}

} // namespace

struct AlgorithmRegistry::Private {
    struct Entry {
        AlgorithmSpec spec;
        AlgorithmFactory factory;
    };

    mutable std::mutex mutex;
    QList<QString> order;
    QHash<QString, std::shared_ptr<Entry>> entries;
};

AlgorithmRegistry::AlgorithmRegistry() : d(new Private)
{
}

AlgorithmRegistry::~AlgorithmRegistry() = default;

AlgorithmRegistry& AlgorithmRegistry::instance()
{
    static AlgorithmRegistry registry;
    return registry;
}

void AlgorithmRegistry::registerAlgorithm(AlgorithmSpec spec, AlgorithmFactory factory)
{
    if (spec.id.trimmed().isEmpty() || !factory)
        return;

    std::lock_guard<std::mutex> lock(d->mutex);
    auto it = d->entries.find(spec.id);
    if (it != d->entries.end()) {
        it.value()->spec = spec;
        it.value()->factory = std::move(factory);
        return;
    }
    auto entry = std::make_shared<Private::Entry>();
    entry->spec = spec;
    entry->factory = std::move(factory);
    d->entries.insert(spec.id, entry);
    d->order.append(spec.id);
}

bool AlgorithmRegistry::contains(const QString& id) const
{
    std::lock_guard<std::mutex> lock(d->mutex);
    return d->entries.contains(id);
}

QList<AlgorithmSpec> AlgorithmRegistry::specifications() const
{
    std::lock_guard<std::mutex> lock(d->mutex);
    QList<AlgorithmSpec> result;
    result.reserve(d->order.size());
    for (const QString& id : d->order) {
        auto it = d->entries.find(id);
        if (it != d->entries.end())
            result.append(it.value()->spec);
    }
    return result;
}

QList<AlgorithmSpec> AlgorithmRegistry::specificationsByCategory(const QString& category) const
{
    std::lock_guard<std::mutex> lock(d->mutex);
    QList<AlgorithmSpec> result;
    for (const QString& id : d->order) {
        auto it = d->entries.find(id);
        if (it != d->entries.end() && it.value()->spec.category == category)
            result.append(it.value()->spec);
    }
    return result;
}

const AlgorithmSpec* AlgorithmRegistry::specification(const QString& id) const
{
    std::lock_guard<std::mutex> lock(d->mutex);
    auto it = d->entries.find(id);
    if (it == d->entries.end())
        return nullptr;
    return &it.value()->spec;
}

bool AlgorithmRegistry::validateRequest(const QString& id, const QVariantMap& params,
                                        const PointCloudData::Ptr& input,
                                        const PointCloudData::Ptr& target, QString* error) const
{
    auto fail = [error](const QString& message) {
        if (error)
            *error = message;
        return false;
    };

    {
        std::lock_guard<std::mutex> lock(d->mutex);
        auto it = d->entries.find(id);
        if (it == d->entries.end())
            return fail(id.trimmed().isEmpty() ? QStringLiteral("算法标识不能为空")
                                               : QStringLiteral("未知算法：%1").arg(id));
        const AlgorithmSpec spec = it.value()->spec; // copy under lock

        if (!input)
            return fail(QStringLiteral("输入点云为空或不存在"));
        if (spec.requiresTargetLayer && !target)
            return fail(QStringLiteral("目标点云为空或不存在"));

        for (const ParamSpec& param : spec.params) {
            QVariant raw;
            if (params.contains(param.id)) {
                raw = params.value(param.id);
                if (!raw.isValid())
                    return fail(QStringLiteral("参数 %1 的值无效").arg(param.id));
            } else {
                raw = param.defaultValue;
                if (!raw.isValid())
                    return fail(QStringLiteral("参数 %1 缺少默认值").arg(param.id));
            }

            switch (param.type) {
            case ParamType::Double: {
                double value = 0.0;
                if (!toDouble(raw, &value))
                    return fail(QStringLiteral("参数 %1 必须是有限数值").arg(param.id));
                if (param.minimum.isValid()) {
                    bool ok = false;
                    const double minimum = param.minimum.toDouble(&ok);
                    if (ok && value < minimum) {
                        return fail(QStringLiteral("参数 %1 不能小于 %2")
                                        .arg(param.id, formatNumber(minimum)));
                    }
                }
                if (param.maximum.isValid()) {
                    bool ok = false;
                    const double maximum = param.maximum.toDouble(&ok);
                    if (ok && value > maximum) {
                        return fail(QStringLiteral("参数 %1 不能大于 %2")
                                        .arg(param.id, formatNumber(maximum)));
                    }
                }
                break;
            }
            case ParamType::Int: {
                qlonglong value = 0;
                if (!toIntegral(raw, &value))
                    return fail(QStringLiteral("参数 %1 必须是整数").arg(param.id));
                if (value < std::numeric_limits<int>::min() ||
                    value > std::numeric_limits<int>::max())
                    return fail(QStringLiteral("参数 %1 超出整数范围").arg(param.id));
                if (param.minimum.isValid()) {
                    const double minimum = param.minimum.toDouble();
                    if (static_cast<double>(value) < minimum) {
                        return fail(QStringLiteral("参数 %1 不能小于 %2")
                                        .arg(param.id, formatNumber(minimum)));
                    }
                }
                if (param.maximum.isValid()) {
                    const double maximum = param.maximum.toDouble();
                    if (static_cast<double>(value) > maximum) {
                        return fail(QStringLiteral("参数 %1 不能大于 %2")
                                        .arg(param.id, formatNumber(maximum)));
                    }
                }
                break;
            }
            case ParamType::Enum: {
                qlonglong index = 0;
                if (!toIntegral(raw, &index))
                    return fail(QStringLiteral("参数 %1 必须是整数枚举索引").arg(param.id));
                if (index < 0 || (!param.enumLabels.isEmpty() &&
                                  index >= static_cast<qlonglong>(param.enumLabels.size())))
                    return fail(QStringLiteral("参数 %1 的枚举索引超出范围").arg(param.id));
                break;
            }
            case ParamType::Bool: {
                qlonglong flag = 0;
                if (!toIntegral(raw, &flag))
                    return fail(QStringLiteral("参数 %1 必须是布尔值或整数").arg(param.id));
                break;
            }
            }
        }
        return true;
    }
}

AlgorithmResult AlgorithmRegistry::execute(const QString& id, const AlgorithmRequest& request,
                                           const PointCloudData::Ptr& input,
                                           const PointCloudData::Ptr& target,
                                           const ProgressCallback& progress,
                                           const CancelCallback& cancel) const
{
    QString error;
    if (!validateRequest(id, request.params, input, target, &error))
        return AlgorithmResult::failure(error);

    AlgorithmFactory factory;
    {
        std::lock_guard<std::mutex> lock(d->mutex);
        auto it = d->entries.find(id);
        if (it == d->entries.end())
            return AlgorithmResult::failure(QStringLiteral("未知算法：%1").arg(id));
        factory = it.value()->factory;
    }
    if (!factory)
        return AlgorithmResult::failure(QStringLiteral("算法 %1 未提供实现").arg(id));

    AlgorithmResult result;
    try {
        result = factory(request, input, target, progress, cancel);
    } catch (const std::exception& ex) {
        return AlgorithmResult::failure(QStringLiteral("算法执行异常：%1").arg(QString::fromUtf8(ex.what())));
    } catch (...) {
        return AlgorithmResult::failure(QStringLiteral("算法执行发生未知异常"));
    }

    if (result.success && !result.output.data) {
        result.success = false;
        result.error = QStringLiteral("算法执行成功但未产生有效输出数据");
        result.output = AlgorithmOutput();
    }
    return result;
}

} // namespace pcv::algo
