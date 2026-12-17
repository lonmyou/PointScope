#pragma once

#include "pcv/algorithms/algorithm.h"

#include <memory>

namespace pcv::algo {

/**
 * Process-wide algorithm registry.
 * Registration and lookup are GUI-thread operations performed during startup. Execution is
 * thread-safe as long as no registration happens concurrently with execute().
 */
class AlgorithmRegistry {
public:
    static AlgorithmRegistry& instance();

    /** Registers (or replaces) an algorithm under spec.id. Empty id/spec or null factory ignored. */
    void registerAlgorithm(AlgorithmSpec spec, AlgorithmFactory factory);
    bool contains(const QString& id) const;
    /** Registration order. */
    QList<AlgorithmSpec> specifications() const;
    QList<AlgorithmSpec> specificationsByCategory(const QString& category) const;
    /** Returns nullptr when unknown. Pointer remains valid until the next registration. */
    const AlgorithmSpec* specification(const QString& id) const;

    /**
     * Validates request: algorithm exists; input non-null; target non-null when
     * requiresTargetLayer; all params exist, have the right type and respect min/max/enum range.
     * Missing params use the ParamSpec default for type/range checks. Sets *error on failure.
     */
    bool validateRequest(const QString& id, const QVariantMap& params,
                         const PointCloudData::Ptr& input, const PointCloudData::Ptr& target,
                         QString* error = nullptr) const;

    /**
     * Validates then invokes the factory. Catches std::exception and unknown exceptions and
     * converts them to failure results. Returns failure when validation fails. A successful
     * result must contain non-null output.data.
     */
    AlgorithmResult execute(const QString& id, const AlgorithmRequest& request,
                            const PointCloudData::Ptr& input,
                            const PointCloudData::Ptr& target,
                            const ProgressCallback& progress = {},
                            const CancelCallback& cancel = {}) const;

private:
    AlgorithmRegistry();
    ~AlgorithmRegistry();
    AlgorithmRegistry(const AlgorithmRegistry&) = delete;
    AlgorithmRegistry& operator=(const AlgorithmRegistry&) = delete;
    struct Private;
    std::unique_ptr<Private> d;
};

/** Implemented by A5 (filters/segmentation/normals). Registers into the given registry. */
void registerBuiltinAlgorithms(AlgorithmRegistry& registry);
/** Implemented by A6 (registration). Registers into the given registry. */
void registerRegistrationAlgorithms(AlgorithmRegistry& registry);

/** Parameter helpers shared by algorithms and UI. Values are read from defaults when missing. */
QVariant paramValue(const AlgorithmSpec& spec, const QVariantMap& params, const QString& id);
double doubleParam(const AlgorithmSpec& spec, const QVariantMap& params, const QString& id);
int intParam(const AlgorithmSpec& spec, const QVariantMap& params, const QString& id);
bool boolParam(const AlgorithmSpec& spec, const QVariantMap& params, const QString& id);

} // namespace pcv::algo
