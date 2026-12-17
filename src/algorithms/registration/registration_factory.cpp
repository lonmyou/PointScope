#include "registration_internal.h"

namespace pcv::algo {

void registerRegistrationAlgorithms(AlgorithmRegistry& registry)
{
    registration_detail::registerCoarseAlgorithm(registry);
    registration_detail::registerIcpAlgorithm(registry);
    registration_detail::registerGicpAlgorithm(registry);
}

} // namespace pcv::algo
