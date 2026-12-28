#include "types/estimator_state.h"

namespace vins {

const char *EstimatorStateToStr(EstimatorState s)
{
    switch (s) {
        case EstimatorState::INITIAL: return "INITIAL";
        case EstimatorState::NON_LINEAR: return "NON_LINEAR";
    }
    return "UNKNOWN";
}

}  // namespace vins
