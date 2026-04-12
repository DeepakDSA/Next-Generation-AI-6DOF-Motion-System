#include "processing/PoseRefiner.hpp"

#include <algorithm>

namespace dgx {

PoseRefiner::PoseRefiner(double alphaIn)
    : alpha(std::clamp(alphaIn, 0.01, 1.0)) {}

PoseSampleResponse PoseRefiner::refine(const PoseSampleResponse& input) {
    PoseSampleResponse output = input;

    if (!input.valid) {
        return output;
    }

    if (!initialized) {
        smoothedTvec = input.tvec;
        smoothedEuler = input.eulerDeg;
        initialized = true;
    } else {
        smoothedTvec = (1.0 - alpha) * smoothedTvec + alpha * input.tvec;
        smoothedEuler = (1.0 - alpha) * smoothedEuler + alpha * input.eulerDeg;
    }

    output.tvec = smoothedTvec;
    output.eulerDeg = smoothedEuler;
    return output;
}

}  // namespace dgx
