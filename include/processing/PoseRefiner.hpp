#pragma once

#include <opencv2/core.hpp>

#include "network/DgxProtocol.hpp"

namespace dgx {

class PoseRefiner {
public:
    explicit PoseRefiner(double alpha = 0.25);

    PoseSampleResponse refine(const PoseSampleResponse& input);

private:
    double alpha;
    bool initialized = false;
    cv::Vec3d smoothedTvec = cv::Vec3d(0.0, 0.0, 0.0);
    cv::Vec3d smoothedEuler = cv::Vec3d(0.0, 0.0, 0.0);
};

}  // namespace dgx
