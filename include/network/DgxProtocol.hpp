#pragma once

#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>

namespace dgx {

struct CharucoPacketView {
    std::vector<cv::Point2f> corners;
    std::vector<int> ids;
};

struct PoseSampleRequest {
    uint64_t sequence = 0;
    uint64_t timestampUs = 0;
    int32_t frameWidth = 0;
    int32_t frameHeight = 0;
    int32_t splitX = 0;
    CharucoPacketView realView;
    CharucoPacketView mirrorView;
};

struct PoseSampleResponse {
    uint64_t sequence = 0;
    uint64_t timestampUs = 0;
    uint64_t serverTimestampUs = 0;
    bool valid = false;
    cv::Vec3d tvec = cv::Vec3d(0.0, 0.0, 0.0);
    cv::Vec3d eulerDeg = cv::Vec3d(0.0, 0.0, 0.0);
};

constexpr uint32_t kRequestMagic = 0x44585131;  // DGX1
constexpr uint32_t kResponseMagic = 0x44585231; // DGR1
constexpr uint16_t kProtocolVersion = 1;

}  // namespace dgx
