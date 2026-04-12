#pragma once

#include <cstdint>
#include <vector>

#include "network/DgxProtocol.hpp"

namespace dgx {

class DataSerializer {
public:
    static bool serializeRequest(const PoseSampleRequest& request, std::vector<uint8_t>& outBuffer);
    static bool deserializeRequest(const std::vector<uint8_t>& buffer, PoseSampleRequest& outRequest);

    static bool serializeResponse(const PoseSampleResponse& response, std::vector<uint8_t>& outBuffer);
    static bool deserializeResponse(const std::vector<uint8_t>& buffer, PoseSampleResponse& outResponse);
};

}  // namespace dgx
