#pragma once

#include <functional>
#include <string>
#include <vector>

#include "network/DgxProtocol.hpp"

namespace dgx {

struct NetworkServerConfig {
    std::string host = "0.0.0.0";
    int port = 5000;
    int maxPayloadBytes = 2 * 1024 * 1024;
};

class NetworkServer {
public:
    using RequestHandler = std::function<bool(const PoseSampleRequest&, PoseSampleResponse&)>;

    explicit NetworkServer(const NetworkServerConfig& config);

    bool run(const RequestHandler& handler) const;

private:
    static bool sendPacket(int fd, const std::vector<uint8_t>& payload);
    static bool recvPacket(int fd, std::vector<uint8_t>& payload, int maxPayloadBytes);

    NetworkServerConfig config;
};

}  // namespace dgx
