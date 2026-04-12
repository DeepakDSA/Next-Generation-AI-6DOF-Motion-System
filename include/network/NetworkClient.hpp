#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "network/DgxProtocol.hpp"

namespace dgx {

struct NetworkClientConfig {
    std::string host = "127.0.0.1";
    int port = 5000;
    int reconnectDelayMs = 500;
    int socketTimeoutMs = 40;
};

class NetworkClient {
public:
    explicit NetworkClient(const NetworkClientConfig& config);
    ~NetworkClient();

    bool start();
    void stop();

    void submit(const PoseSampleRequest& request);
    bool pollLatest(PoseSampleResponse& outResponse);

    bool isConnected() const;

private:
    void workerLoop();
    bool connectSocket(int& outFd) const;
    static bool sendPacket(int fd, const std::vector<uint8_t>& payload);
    static bool recvPacket(int fd, std::vector<uint8_t>& payload);

    NetworkClientConfig config;

    std::atomic<bool> running{false};
    std::atomic<bool> connected{false};
    std::thread worker;

    mutable std::mutex requestMutex;
    PoseSampleRequest pendingRequest;
    bool hasPendingRequest = false;

    mutable std::mutex responseMutex;
    PoseSampleResponse latestResponse;
    bool hasLatestResponse = false;
};

}  // namespace dgx
