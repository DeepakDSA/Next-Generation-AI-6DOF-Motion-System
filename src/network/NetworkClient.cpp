#include "network/NetworkClient.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <vector>

#include "network/DataSerializer.hpp"

namespace dgx {
namespace {

static bool sendAll(int fd, const uint8_t* data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        const ssize_t n = send(fd, data + sent, len - sent, 0);
        if (n <= 0) {
            return false;
        }
        sent += static_cast<size_t>(n);
    }
    return true;
}

static bool recvAll(int fd, uint8_t* data, size_t len) {
    size_t received = 0;
    while (received < len) {
        const ssize_t n = recv(fd, data + received, len - received, 0);
        if (n <= 0) {
            return false;
        }
        received += static_cast<size_t>(n);
    }
    return true;
}

}  // namespace

NetworkClient::NetworkClient(const NetworkClientConfig& configIn)
    : config(configIn) {}

NetworkClient::~NetworkClient() {
    stop();
}

bool NetworkClient::start() {
    if (running.load()) {
        return true;
    }

    running.store(true);
    worker = std::thread(&NetworkClient::workerLoop, this);
    return true;
}

void NetworkClient::stop() {
    running.store(false);
    if (worker.joinable()) {
        worker.join();
    }
}

void NetworkClient::submit(const PoseSampleRequest& request) {
    std::lock_guard<std::mutex> lock(requestMutex);
    pendingRequest = request;
    hasPendingRequest = true;
}

bool NetworkClient::pollLatest(PoseSampleResponse& outResponse) {
    std::lock_guard<std::mutex> lock(responseMutex);
    if (!hasLatestResponse) {
        return false;
    }
    outResponse = latestResponse;
    hasLatestResponse = false;
    return true;
}

bool NetworkClient::isConnected() const {
    return connected.load();
}

bool NetworkClient::connectSocket(int& outFd) const {
    outFd = socket(AF_INET, SOCK_STREAM, 0);
    if (outFd < 0) {
        return false;
    }

    const int one = 1;
    setsockopt(outFd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#ifdef SO_NOSIGPIPE
    setsockopt(outFd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif

    timeval tv{};
    tv.tv_sec = config.socketTimeoutMs / 1000;
    tv.tv_usec = (config.socketTimeoutMs % 1000) * 1000;
    setsockopt(outFd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(outFd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(config.port));
    if (inet_pton(AF_INET, config.host.c_str(), &addr.sin_addr) <= 0) {
        close(outFd);
        outFd = -1;
        return false;
    }

    if (connect(outFd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        close(outFd);
        outFd = -1;
        return false;
    }

    return true;
}

bool NetworkClient::sendPacket(int fd, const std::vector<uint8_t>& payload) {
    const uint32_t payloadSize = static_cast<uint32_t>(payload.size());
    const uint32_t payloadSizeNet = htonl(payloadSize);
    if (!sendAll(fd, reinterpret_cast<const uint8_t*>(&payloadSizeNet), sizeof(payloadSizeNet))) {
        return false;
    }

    if (payloadSize > 0 && !sendAll(fd, payload.data(), payload.size())) {
        return false;
    }

    return true;
}

bool NetworkClient::recvPacket(int fd, std::vector<uint8_t>& payload) {
    uint32_t payloadSizeNet = 0;
    if (!recvAll(fd, reinterpret_cast<uint8_t*>(&payloadSizeNet), sizeof(payloadSizeNet))) {
        return false;
    }

    const uint32_t payloadSize = ntohl(payloadSizeNet);

    constexpr uint32_t kMaxPayload = 2U * 1024U * 1024U;
    if (payloadSize > kMaxPayload) {
        return false;
    }

    payload.resize(payloadSize);
    if (payloadSize > 0 && !recvAll(fd, payload.data(), payload.size())) {
        return false;
    }

    return true;
}

void NetworkClient::workerLoop() {
    while (running.load()) {
        int fd = -1;
        if (!connectSocket(fd)) {
            connected.store(false);
            std::this_thread::sleep_for(std::chrono::milliseconds(config.reconnectDelayMs));
            continue;
        }

        connected.store(true);

        while (running.load()) {
            PoseSampleRequest request;
            bool hasRequest = false;

            {
                std::lock_guard<std::mutex> lock(requestMutex);
                if (hasPendingRequest) {
                    request = pendingRequest;
                    hasPendingRequest = false;
                    hasRequest = true;
                }
            }

            if (!hasRequest) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }

            std::vector<uint8_t> requestPayload;
            if (!DataSerializer::serializeRequest(request, requestPayload)) {
                continue;
            }

            if (!sendPacket(fd, requestPayload)) {
                break;
            }

            std::vector<uint8_t> responsePayload;
            if (!recvPacket(fd, responsePayload)) {
                break;
            }

            PoseSampleResponse response;
            if (!DataSerializer::deserializeResponse(responsePayload, response)) {
                continue;
            }

            std::lock_guard<std::mutex> lock(responseMutex);
            latestResponse = response;
            hasLatestResponse = true;
        }

        connected.store(false);
        if (fd >= 0) {
            close(fd);
        }
    }
}

}  // namespace dgx
