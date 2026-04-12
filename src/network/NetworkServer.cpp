#include "network/NetworkServer.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <csignal>
#include <cstring>
#include <iostream>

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
    size_t recvd = 0;
    while (recvd < len) {
        const ssize_t n = recv(fd, data + recvd, len - recvd, 0);
        if (n <= 0) {
            return false;
        }
        recvd += static_cast<size_t>(n);
    }
    return true;
}

}  // namespace

NetworkServer::NetworkServer(const NetworkServerConfig& configIn)
    : config(configIn) {}

bool NetworkServer::sendPacket(int fd, const std::vector<uint8_t>& payload) {
    const uint32_t size = static_cast<uint32_t>(payload.size());
    const uint32_t sizeNet = htonl(size);
    if (!sendAll(fd, reinterpret_cast<const uint8_t*>(&sizeNet), sizeof(sizeNet))) {
        return false;
    }

    if (size > 0 && !sendAll(fd, payload.data(), payload.size())) {
        return false;
    }

    return true;
}

bool NetworkServer::recvPacket(int fd, std::vector<uint8_t>& payload, int maxPayloadBytes) {
    uint32_t sizeNet = 0;
    if (!recvAll(fd, reinterpret_cast<uint8_t*>(&sizeNet), sizeof(sizeNet))) {
        return false;
    }

    const uint32_t size = ntohl(sizeNet);

    if (size > static_cast<uint32_t>(maxPayloadBytes)) {
        return false;
    }

    payload.resize(size);
    if (size > 0 && !recvAll(fd, payload.data(), payload.size())) {
        return false;
    }

    return true;
}

bool NetworkServer::run(const RequestHandler& handler) const {
    std::signal(SIGPIPE, SIG_IGN);

    const int serverFd = socket(AF_INET, SOCK_STREAM, 0);
    if (serverFd < 0) {
        std::cerr << "Failed to create socket\n";
        return false;
    }

    const int one = 1;
    setsockopt(serverFd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    setsockopt(serverFd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#ifdef SO_NOSIGPIPE
    setsockopt(serverFd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(config.port));
    if (inet_pton(AF_INET, config.host.c_str(), &addr.sin_addr) <= 0) {
        std::cerr << "Invalid host: " << config.host << "\n";
        close(serverFd);
        return false;
    }

    if (bind(serverFd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::cerr << "Bind failed on " << config.host << ':' << config.port << "\n";
        close(serverFd);
        return false;
    }

    if (listen(serverFd, 1) < 0) {
        std::cerr << "Listen failed\n";
        close(serverFd);
        return false;
    }

    std::cout << "[DGX Server] Listening on " << config.host << ':' << config.port << '\n';

    std::vector<uint8_t> requestBuffer;
    std::vector<uint8_t> responseBuffer;

    while (true) {
        sockaddr_in clientAddr{};
        socklen_t clientLen = sizeof(clientAddr);
        const int connFd = accept(serverFd, reinterpret_cast<sockaddr*>(&clientAddr), &clientLen);
        if (connFd < 0) {
            std::cerr << "Accept failed\n";
            continue;
        }

        setsockopt(connFd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#ifdef SO_NOSIGPIPE
        setsockopt(connFd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif

        char clientIp[INET_ADDRSTRLEN] = {};
        inet_ntop(AF_INET, &clientAddr.sin_addr, clientIp, sizeof(clientIp));
        std::cout << "[DGX Server] Client connected: " << clientIp << ':' << ntohs(clientAddr.sin_port) << '\n';

        while (true) {
            if (!recvPacket(connFd, requestBuffer, config.maxPayloadBytes)) {
                std::cout << "[DGX Server] Client disconnected\n";
                break;
            }

            PoseSampleRequest request;
            if (!DataSerializer::deserializeRequest(requestBuffer, request)) {
                std::cerr << "[DGX Server] Invalid request packet\n";
                break;
            }

            PoseSampleResponse response;
            if (!handler(request, response)) {
                response.sequence = request.sequence;
                response.timestampUs = request.timestampUs;
                response.valid = false;
            }

            if (!DataSerializer::serializeResponse(response, responseBuffer)) {
                std::cerr << "[DGX Server] Failed to serialize response\n";
                break;
            }

            if (!sendPacket(connFd, responseBuffer)) {
                std::cout << "[DGX Server] Send failed, disconnecting client\n";
                break;
            }
        }

        close(connFd);
    }

    close(serverFd);
    return true;
}

}  // namespace dgx
