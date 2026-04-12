#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

#include <opencv2/core.hpp>

#include "network/NetworkClient.hpp"

namespace {

static uint64_t nowSteadyUs() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

static dgx::CharucoPacketView makeSyntheticView(float baseX, float baseY) {
    dgx::CharucoPacketView out;
    out.ids = {0, 1, 2, 3, 4, 5};
    out.corners = {
        cv::Point2f(baseX + 10.0F, baseY + 10.0F),
        cv::Point2f(baseX + 40.0F, baseY + 10.0F),
        cv::Point2f(baseX + 70.0F, baseY + 12.0F),
        cv::Point2f(baseX + 10.0F, baseY + 40.0F),
        cv::Point2f(baseX + 40.0F, baseY + 42.0F),
        cv::Point2f(baseX + 70.0F, baseY + 41.0F),
    };
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    std::string host = "127.0.0.1";
    int port = 5000;

    if (argc >= 2) {
        host = argv[1];
    }
    if (argc >= 3) {
        port = std::stoi(argv[2]);
    }

    dgx::NetworkClientConfig config;
    config.host = host;
    config.port = port;
    config.socketTimeoutMs = 80;

    dgx::NetworkClient client(config);
    client.start();

    std::cout << "DGX protocol client started for " << host << ':' << port << "\n";
    std::cout << "Sending synthetic ChArUco corners/ids only (no images). Ctrl+C to stop.\n";

    uint64_t sequence = 0;

    while (true) {
        dgx::PoseSampleRequest request;
        request.sequence = ++sequence;
        request.timestampUs = nowSteadyUs();
        request.frameWidth = 1280;
        request.frameHeight = 720;
        request.splitX = 640;

        const float phase = static_cast<float>((sequence % 120) * 0.2);
        request.realView = makeSyntheticView(700.0F + phase, 220.0F);
        request.mirrorView = makeSyntheticView(120.0F - phase, 220.0F);

        client.submit(request);

        dgx::PoseSampleResponse response;
        if (client.pollLatest(response)) {
            const uint64_t nowUs = nowSteadyUs();
            const double ageMs = static_cast<double>(nowUs > response.timestampUs ? (nowUs - response.timestampUs) : 0U) / 1000.0;

            std::cout << std::fixed << std::setprecision(3)
                      << "seq=" << response.sequence
                      << " valid=" << response.valid
                      << " tvec=[" << response.tvec[0] << ", " << response.tvec[1] << ", " << response.tvec[2] << "]"
                      << " euler=[" << response.eulerDeg[0] << ", " << response.eulerDeg[1] << ", " << response.eulerDeg[2] << "]"
                      << " age_ms=" << ageMs << "\n";
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(16));
    }

    return 0;
}
