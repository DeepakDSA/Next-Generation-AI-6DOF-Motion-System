#include <iostream>
#include <string>

#include "network/NetworkServer.hpp"
#include "processing/DataProcessor.hpp"
#include "processing/PoseRefiner.hpp"

namespace {

struct ServerOptions {
    std::string host = "0.0.0.0";
    int port = 5000;

    std::string calibPath = "../data/calibration/simple_calibration.yml";
    int squaresX = 5;
    int squaresY = 7;
    float squareLength = 0.04F;
    float markerLength = 0.02F;
    std::string dictionary = "4x4_50";

    double smoothAlpha = 0.25;
};

static bool parseDictionary(const std::string& value, std::string& out) {
    if (value == "4x4_50" || value == "DICT_4X4_50") {
        out = "4x4_50";
        return true;
    }
    if (value == "5x5_100" || value == "DICT_5X5_100") {
        out = "5x5_100";
        return true;
    }
    return false;
}

static bool parseArgs(int argc, char** argv, ServerOptions& options) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto requireValue = [&](const char* name) -> const char* {
            if (i + 1 >= argc) {
                throw std::runtime_error(std::string("Missing value for ") + name);
            }
            return argv[++i];
        };

        try {
            if (arg == "--host") {
                options.host = requireValue("--host");
            } else if (arg == "--port") {
                options.port = std::stoi(requireValue("--port"));
            } else if (arg == "--calib") {
                options.calibPath = requireValue("--calib");
            } else if (arg == "--squares-x") {
                options.squaresX = std::stoi(requireValue("--squares-x"));
            } else if (arg == "--squares-y") {
                options.squaresY = std::stoi(requireValue("--squares-y"));
            } else if (arg == "--square-len") {
                options.squareLength = std::stof(requireValue("--square-len"));
            } else if (arg == "--marker-len") {
                options.markerLength = std::stof(requireValue("--marker-len"));
            } else if (arg == "--dict") {
                if (!parseDictionary(requireValue("--dict"), options.dictionary)) {
                    std::cerr << "Unknown dictionary. Use 4x4_50 or 5x5_100.\n";
                    return false;
                }
            } else if (arg == "--smooth-alpha") {
                options.smoothAlpha = std::stod(requireValue("--smooth-alpha"));
            } else if (arg == "--help" || arg == "-h") {
                return false;
            } else {
                std::cerr << "Unknown argument: " << arg << "\n";
                return false;
            }
        } catch (const std::exception& ex) {
            std::cerr << ex.what() << "\n";
            return false;
        }
    }

    return true;
}

static void printUsage(const char* appName) {
    std::cout << "Usage: " << appName
              << " [--host 0.0.0.0] [--port 5000] [--calib path.yml]\n"
              << "       [--squares-x 5] [--squares-y 7]\n"
              << "       [--square-len 0.04] [--marker-len 0.02]\n"
              << "       [--dict 4x4_50|5x5_100] [--smooth-alpha 0.25]\n";
}

}  // namespace

int main(int argc, char** argv) {
    ServerOptions options;
    if (!parseArgs(argc, argv, options)) {
        printUsage(argv[0]);
        return 1;
    }

    dgx::DataProcessorConfig processorConfig;
    processorConfig.calibrationPath = options.calibPath;
    processorConfig.squaresX = options.squaresX;
    processorConfig.squaresY = options.squaresY;
    processorConfig.squareLength = options.squareLength;
    processorConfig.markerLength = options.markerLength;
    processorConfig.dictionary = options.dictionary;

    dgx::DataProcessor processor(processorConfig);
    if (!processor.isReady()) {
        std::cerr << "[DGX Server] Failed to initialize DataProcessor. Check calibration path.\n";
        return 1;
    }

    dgx::PoseRefiner refiner(options.smoothAlpha);

    dgx::NetworkServerConfig netConfig;
    netConfig.host = options.host;
    netConfig.port = options.port;

    dgx::NetworkServer server(netConfig);

    const bool ok = server.run([&](const dgx::PoseSampleRequest& request, dgx::PoseSampleResponse& response) {
        response = processor.process(request);
        response = refiner.refine(response);
        return true;
    });

    return ok ? 0 : 1;
}
