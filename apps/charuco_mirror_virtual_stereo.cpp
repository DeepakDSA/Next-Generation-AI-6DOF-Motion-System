#include <opencv2/opencv.hpp>
#include "aruco/ArucoDetector.hpp"
#include "aruco/PoseEstimator.hpp"

#include <chrono>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>
#include <optional>
#include <string>

#include "network/NetworkClient.hpp"

namespace fs = std::filesystem;

enum class RunMode {
    Track,
    Calibrate
};

struct RuntimeConfig {
    int cameraIndex = 0;
    int splitX = -1; // -1 means half width
    int frameWidth = 1280;
    int frameHeight = 720;

    CharucoBoardConfig boardConfig;
    bool useSolvePnP = false;
    RunMode mode = RunMode::Track;
    std::string calibrationPath = "../data/calibration/simple_calibration.yml";
    std::string outputCsv = "mirror_charuco_pose.csv";
    int minCalibrationFrames = 30;
    int smoothingWindow = 7;

    bool enableDgx = false;
    std::string dgxHost = "127.0.0.1";
    int dgxPort = 5000;
    int dgxMaxLatencyMs = 100;
};

struct ViewRegion {
    std::string label;
    cv::Rect roi;
};

struct ViewPoseResult {
    CharucoDetectionResult detection;
    cv::Vec3d rvec = cv::Vec3d(0, 0, 0);
    cv::Vec3d tvec = cv::Vec3d(0, 0, 0);
    bool poseValid = false;
};

struct FusedPose {
    cv::Vec3d rvec = cv::Vec3d(0, 0, 0);
    cv::Vec3d tvec = cv::Vec3d(0, 0, 0);
    bool valid = false;
};

class MovingAverageFilter {
public:
    explicit MovingAverageFilter(int windowSize = 5)
        : window(std::max(1, windowSize)) {}

    cv::Vec3d update(const cv::Vec3d& value) {
        samples.push_back(value);
        if (static_cast<int>(samples.size()) > window) {
            samples.pop_front();
        }

        cv::Vec3d sum(0, 0, 0);
        for (const cv::Vec3d& s : samples) {
            sum += s;
        }

        return sum * (1.0 / static_cast<double>(samples.size()));
    }

private:
    int window;
    std::deque<cv::Vec3d> samples;
};

static RuntimeConfig parseArgs(int argc, char** argv) {
    RuntimeConfig cfg;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];

        if (arg == "--cam" && i + 1 < argc) {
            cfg.cameraIndex = std::stoi(argv[++i]);
        } else if (arg == "--split-x" && i + 1 < argc) {
            cfg.splitX = std::stoi(argv[++i]);
        } else if (arg == "--w" && i + 1 < argc) {
            cfg.frameWidth = std::stoi(argv[++i]);
        } else if (arg == "--h" && i + 1 < argc) {
            cfg.frameHeight = std::stoi(argv[++i]);
        } else if (arg == "--squares-x" && i + 1 < argc) {
            cfg.boardConfig.squaresX = std::stoi(argv[++i]);
        } else if (arg == "--squares-y" && i + 1 < argc) {
            cfg.boardConfig.squaresY = std::stoi(argv[++i]);
        } else if (arg == "--square-len" && i + 1 < argc) {
            cfg.boardConfig.squareLength = std::stof(argv[++i]);
        } else if (arg == "--marker-len" && i + 1 < argc) {
            cfg.boardConfig.markerLength = std::stof(argv[++i]);
        } else if (arg == "--dict" && i + 1 < argc) {
            const std::string dict = argv[++i];
            if (dict == "5x5_100") {
                cfg.boardConfig.dictionary = DetectorDictionary::DICT_5X5_100;
            } else {
                cfg.boardConfig.dictionary = DetectorDictionary::DICT_4X4_50;
            }
        } else if (arg == "--solvepnp") {
            cfg.useSolvePnP = true;
        } else if (arg == "--mode" && i + 1 < argc) {
            const std::string mode = argv[++i];
            if (mode == "calibrate") {
                cfg.mode = RunMode::Calibrate;
            } else {
                cfg.mode = RunMode::Track;
            }
        } else if (arg == "--calib" && i + 1 < argc) {
            cfg.calibrationPath = argv[++i];
        } else if (arg == "--csv" && i + 1 < argc) {
            cfg.outputCsv = argv[++i];
        } else if (arg == "--min-calib-frames" && i + 1 < argc) {
            cfg.minCalibrationFrames = std::max(10, std::stoi(argv[++i]));
        } else if (arg == "--smooth-window" && i + 1 < argc) {
            cfg.smoothingWindow = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--dgx") {
            cfg.enableDgx = true;
        } else if (arg == "--dgx-host" && i + 1 < argc) {
            cfg.dgxHost = argv[++i];
        } else if (arg == "--dgx-port" && i + 1 < argc) {
            cfg.dgxPort = std::stoi(argv[++i]);
        } else if (arg == "--dgx-max-latency-ms" && i + 1 < argc) {
            cfg.dgxMaxLatencyMs = std::max(1, std::stoi(argv[++i]));
        }
    }

    return cfg;
}

static uint64_t nowSteadyUs() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

static dgx::CharucoPacketView toPacketView(const CharucoDetectionResult& detection) {
    dgx::CharucoPacketView view;

    if (!detection.hasCharuco || detection.charucoCorners.empty() || detection.charucoIds.empty()) {
        return view;
    }

    view.corners.reserve(static_cast<size_t>(detection.charucoIds.total()));
    view.ids.reserve(static_cast<size_t>(detection.charucoIds.total()));

    for (int i = 0; i < detection.charucoIds.rows; ++i) {
        view.ids.push_back(detection.charucoIds.at<int>(i, 0));

        if (detection.charucoCorners.type() == CV_32FC2) {
            const cv::Vec2f p = detection.charucoCorners.at<cv::Vec2f>(i, 0);
            view.corners.emplace_back(p[0], p[1]);
        } else {
            const cv::Point2f p = detection.charucoCorners.at<cv::Point2f>(i, 0);
            view.corners.push_back(p);
        }
    }

    return view;
}

static fs::path makeOutputPath(const std::string& filename, char** argv) {
    fs::path outputPath = filename;

    if (argv != nullptr && argv[0] != nullptr) {
        std::error_code pathEc;
        fs::path execPath = fs::weakly_canonical(fs::absolute(argv[0]), pathEc);
        if (pathEc) {
            execPath = fs::absolute(argv[0]);
        }

        fs::path execDir = execPath.parent_path();
        const bool looksLikeBuildDir =
            (execDir.filename() == "build") || fs::exists(execDir / "CMakeCache.txt");

        fs::path projectRoot = looksLikeBuildDir ? execDir.parent_path() : execDir;
        fs::path outputDir = projectRoot / "data" / "output";

        std::error_code ec;
        fs::create_directories(outputDir, ec);
        if (!ec) {
            outputPath = outputDir / filename;
        }
    }

    return outputPath;
}

static void drawStatus(
    cv::Mat& frame,
    const ViewRegion& view,
    bool poseValid,
    const cv::Vec3d& tvec,
    const cv::Vec3d& rvec) {
    const cv::Scalar color = poseValid ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
    const int textX = view.roi.x + 10;
    const int textY = view.roi.y + 26;

    cv::putText(frame, view.label, cv::Point(textX, textY), cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);

    if (poseValid) {
        std::ostringstream poseText;
        poseText << std::fixed << std::setprecision(3)
                 << "tvec=[" << tvec[0] << ", " << tvec[1] << ", " << tvec[2] << "]"
                 << " rvec=[" << rvec[0] << ", " << rvec[1] << ", " << rvec[2] << "]";
        cv::putText(frame, poseText.str(), cv::Point(textX, textY + 22), cv::FONT_HERSHEY_SIMPLEX, 0.45, color, 1);
    }
}

static cv::Vec3d radToDeg(const cv::Vec3d& rad) {
    return rad * (180.0 / CV_PI);
}

static cv::Mat localCameraMatrix(const cv::Mat& globalK, const cv::Rect& roi, bool flipX) {
    cv::Mat K = globalK.clone();
    const double localCx = globalK.at<double>(0, 2) - static_cast<double>(roi.x);
    const double localCy = globalK.at<double>(1, 2) - static_cast<double>(roi.y);

    K.at<double>(0, 2) = flipX ? (static_cast<double>(roi.width - 1) - localCx) : localCx;
    K.at<double>(1, 2) = localCy;
    return K;
}

static cv::Vec3d averageRvec(const cv::Vec3d& rvecA, const cv::Vec3d& rvecB) {
    cv::Mat RA;
    cv::Mat RB;
    cv::Rodrigues(rvecA, RA);
    cv::Rodrigues(rvecB, RB);

    cv::Mat Ravg = 0.5 * (RA + RB);
    cv::SVD svd(Ravg);
    cv::Mat Rorth = svd.u * svd.vt;
    if (cv::determinant(Rorth) < 0.0) {
        cv::Mat U = svd.u.clone();
        U.col(2) *= -1.0;
        Rorth = U * svd.vt;
    }

    cv::Vec3d outRvec;
    cv::Rodrigues(Rorth, outRvec);
    return outRvec;
}

static void applyMirrorVirtualCameraTransform(cv::Vec3d& rvec, cv::Vec3d& tvec) {
    const cv::Matx33d S(-1.0, 0.0, 0.0,
                        0.0, 1.0, 0.0,
                        0.0, 0.0, 1.0);

    cv::Mat R;
    cv::Rodrigues(rvec, R);
    cv::Mat Rt = cv::Mat(S) * R * cv::Mat(S);
    cv::Rodrigues(Rt, rvec);

    tvec[0] = -tvec[0];
}

static FusedPose fusePose(const ViewPoseResult& realPose, const ViewPoseResult& mirrorPose) {
    FusedPose fused;

    if (realPose.poseValid && mirrorPose.poseValid) {
        fused.rvec = averageRvec(realPose.rvec, mirrorPose.rvec);
        fused.tvec = (realPose.tvec + mirrorPose.tvec) * 0.5;
        fused.valid = true;
        return fused;
    }

    if (realPose.poseValid) {
        fused.rvec = realPose.rvec;
        fused.tvec = realPose.tvec;
        fused.valid = true;
        return fused;
    }

    if (mirrorPose.poseValid) {
        fused.rvec = mirrorPose.rvec;
        fused.tvec = mirrorPose.tvec;
        fused.valid = true;
        return fused;
    }

    return fused;
}

static bool saveCalibration(const std::string& path, const cv::Mat& K, const cv::Mat& D) {
    cv::FileStorage fs(path, cv::FileStorage::WRITE);
    if (!fs.isOpened()) {
        return false;
    }

    fs << "cameraMatrix" << K;
    fs << "distCoeffs" << D;
    fs << "camera_matrix" << K;
    fs << "dist_coeffs" << D;
    fs.release();
    return true;
}

static bool estimatePoseWithOptionalSolvePnP(
    const cv::Mat& charucoCorners,
    const cv::Mat& charucoIds,
    const cv::Ptr<cv::aruco::CharucoBoard>& board,
    const cv::Mat& K,
    const cv::Mat& D,
    cv::Vec3d& rvec,
    cv::Vec3d& tvec,
    bool useSolvePnP) {
    if (!board || charucoCorners.empty() || charucoIds.empty() || charucoIds.total() < 4) {
        return false;
    }

    if (board->checkCharucoCornersCollinear(charucoIds)) {
        return false;
    }

    if (!useSolvePnP) {
        return cv::aruco::estimatePoseCharucoBoard(
            charucoCorners,
            charucoIds,
            board,
            K,
            D,
            rvec,
            tvec);
    }

    cv::Mat objectPoints;
    cv::Mat imagePoints;
    board->matchImagePoints(charucoCorners, charucoIds, objectPoints, imagePoints);

    if (objectPoints.empty() || imagePoints.empty()) {
        return false;
    }

    return cv::solvePnP(
        objectPoints,
        imagePoints,
        K,
        D,
        rvec,
        tvec,
        false,
        cv::SOLVEPNP_ITERATIVE);
}

static ViewPoseResult processView(
    const cv::Mat& frame,
    cv::Mat& display,
    const ViewRegion& view,
    const ArucoDetector& detector,
    const cv::Mat& globalK,
    const cv::Mat& distCoeffs,
    bool useSolvePnP,
    float axisLength,
    bool mirrorCompensation) {
    ViewPoseResult out;

    cv::Mat roiFrame = frame(view.roi).clone();

    cv::Mat processedFrame = roiFrame;
    if (mirrorCompensation) {
        cv::flip(roiFrame, processedFrame, 1);
    }

    out.detection = detector.detectCharuco(processedFrame, false);
    detector.drawCharuco(processedFrame, out.detection);

    const cv::Mat Klocal = localCameraMatrix(globalK, view.roi, mirrorCompensation);

    if (out.detection.hasCharuco) {
        out.poseValid = estimatePoseWithOptionalSolvePnP(
            out.detection.charucoCorners,
            out.detection.charucoIds,
            detector.board(),
            Klocal,
            distCoeffs,
            out.rvec,
            out.tvec,
            useSolvePnP);

        if (out.poseValid) {
            if (mirrorCompensation) {
                applyMirrorVirtualCameraTransform(out.rvec, out.tvec);
            }

            cv::drawFrameAxes(processedFrame, Klocal, distCoeffs, out.rvec, out.tvec, axisLength);
        }
    }

    if (mirrorCompensation) {
        cv::flip(processedFrame, processedFrame, 1);
    }

    processedFrame.copyTo(display(view.roi));

    drawStatus(display, view, out.poseValid, out.tvec, out.rvec);
    return out;
}

static int runCalibration(const RuntimeConfig& cfg, cv::VideoCapture& cap, const ArucoDetector& detector) {
    std::vector<cv::Mat> allCharucoCorners;
    std::vector<cv::Mat> allCharucoIds;

    cv::namedWindow("ChArUco Calibration", cv::WINDOW_NORMAL);
    std::cout << "Calibration mode\n"
              << "Controls: SPACE=capture current frame, C=calibrate/save, ESC=exit\n"
              << "Try to capture 30-40 diverse views at different angles/distances.\n";

    cv::Size imageSize;

    while (true) {
        cv::Mat frame;
        cap >> frame;
        if (frame.empty()) {
            std::cerr << "Camera frame is empty. Exiting calibration mode.\n";
            return -1;
        }

        imageSize = frame.size();
        CharucoDetectionResult detection = detector.detectCharuco(frame, false);
        detector.drawCharuco(frame, detection);

        cv::putText(
            frame,
            "Captured: " + std::to_string(allCharucoCorners.size()) + "  Target: " + std::to_string(cfg.minCalibrationFrames),
            cv::Point(15, 30),
            cv::FONT_HERSHEY_SIMPLEX,
            0.7,
            cv::Scalar(0, 255, 255),
            2);

        cv::putText(
            frame,
            "SPACE=Capture  C=Calibrate+Save  ESC=Exit",
            cv::Point(15, 58),
            cv::FONT_HERSHEY_SIMPLEX,
            0.55,
            cv::Scalar(255, 255, 255),
            1);

        cv::imshow("ChArUco Calibration", frame);

        const int key = cv::waitKey(1);
        if (key == 27) {
            break;
        }

        if (key == ' ') {
            if (!detection.hasCharuco || detection.charucoIds.total() < 6) {
                std::cout << "Frame rejected: need at least 6 ChArUco corners.\n";
                continue;
            }

            allCharucoCorners.push_back(detection.charucoCorners.clone());
            allCharucoIds.push_back(detection.charucoIds.clone());
            std::cout << "Captured calibration sample " << allCharucoCorners.size() << "\n";
        }

        if (key == 'c' || key == 'C') {
            if (allCharucoCorners.size() < static_cast<size_t>(cfg.minCalibrationFrames)) {
                std::cout << "Need at least " << cfg.minCalibrationFrames
                          << " captures before calibration. Current: " << allCharucoCorners.size() << "\n";
                continue;
            }

            cv::Mat K;
            cv::Mat D;
            std::vector<cv::Mat> rvecs;
            std::vector<cv::Mat> tvecs;

            const double reprojError = cv::aruco::calibrateCameraCharuco(
                allCharucoCorners,
                allCharucoIds,
                detector.board(),
                imageSize,
                K,
                D,
                rvecs,
                tvecs);

            if (!saveCalibration(cfg.calibrationPath, K, D)) {
                std::cerr << "Failed to save calibration to: " << cfg.calibrationPath << "\n";
                return -1;
            }

            std::cout << "Calibration complete. Reprojection error: " << reprojError << "\n";
            std::cout << "Saved calibration to: " << cfg.calibrationPath << "\n";
            std::cout << "K=\n" << K << "\nD=\n" << D << "\n";
            return 0;
        }
    }

    return 0;
}

int main(int argc, char** argv) {
    RuntimeConfig cfg = parseArgs(argc, argv);

    cv::VideoCapture cap(cfg.cameraIndex);
    cap.set(cv::CAP_PROP_FRAME_WIDTH, cfg.frameWidth);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, cfg.frameHeight);

    if (!cap.isOpened()) {
        std::cerr << "Failed to open camera index " << cfg.cameraIndex << "\n";
        return -1;
    }

    ArucoDetector detector(cfg.boardConfig);

    if (cfg.mode == RunMode::Calibrate) {
        return runCalibration(cfg, cap, detector);
    }

    PoseEstimator estimator(cfg.calibrationPath);

    if (!estimator.hasValidCalibration()) {
        std::cerr << "Calibration is invalid. Exiting.\n";
        return -1;
    }

    const fs::path outputPath = makeOutputPath(cfg.outputCsv, argv);
    std::ofstream csv(outputPath);
    if (!csv.is_open()) {
        std::cerr << "Failed to open output CSV: " << outputPath << "\n";
        return -1;
    }

    csv << "time,"
        << "real_valid,real_rx,real_ry,real_rz,real_tx,real_ty,real_tz,"
        << "mirror_valid,mirror_rx,mirror_ry,mirror_rz,mirror_tx,mirror_ty,mirror_tz,"
        << "fused_valid,fused_x,fused_y,fused_z,fused_roll,fused_pitch,fused_yaw,"
        << "vx,vy,vz,ax,ay,az\n";

    std::cout << "Writing output to: " << outputPath << "\n";
    std::cout << "Press ESC to exit\n";

    cv::namedWindow("Mirror Virtual Stereo ChArUco", cv::WINDOW_NORMAL);

    std::unique_ptr<dgx::NetworkClient> dgxClient;
    if (cfg.enableDgx) {
        dgx::NetworkClientConfig netConfig;
        netConfig.host = cfg.dgxHost;
        netConfig.port = cfg.dgxPort;
        netConfig.socketTimeoutMs = std::min(80, cfg.dgxMaxLatencyMs);

        dgxClient = std::make_unique<dgx::NetworkClient>(netConfig);
        dgxClient->start();

        std::cout << "DGX optional backend enabled at " << cfg.dgxHost << ':' << cfg.dgxPort
                  << " (late responses > " << cfg.dgxMaxLatencyMs << " ms ignored)\n";
    }

    MovingAverageFilter tvecFilter(cfg.smoothingWindow);
    MovingAverageFilter eulerFilter(cfg.smoothingWindow);

    cv::Vec3d prevPos(0, 0, 0);
    cv::Vec3d prevVel(0, 0, 0);
    bool firstPose = true;
    double prevTs = 0.0;
    uint64_t dgxSequence = 0;

    while (true) {
        cv::Mat frame;
        cap >> frame;
        if (frame.empty()) {
            std::cerr << "Empty frame. Stopping.\n";
            break;
        }

        int splitX = cfg.splitX;
        if (splitX <= 0 || splitX >= frame.cols - 1) {
            splitX = frame.cols / 2;
        }

        const ViewRegion realView{"REAL VIEW", cv::Rect(splitX, 0, frame.cols - splitX, frame.rows)};
        const ViewRegion mirrorView{"MIRROR VIEW", cv::Rect(0, 0, splitX, frame.rows)};

        cv::Mat display = frame.clone();

        const ViewPoseResult realResult = processView(
            frame,
            display,
            realView,
            detector,
            estimator.getCameraMatrix(),
            estimator.getDistCoeffs(),
            cfg.useSolvePnP,
            cfg.boardConfig.squareLength * 1.5F,
            false);

        const ViewPoseResult mirrorResult = processView(
            frame,
            display,
            mirrorView,
            detector,
            estimator.getCameraMatrix(),
            estimator.getDistCoeffs(),
            cfg.useSolvePnP,
            cfg.boardConfig.squareLength * 1.5F,
            true);

        const FusedPose fused = fusePose(realResult, mirrorResult);

        cv::Vec3d smoothPos(0, 0, 0);
        cv::Vec3d smoothEulerDeg(0, 0, 0);
        cv::Vec3d velocity(0, 0, 0);
        cv::Vec3d acceleration(0, 0, 0);

        const double ts = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();

        if (dgxClient) {
            dgx::PoseSampleRequest request;
            request.sequence = ++dgxSequence;
            request.timestampUs = nowSteadyUs();
            request.frameWidth = frame.cols;
            request.frameHeight = frame.rows;
            request.splitX = splitX;
            request.realView = toPacketView(realResult.detection);
            request.mirrorView = toPacketView(mirrorResult.detection);
            dgxClient->submit(request);
        }

        if (dgxClient) {
            dgx::PoseSampleResponse remotePose;
            if (dgxClient->pollLatest(remotePose)) {
                const uint64_t nowUs = nowSteadyUs();
                const uint64_t ageUs = (nowUs > remotePose.timestampUs)
                                           ? (nowUs - remotePose.timestampUs)
                                           : 0U;
                const double ageMs = static_cast<double>(ageUs) / 1000.0;
                if (ageMs <= static_cast<double>(cfg.dgxMaxLatencyMs) && remotePose.valid) {
                    // Local pose remains the display source by design; DGX is refinement-only.
                }
            }
        }

        if (fused.valid) {
            cv::Mat R;
            cv::Rodrigues(fused.rvec, R);
            smoothPos = tvecFilter.update(fused.tvec);
            smoothEulerDeg = eulerFilter.update(radToDeg(rotationMatrixToEulerAngles(R)));

            if (firstPose) {
                prevPos = smoothPos;
                prevVel = cv::Vec3d(0, 0, 0);
                prevTs = ts;
                firstPose = false;
            } else {
                double dt = ts - prevTs;
                if (dt <= 1e-6) {
                    dt = 1e-6;
                }

                velocity = (smoothPos - prevPos) * (1.0 / dt);
                acceleration = (velocity - prevVel) * (1.0 / dt);

                prevPos = smoothPos;
                prevVel = velocity;
                prevTs = ts;
            }

            // Position display
            std::ostringstream posXText, posYText, posZText;
            posXText << std::fixed << std::setprecision(4) << "X: " << smoothPos[0] << " m";
            posYText << std::fixed << std::setprecision(4) << "Y: " << smoothPos[1] << " m";
            posZText << std::fixed << std::setprecision(4) << "Z: " << smoothPos[2] << " m";
            
            cv::putText(display, "=== POSITION ===", cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
            cv::putText(display, posXText.str(), cv::Point(20, 55), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 200, 255), 2);
            cv::putText(display, posYText.str(), cv::Point(20, 80), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 200, 255), 2);
            cv::putText(display, posZText.str(), cv::Point(20, 105), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 200, 255), 2);

            // Orientation display
            std::ostringstream rollText, pitchText, yawText;
            rollText << std::fixed << std::setprecision(2) << "Roll:  " << smoothEulerDeg[0] << " deg";
            pitchText << std::fixed << std::setprecision(2) << "Pitch: " << smoothEulerDeg[1] << " deg";
            yawText << std::fixed << std::setprecision(2) << "Yaw:   " << smoothEulerDeg[2] << " deg";
            
            cv::putText(display, "=== ORIENTATION ===", cv::Point(20, 135), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);
            cv::putText(display, rollText.str(), cv::Point(20, 160), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(100, 255, 100), 2);
            cv::putText(display, pitchText.str(), cv::Point(20, 185), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(100, 255, 100), 2);
            cv::putText(display, yawText.str(), cv::Point(20, 210), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(100, 255, 100), 2);

            // Velocity display
            std::ostringstream velXText, velYText, velZText;
            velXText << std::fixed << std::setprecision(3) << "Vx: " << velocity[0] << " m/s";
            velYText << std::fixed << std::setprecision(3) << "Vy: " << velocity[1] << " m/s";
            velZText << std::fixed << std::setprecision(3) << "Vz: " << velocity[2] << " m/s";
            
            cv::putText(display, "=== VELOCITY ===", cv::Point(20, 240), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 0, 0), 2);
            cv::putText(display, velXText.str(), cv::Point(20, 265), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 100, 100), 2);
            cv::putText(display, velYText.str(), cv::Point(20, 290), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 100, 100), 2);
            cv::putText(display, velZText.str(), cv::Point(20, 315), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 100, 100), 2);

            // Acceleration display
            std::ostringstream accXText, accYText, accZText;
            accXText << std::fixed << std::setprecision(3) << "Ax: " << acceleration[0] << " m/s^2";
            accYText << std::fixed << std::setprecision(3) << "Ay: " << acceleration[1] << " m/s^2";
            accZText << std::fixed << std::setprecision(3) << "Az: " << acceleration[2] << " m/s^2";
            
            cv::putText(display, "=== ACCELERATION ===", cv::Point(20, 345), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 0), 2);
            cv::putText(display, accXText.str(), cv::Point(20, 370), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 100), 2);
            cv::putText(display, accYText.str(), cv::Point(20, 395), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 100), 2);
            cv::putText(display, accZText.str(), cv::Point(20, 420), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 100), 2);
        }

        cv::line(display, cv::Point(splitX, 0), cv::Point(splitX, display.rows), cv::Scalar(255, 255, 255), 2);
        cv::imshow("Mirror Virtual Stereo ChArUco", display);

        csv << std::fixed << std::setprecision(6)
            << ts << ","
            << static_cast<int>(realResult.poseValid) << ","
            << realResult.rvec[0] << "," << realResult.rvec[1] << "," << realResult.rvec[2] << ","
            << realResult.tvec[0] << "," << realResult.tvec[1] << "," << realResult.tvec[2] << ","
            << static_cast<int>(mirrorResult.poseValid) << ","
            << mirrorResult.rvec[0] << "," << mirrorResult.rvec[1] << "," << mirrorResult.rvec[2] << ","
            << mirrorResult.tvec[0] << "," << mirrorResult.tvec[1] << "," << mirrorResult.tvec[2] << ","
            << static_cast<int>(fused.valid) << ","
            << smoothPos[0] << "," << smoothPos[1] << "," << smoothPos[2] << ","
            << smoothEulerDeg[0] << "," << smoothEulerDeg[1] << "," << smoothEulerDeg[2] << ","
            << velocity[0] << "," << velocity[1] << "," << velocity[2] << ","
            << acceleration[0] << "," << acceleration[1] << "," << acceleration[2] << "\n";

        std::cout << std::fixed << std::setprecision(3)
                  << "\rreal_valid=" << realResult.poseValid
                  << " real_tvec=[" << realResult.tvec[0] << ", " << realResult.tvec[1] << ", " << realResult.tvec[2] << "]"
                  << " | mirror_valid=" << mirrorResult.poseValid
                  << " mirror_tvec=[" << mirrorResult.tvec[0] << ", " << mirrorResult.tvec[1] << ", " << mirrorResult.tvec[2] << "]"
                  << " | fused_valid=" << fused.valid
                  << " fused_xyz=[" << smoothPos[0] << ", " << smoothPos[1] << ", " << smoothPos[2] << "]"
                  << std::flush;

        int key = cv::waitKey(1);
        if (key == 27) {
            break;
        }
    }

    std::cout << "\nDone.\n";

    if (dgxClient) {
        dgxClient->stop();
    }

    return 0;
}
