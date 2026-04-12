#pragma once

#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <opencv2/core.hpp>

#include <string>

#include "network/DgxProtocol.hpp"

namespace dgx {

struct DataProcessorConfig {
    std::string calibrationPath = "../data/calibration/simple_calibration.yml";
    int squaresX = 5;
    int squaresY = 7;
    float squareLength = 0.04F;
    float markerLength = 0.02F;
    std::string dictionary = "4x4_50";
};

class DataProcessor {
public:
    explicit DataProcessor(const DataProcessorConfig& config);

    bool isReady() const;
    PoseSampleResponse process(const PoseSampleRequest& request) const;

private:
    static cv::Ptr<cv::aruco::Dictionary> createDictionary(const std::string& dictName);
    static cv::Mat makeCharucoCornersMat(const CharucoPacketView& view);
    static cv::Mat makeCharucoIdsMat(const CharucoPacketView& view);
    static cv::Mat localCameraMatrix(const cv::Mat& globalK, const cv::Rect& roi, bool flipX);
    static cv::Vec3d averageRvec(const cv::Vec3d& a, const cv::Vec3d& b);
    static void applyMirrorVirtualCameraTransform(cv::Vec3d& rvec, cv::Vec3d& tvec);
    static bool estimatePose(
        const cv::Mat& corners,
        const cv::Mat& ids,
        const cv::Ptr<cv::aruco::CharucoBoard>& board,
        const cv::Mat& cameraMatrix,
        const cv::Mat& distCoeffs,
        cv::Vec3d& rvec,
        cv::Vec3d& tvec);

    bool ready = false;
    cv::Mat cameraMatrix;
    cv::Mat distCoeffs;
    cv::Ptr<cv::aruco::CharucoBoard> board;
};

}  // namespace dgx
