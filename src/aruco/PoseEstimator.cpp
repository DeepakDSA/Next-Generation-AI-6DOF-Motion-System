#include "aruco/PoseEstimator.hpp"
#include <iostream>

// ✅ Constructor: load calibration
PoseEstimator::PoseEstimator() {

    std::string path = "../data/calibration/simple_calibration.yml";

    cv::FileStorage fs(path, cv::FileStorage::READ);

    if (!fs.isOpened()) {
        std::cout << "❌ Failed to open calibration file\n";

        // fallback
        cameraMatrix = (cv::Mat_<double>(3,3) <<
            800, 0, 320,
            0, 800, 240,
            0, 0, 1);

        distCoeffs = cv::Mat::zeros(5,1,CV_64F);
        return;
    }

    fs["cameraMatrix"] >> cameraMatrix;
    fs["distCoeffs"] >> distCoeffs;
    fs.release();

    std::cout << "✅ Calibration loaded\n";
}

// ✅ Pose estimation
void PoseEstimator::estimate(
    const std::vector<std::vector<cv::Point2f>>& corners,
    float markerLength,
    std::vector<cv::Vec3d>& rvecs,
    std::vector<cv::Vec3d>& tvecs
) {
    if (!corners.empty()) {
        cv::aruco::estimatePoseSingleMarkers(
            corners,
            markerLength,
            cameraMatrix,
            distCoeffs,
            rvecs,
            tvecs
        );
    }
}

// ✅ Draw axes
void PoseEstimator::drawAxes(
    cv::Mat& frame,
    const std::vector<cv::Vec3d>& rvecs,
    const std::vector<cv::Vec3d>& tvecs
) {
    for (size_t i = 0; i < rvecs.size(); i++) {
        cv::drawFrameAxes(
            frame,
            cameraMatrix,
            distCoeffs,
            rvecs[i],
            tvecs[i],
            0.05
        );
    }
}

// ✅ Euler conversion (ONLY defined here)
cv::Vec3d rotationMatrixToEulerAngles(const cv::Mat& R) {

    double sy = sqrt(R.at<double>(0,0) * R.at<double>(0,0) +
                     R.at<double>(1,0) * R.at<double>(1,0));

    bool singular = sy < 1e-6;

    double x, y, z;

    if (!singular) {
        x = atan2(R.at<double>(2,1), R.at<double>(2,2)); // roll
        y = atan2(-R.at<double>(2,0), sy);              // pitch
        z = atan2(R.at<double>(1,0), R.at<double>(0,0)); // yaw
    } else {
        x = atan2(-R.at<double>(1,2), R.at<double>(1,1));
        y = atan2(-R.at<double>(2,0), sy);
        z = 0;
    }

    return cv::Vec3d(x, y, z);
}