#pragma once
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>

class PoseEstimator {
public:
    PoseEstimator();

    void estimate(
        const std::vector<std::vector<cv::Point2f>>& corners,
        float markerLength,
        std::vector<cv::Vec3d>& rvecs,
        std::vector<cv::Vec3d>& tvecs
    );

    void drawAxes(
        cv::Mat& frame,
        const std::vector<cv::Vec3d>& rvecs,
        const std::vector<cv::Vec3d>& tvecs
    );

private:
    cv::Mat cameraMatrix;
    cv::Mat distCoeffs;
};

// ✅ ADD THIS (outside class)
cv::Vec3d rotationMatrixToEulerAngles(const cv::Mat& R);