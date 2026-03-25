#pragma once
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>

class ArucoDetector {
public:
    ArucoDetector();

    void detect(
        const cv::Mat& frame,
        std::vector<std::vector<cv::Point2f>>& corners,
        std::vector<int>& ids
    );

    void draw(
        cv::Mat& frame,
        const std::vector<std::vector<cv::Point2f>>& corners,
        const std::vector<int>& ids
    );

private:
    cv::aruco::Dictionary dictionary;
};