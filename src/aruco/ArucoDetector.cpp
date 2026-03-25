#include "aruco/ArucoDetector.hpp"

ArucoDetector::ArucoDetector() {
    dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
}
void ArucoDetector::detect(
    const cv::Mat& frame,
    std::vector<std::vector<cv::Point2f>>& corners,
    std::vector<int>& ids
) {
    cv::Mat gray;
    cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

    cv::aruco::DetectorParameters params;
    cv::aruco::ArucoDetector detector(dictionary, params);

    detector.detectMarkers(gray, corners, ids);
}

void ArucoDetector::draw(
    cv::Mat& frame,
    const std::vector<std::vector<cv::Point2f>>& corners,
    const std::vector<int>& ids
) {
    if (!ids.empty()) {
        cv::aruco::drawDetectedMarkers(frame, corners, ids);
    }
}