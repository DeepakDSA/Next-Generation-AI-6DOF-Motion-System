#include "aruco/ArucoDetector.hpp"

int ArucoDetector::toCvDictionaryId(DetectorDictionary dictionaryType) {
    switch (dictionaryType) {
        case DetectorDictionary::DICT_5X5_100:
            return cv::aruco::DICT_5X5_100;
        case DetectorDictionary::DICT_4X4_50:
        default:
            return cv::aruco::DICT_4X4_50;
    }
}

ArucoDetector::ArucoDetector(const CharucoBoardConfig& config)
    : dictionary(cv::makePtr<cv::aruco::Dictionary>(
          cv::aruco::getPredefinedDictionary(toCvDictionaryId(config.dictionary)))),
      detectorParams(cv::makePtr<cv::aruco::DetectorParameters>()),
      charucoBoard(cv::makePtr<cv::aruco::CharucoBoard>(
          cv::Size(config.squaresX, config.squaresY),
          config.squareLength,
          config.markerLength,
          *dictionary)) {
    detectorParams->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    detectorParams->cornerRefinementMaxIterations = 30;
    detectorParams->cornerRefinementMinAccuracy = 0.01;
}

void ArucoDetector::detect(
    const cv::Mat& frame,
    std::vector<std::vector<cv::Point2f>>& corners,
    std::vector<int>& ids
) {
    cv::Mat gray;
    cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

    cv::aruco::detectMarkers(gray, dictionary, corners, ids, detectorParams);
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

CharucoDetectionResult ArucoDetector::detectCharuco(
    const cv::Mat& frame,
    bool mirrorCompensation
) const {
    CharucoDetectionResult result;

    if (frame.empty()) {
        return result;
    }

    cv::Mat processingFrame = frame;
    if (mirrorCompensation) {
        cv::flip(frame, processingFrame, 1);
    }

    cv::Mat gray;
    cv::cvtColor(processingFrame, gray, cv::COLOR_BGR2GRAY);

    cv::aruco::detectMarkers(
        gray,
        dictionary,
        result.markerCorners,
        result.markerIds,
        detectorParams);

    result.hasMarkers = !result.markerIds.empty();

    if (result.hasMarkers) {
        cv::aruco::interpolateCornersCharuco(
            result.markerCorners,
            result.markerIds,
            gray,
            charucoBoard,
            result.charucoCorners,
            result.charucoIds);
    }

    result.hasCharuco = !result.charucoCorners.empty() && !result.charucoIds.empty();
    return result;
}

void ArucoDetector::drawCharuco(
    cv::Mat& frame,
    const CharucoDetectionResult& result
) const {
    if (result.hasMarkers) {
        cv::aruco::drawDetectedMarkers(frame, result.markerCorners, result.markerIds);
    }

    if (result.hasCharuco) {
        cv::aruco::drawDetectedCornersCharuco(
            frame,
            result.charucoCorners,
            result.charucoIds,
            cv::Scalar(255, 0, 0));
    }
}

const cv::Ptr<cv::aruco::CharucoBoard>& ArucoDetector::board() const {
    return charucoBoard;
}