#pragma once
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>

enum class DetectorDictionary {
    DICT_4X4_50,
    DICT_5X5_100
};

struct CharucoBoardConfig {
    int squaresX = 5;
    int squaresY = 7;
    float squareLength = 0.04F;
    float markerLength = 0.02F;
    DetectorDictionary dictionary = DetectorDictionary::DICT_4X4_50;
};

struct CharucoDetectionResult {
    std::vector<std::vector<cv::Point2f>> markerCorners;
    std::vector<int> markerIds;
    cv::Mat charucoCorners;
    cv::Mat charucoIds;
    bool hasMarkers = false;
    bool hasCharuco = false;
};

class ArucoDetector {
public:
    explicit ArucoDetector(const CharucoBoardConfig& config = CharucoBoardConfig());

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

    CharucoDetectionResult detectCharuco(
        const cv::Mat& frame,
        bool mirrorCompensation = false
    ) const;

    void drawCharuco(
        cv::Mat& frame,
        const CharucoDetectionResult& result
    ) const;

    const cv::Ptr<cv::aruco::CharucoBoard>& board() const;

private:
    static int toCvDictionaryId(DetectorDictionary dictionary);

    cv::Ptr<cv::aruco::Dictionary> dictionary;
    cv::Ptr<cv::aruco::DetectorParameters> detectorParams;
    cv::Ptr<cv::aruco::CharucoBoard> charucoBoard;
};