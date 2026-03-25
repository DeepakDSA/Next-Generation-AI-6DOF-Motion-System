#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <iostream>
#include "processing/MotionAnalyzer.hpp"
int main() {

    cv::VideoCapture cap(0);
    if (!cap.isOpened()) {
        std::cout << "Camera not opened\n";
        return -1;
    }

    cv::Ptr<cv::aruco::Dictionary> dictionary =
    cv::makePtr<cv::aruco::Dictionary>(
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250)
    );
    float markerLength = 0.05; // 5 cm

    std::vector<std::vector<cv::Point3f>> objectPoints;
    std::vector<std::vector<cv::Point2f>> imagePoints;

    std::cout << "Press SPACE to capture, C to calibrate\n";

    while (true) {

        cv::Mat frame, gray;
        cap >> frame;
        if (frame.empty()) break;

        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> corners;

        cv::aruco::detectMarkers(gray, dictionary, corners, ids);

        cv::aruco::drawDetectedMarkers(frame, corners, ids);

        cv::imshow("Simple Aruco Calibration", frame);

        char key = cv::waitKey(1);

        if (key == 27) break;

        if (key == ' ') {

            if (!ids.empty()) {

                std::vector<cv::Point3f> obj;
                std::vector<cv::Point2f> img;

                float half = markerLength / 2;

                // 3D points (marker corners)
                obj.push_back(cv::Point3f(-half, -half, 0));
                obj.push_back(cv::Point3f( half, -half, 0));
                obj.push_back(cv::Point3f( half,  half, 0));
                obj.push_back(cv::Point3f(-half,  half, 0));

                // 2D points
                for (int i = 0; i < 4; i++) {
                    img.push_back(corners[0][i]);
                }

                objectPoints.push_back(obj);
                imagePoints.push_back(img);

                std::cout << "Captured frame\n";
            }
        }

        if (key == 'c') {

            if (imagePoints.size() < 10) {
                std::cout << "Need more frames\n";
                continue;
            }

            cv::Mat cameraMatrix, distCoeffs;
            std::vector<cv::Mat> rvecs, tvecs;

            double error = cv::calibrateCamera(
                objectPoints,
                imagePoints,
                gray.size(),
                cameraMatrix,
                distCoeffs,
                rvecs,
                tvecs
            );

            std::cout << "\nCalibration done\n";
            std::cout << "Error: " << error << std::endl;

            cv::FileStorage fs("simple_calibration.yml", cv::FileStorage::WRITE);
            fs << "cameraMatrix" << cameraMatrix;
            fs << "distCoeffs" << distCoeffs;
            fs.release();

            std::cout << "Saved simple_calibration.yml\n";
        }
    }

    cap.release();
    return 0;
}