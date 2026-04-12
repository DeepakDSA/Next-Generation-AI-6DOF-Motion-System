#include <opencv2/opencv.hpp>
#include "aruco/ArucoDetector.hpp"
#include "aruco/PoseEstimator.hpp"
#include "mirror/MirrorCamera.hpp"

#include <iostream>
#include <iomanip>
#include <vector>

/**
 * Example application demonstrating mirror-based stereo triangulation
 * for 6DOF motion analysis using ChArUco markers.
 * 
 * Setup:
 * - Real camera with intrinsic calibration
 * - Mirror plane (e.g., at z=0, normal pointing +z)
 * - ChArUco marker detected in both direct view and mirror reflection
 * 
 * Output:
 * - Triangulated 3D positions with validation
 * - Comparison of real pose vs mirror pose
 * - Reprojection errors
 * - Debug visualization
 */

int main(int argc, char** argv) {
    // ========== Configuration ==========
    
    // ChArUco board configuration
    CharucoBoardConfig boardConfig;
    boardConfig.squaresX = 5;
    boardConfig.squaresY = 7;
    boardConfig.squareLength = 0.0136f;  // 13.6 mm (from your calibration)
    boardConfig.markerLength = 0.007f;   // 7 mm
    boardConfig.dictionary = DetectorDictionary::DICT_4X4_50;
    
    // Camera parameters
    int cameraIndex = 0;
    int frameWidth = 1280;
    int frameHeight = 720;
    std::string calibrationPath = "../data/calibration/simple_calibration.yml";
    
    // Mirror plane definition (initial guess)
    // Assume mirror is at z=0, normal pointing +Z (perpendicular to image plane)
    MirrorCamera::MirrorPlane mirrorPlane;
    mirrorPlane.normal = cv::Vec3d(1, 0, 0);    // x=0 plane (vertical mirror)
    mirrorPlane.pointOnPlane = cv::Vec3d(0, 0, 0);
    
    // ========== Initialization ==========
    
    // Open camera
    cv::VideoCapture cap(cameraIndex);
    cap.set(cv::CAP_PROP_FRAME_WIDTH, frameWidth);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, frameHeight);
    
    if (!cap.isOpened()) {
        std::cerr << "Failed to open camera\n";
        return -1;
    }
    
    // Load calibration
    PoseEstimator estimator(calibrationPath);
    if (!estimator.hasValidCalibration()) {
        std::cerr << "Invalid calibration file\n";
        return -1;
    }
    
    // Create ArucoDetector
    ArucoDetector detector(boardConfig);
    
    // Create mirror camera system
    MirrorCamera mirrorCamera(estimator.getCameraMatrix(), mirrorPlane);
    mirrorCamera.printMirrorPlaneInfo();
    
    // ========== Main Loop ==========
    
    std::cout << "Starting mirror-based stereo triangulation\n";
    std::cout << "Press 'c' to capture for mirror plane estimation\n";
    std::cout << "Press 'e' to estimate mirror plane from captures\n";
    std::cout << "Press 'ESC' to exit\n";
    
    cv::namedWindow("Mirror Stereo Triangulation", cv::WINDOW_NORMAL);
    
    std::vector<std::tuple<cv::Mat, cv::Vec3d, cv::Mat, cv::Vec3d>> captures;
    int captureCount = 0;
    
    while (true) {
        cv::Mat frame;
        cap >> frame;
        if (frame.empty()) {
            break;
        }
        
        int splitX = frameWidth / 2;
        cv::Mat realView = frame(cv::Rect(0, 0, splitX, frameHeight));
        cv::Mat mirrorView = frame(cv::Rect(splitX, 0, frameWidth - splitX, frameHeight));
        
        // Mirror flip correction
        cv::flip(mirrorView, mirrorView, 1);
        
        // Detect ChArUco in both views
        CharucoDetectionResult realDetection = detector.detectCharuco(realView, false);
        CharucoDetectionResult mirrorDetection = detector.detectCharuco(mirrorView, false);
        
        detector.drawCharuco(realView, realDetection);
        detector.drawCharuco(mirrorView, mirrorDetection);
        
        // Estimate poses
        cv::Vec3d realRvec, realTvec;
        cv::Vec3d mirrorRvec, mirrorTvec;
        
        bool realPoseValid = false;
        bool mirrorPoseValid = false;
        
        cv::Mat realR, mirrorR;
        
        if (realDetection.hasCharuco && realDetection.charucoIds.total() >= 4) {
            realPoseValid = cv::aruco::estimatePoseCharucoBoard(
                realDetection.charucoCorners,
                realDetection.charucoIds,
                detector.board(),
                estimator.getCameraMatrix(),
                estimator.getDistCoeffs(),
                realRvec,
                realTvec);
            
            if (realPoseValid) {
                cv::Rodrigues(realRvec, realR);
                cv::drawFrameAxes(realView, estimator.getCameraMatrix(),
                                 estimator.getDistCoeffs(),
                                 realRvec, realTvec, 0.02f);
            }
        }
        
        if (mirrorDetection.hasCharuco && mirrorDetection.charucoIds.total() >= 4) {
            mirrorPoseValid = cv::aruco::estimatePoseCharucoBoard(
                mirrorDetection.charucoCorners,
                mirrorDetection.charucoIds,
                detector.board(),
                estimator.getCameraMatrix(),
                estimator.getDistCoeffs(),
                mirrorRvec,
                mirrorTvec);
            
            if (mirrorPoseValid) {
                cv::Rodrigues(mirrorRvec, mirrorR);
                cv::drawFrameAxes(mirrorView, estimator.getCameraMatrix(),
                                 estimator.getDistCoeffs(),
                                 mirrorRvec, mirrorTvec, 0.02f);
            }
        }
        
        // Compose display
        cv::Mat display;
        cv::hconcat(realView, mirrorView, display);
        
        // Current status
        std::ostringstream status;
        status << "Real: " << (realPoseValid ? "OK" : "FAIL")
               << "  Mirror: " << (mirrorPoseValid ? "OK" : "FAIL")
               << "  Captures: " << captureCount;
        cv::putText(display, status.str(), cv::Point(20, 30),
                   cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
        
        // Perform triangulation if both poses are valid
        if (realPoseValid && mirrorPoseValid) {
            MirrorCamera::PoseResult poseResult;
            poseResult.realValid = true;
            poseResult.realR = realR;
            poseResult.realT = realTvec;
            poseResult.mirrorValid = true;
            poseResult.mirrorR = mirrorR;
            poseResult.mirrorT = mirrorTvec;
            
            // Get 2D image points from detections
            std::vector<cv::Point2f> realPts2D;
            for (int i = 0; i < realDetection.charucoCorners.rows; ++i) {
                realPts2D.push_back(cv::Point2f(
                    realDetection.charucoCorners.at<float>(i, 0),
                    realDetection.charucoCorners.at<float>(i, 1)
                ));
            }
            
            std::vector<cv::Point2f> mirrorPts2D;
            for (int i = 0; i < mirrorDetection.charucoCorners.rows; ++i) {
                mirrorPts2D.push_back(cv::Point2f(
                    mirrorDetection.charucoCorners.at<float>(i, 0),
                    mirrorDetection.charucoCorners.at<float>(i, 1)
                ));
            }
            
            poseResult.realImagePts = realPts2D;
            poseResult.mirrorImagePts = mirrorPts2D;
            
            // Triangulate
            auto triResult = mirrorCamera.triangulate(poseResult, estimator.getDistCoeffs());
            
            if (triResult.valid) {
                std::ostringstream triStatus;
                triStatus << "Triangulated: " << triResult.points3D.size() << " points, "
                         << "Error: " << std::fixed << std::setprecision(3)
                         << triResult.meanReprojError << "px";
                cv::putText(display, triStatus.str(), cv::Point(20, 60),
                           cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
                
                // Print details periodically
                static int frameCount = 0;
                if (frameCount % 30 == 0) {
                    std::cout << "\n--- Frame " << frameCount << " ---\n";
                    mirrorCamera.printTriangulationResult(triResult);
                    
                    std::cout << "Real Pose:\n  rvec: " << realRvec << "\n  tvec: " << realTvec << "\n";
                    std::cout << "Mirror Pose:\n  rvec: " << mirrorRvec << "\n  tvec: " << mirrorTvec << "\n";
                }
                frameCount++;
            }
        }
        
        cv::imshow("Mirror Stereo Triangulation", display);
        
        int key = cv::waitKey(1);
        if (key == 27) {  // ESC
            break;
        } else if (key == 'c' || key == 'C') {
            if (realPoseValid && mirrorPoseValid) {
                captures.push_back(std::make_tuple(realR, realTvec, mirrorR, mirrorTvec));
                std::cout << "Captured pose " << captures.size() - 1 << "\n";
                captureCount++;
            } else {
                std::cout << "Both poses must be valid to capture\n";
            }
        } else if (key == 'e' || key == 'E') {
            if (captures.size() >= 3) {
                std::cout << "Estimating mirror plane from " << captures.size() << " captures...\n";
                auto estimatedPlane = MirrorCamera::estimateMirrorPlane(captures);
                
                if (estimatedPlane.has_value()) {
                    std::cout << "Mirror plane estimated successfully!\n";
                    mirrorCamera.setMirrorPlane(estimatedPlane.value());
                    mirrorCamera.printMirrorPlaneInfo();
                } else {
                    std::cout << "Failed to estimate mirror plane\n";
                }
            } else {
                std::cout << "Need at least 3 captures (have " << captures.size() << ")\n";
            }
        }
    }
    
    std::cout << "\nDone.\n";
    return 0;
}
