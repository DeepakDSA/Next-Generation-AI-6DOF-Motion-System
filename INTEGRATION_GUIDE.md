# Integration Guide: Adding Triangulation to Existing System

This guide shows how to integrate the mirror-based triangulation into your existing `charuco_mirror_virtual_stereo` application.

## Step 1: Add Mirror Camera Header to Main App

In `apps/charuco_mirror_virtual_stereo.cpp`, add:

```cpp
#include "mirror/MirrorCamera.hpp"
```

## Step 2: Initialize Mirror Camera System

In the main tracking loop initialization, add mirror camera:

```cpp
// After loading calibration
PoseEstimator estimator(cfg.calibrationPath);

// Define mirror plane (customize based on your setup)
MirrorCamera::MirrorPlane mirrorPlane;
mirrorPlane.normal = cv::Vec3d(1, 0, 0);      // y-z plane mirror
mirrorPlane.pointOnPlane = cv::Vec3d(0, 0, 0);

// Create mirror camera system
MirrorCamera mirrorCam(estimator.getCameraMatrix(), mirrorPlane);
```

## Step 3: Capture Image Points from Detections

When you have valid detections, extract 2D image points:

```cpp
std::vector<cv::Point2f> realPts2D;
std::vector<cv::Point2f> mirrorPts2D;

// From real detection
if (realResult.poseValid && realResult.detection.hasCharuco) {
    for (int i = 0; i < realResult.detection.charucoCorners.rows; ++i) {
        realPts2D.push_back(cv::Point2f(
            realResult.detection.charucoCorners.at<float>(i, 0),
            realResult.detection.charucoCorners.at<float>(i, 1)
        ));
    }
}

// From mirror detection
if (mirrorResult.poseValid && mirrorResult.detection.hasCharuco) {
    for (int i = 0; i < mirrorResult.detection.charucoCorners.rows; ++i) {
        mirrorPts2D.push_back(cv::Point2f(
            mirrorResult.detection.charucoCorners.at<float>(i, 0),
            mirrorResult.detection.charucoCorners.at<float>(i, 1)
        ));
    }
    // Correct for mirror left-right flip
    mirrorPts2D = MirrorCamera::correctMirrorImagePoints(
        mirrorPts2D,
        frame.cols / 2  // width of mirror view
    );
}
```

## Step 4: Perform Triangulation

```cpp
MirrorCamera::PoseResult poseResult;
poseResult.realValid = realResult.poseValid;
poseResult.realR = realRMat;  // Convert rvec to matrix using cv::Rodrigues
poseResult.realT = realResult.tvec;
poseResult.mirrorValid = mirrorResult.poseValid;
poseResult.mirrorR = mirrorRMat;
poseResult.mirrorT = mirrorResult.tvec;
poseResult.realImagePts = realPts2D;
poseResult.mirrorImagePts = mirrorPts2D;

// Triangulate
auto triResult = mirrorCam.triangulate(poseResult, estimator.getDistCoeffs());

if (triResult.valid) {
    // Use triangulated points
    for (const auto& pt3D : triResult.points3D) {
        std::cout << "3D Point: " << pt3D << "\n";
    }
    std::cout << "Reprojection error: " << triResult.meanReprojError << "px\n";
}
```

## Step 5: Add to CSV Output

Update your CSV writing to include triangulated points:

```cpp
// In CSV header
csv << "time,"
    << "...<existing columns>..."
    << "tri_valid,tri_points_count,tri_error,"
    << "tri_x,tri_y,tri_z\n";

// In main loop
if (triResult.valid && !triResult.points3D.empty()) {
    // Use centroid of triangulated points
    cv::Point3d mean(0, 0, 0);
    for (const auto& pt : triResult.points3D) {
        mean.x += pt.x;
        mean.y += pt.y;
        mean.z += pt.z;
    }
    mean.x /= triResult.points3D.size();
    mean.y /= triResult.points3D.size();
    mean.z /= triResult.points3D.size();
    
    csv << "1,"
        << triResult.points3D.size() << ","
        << triResult.meanReprojError << ","
        << mean.x << "," << mean.y << "," << mean.z << "\n";
} else {
    csv << "0,0,0,0,0,0\n";
}
```

## Step 6: Display Triangulation Results on Screen

```cpp
if (triResult.valid) {
    std::ostringstream triStatus;
    triStatus << std::fixed << std::setprecision(4)
              << "Triangulated: " << triResult.points3D.size() << " pts | "
              << "Error: " << triResult.meanReprojError << " px";
    
    cv::putText(display, triStatus.str(), cv::Point(20, 450),
               cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);
    
    // Show triangulated point coordinates
    if (!triResult.points3D.empty()) {
        const auto& firstPt = triResult.points3D[0];
        std::ostringstream ptStatus;
        ptStatus << std::fixed << std::setprecision(3)
                 << "3D("
                 << firstPt.x << ", "
                 << firstPt.y << ", "
                 << firstPt.z << ")";
        cv::putText(display, ptStatus.str(), cv::Point(20, 480),
                   cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 200, 0), 1);
    }
}
```

## Step 7: Mirror Plane Estimation (Optional)

To dynamically estimate the mirror plane:

```cpp
static std::vector<std::tuple<cv::Mat, cv::Vec3d, cv::Mat, cv::Vec3d>> captures;

// In main loop, on 'E' key press:
if (key == 'e' || key == 'E') {
    if (realResult.poseValid && mirrorResult.poseValid) {
        captures.push_back(std::make_tuple(
            realRMat, realResult.tvec,
            mirrorRMat, mirrorResult.tvec
        ));
        std::cout << "Captured pose " << captures.size() << "\n";
    }
    
    if (captures.size() >= 3) {
        std::cout << "Estimating mirror plane...\n";
        auto optPlane = MirrorCamera::estimateMirrorPlane(captures);
        if (optPlane.has_value()) {
            mirrorCam.setMirrorPlane(optPlane.value());
            std::cout << "Mirror plane updated!\n";
            mirrorCam.printMirrorPlaneInfo();
        }
    }
}
```

## Step 8: Add Calibration Commands

```cpp
// On 'M' key press - manually set mirror plane
if (key == 'm' || key == 'M') {
    // Example: vertical mirror at x=0
    MirrorCamera::MirrorPlane newPlane;
    newPlane.normal = cv::Vec3d(1, 0, 0);
    newPlane.pointOnPlane = cv::Vec3d(0, 0, 0);
    mirrorCam.setMirrorPlane(newPlane);
    std::cout << "Mirror plane set manually\n";
    mirrorCam.printMirrorPlaneInfo();
}
```

## Complete Integration Example

Here's a complete minimal example of the integration:

```cpp
#include <opencv2/opencv.hpp>
#include "aruco/ArucoDetector.hpp"
#include "aruco/PoseEstimator.hpp"
#include "mirror/MirrorCamera.hpp"
#include <iostream>

int main() {
    // Setup
    PoseEstimator estimator("calibration.yml");
    ArucoDetector detector(boardConfig);
    
    MirrorCamera::MirrorPlane plane;
    plane.normal = cv::Vec3d(1, 0, 0);
    plane.pointOnPlane = cv::Vec3d(0, 0, 0);
    
    MirrorCamera mirrorCam(estimator.getCameraMatrix(), plane);
    
    // Main loop
    while (true) {
        cv::Mat frame;
        cap >> frame;
        
        // Split and detect
        cv::Mat realView = frame(cv::Rect(0, 0, frame.cols/2, frame.rows));
        cv::Mat mirrorView = frame(cv::Rect(frame.cols/2, 0, frame.cols/2, frame.rows));
        cv::flip(mirrorView, mirrorView, 1);
        
        auto realDet = detector.detectCharuco(realView, false);
        auto mirrorDet = detector.detectCharuco(mirrorView, false);
        
        // Estimate poses
        cv::Mat realR, mirrorR;
        cv::Vec3d realT, mirrorT;
        bool realValid = estimatePose(...);
        bool mirrorValid = estimatePose(...);
        
        if (realValid && mirrorValid) {
            // Build pose result
            MirrorCamera::PoseResult poseResult;
            poseResult.realValid = true;
            poseResult.realR = realR;
            poseResult.realT = realT;
            poseResult.mirrorValid = true;
            poseResult.mirrorR = mirrorR;
            poseResult.mirrorT = mirrorT;
            // ... add image points ...
            
            // Triangulate
            auto tri = mirrorCam.triangulate(poseResult, estimator.getDistCoeffs());
            
            if (tri.valid) {
                std::cout << "Triangulated "
                         << tri.points3D.size() << " points\n";
            }
        }
        
        if (cv::waitKey(1) == 27) break;
    }
    
    return 0;
}
```

## Tips for Success

1. **Verify poses first** - Make sure real and mirror poses are both detected before triangulating
2. **Correct mirror points** - Always apply `correctMirrorImagePoints()` to mirror image points
3. **Check reprojection error** - Points with error > 5px should be filtered out
4. **Validate points** - Check images to ensure marker is visible in both views
5. **Tune mirror plane** - Use manual setting or auto-estimation based on your setup
6. **Log results** - Write triangulated points to CSV for later analysis

## Troubleshooting

**Q: Triangulation returns no points**
- A: Check that both poses are valid and have matching detections

**Q: High reprojection errors (>10px)**
- A: Recalibrate camera or check mirror plane is correct

**Q: Points behind camera**
- A: Mirror plane orientation is likely wrong; use `validatTriangulatedPoint()`

**Q: Inconsistent poses**
- A: Verify ChArUco detection quality; try increasing board size or lighting

---

For complete API reference, see [MIRROR_CAMERA_GUIDE.md](MIRROR_CAMERA_GUIDE.md)
