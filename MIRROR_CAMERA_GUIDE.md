# Mirror-Based Virtual Camera System for 6DOF Motion Analysis

## Overview

This module implements a **mirror-based stereo triangulation system** for enhanced 3D position estimation in your 6DOF motion analysis system. Instead of using traditional stereo cameras, it leverages a mirror to create a virtual second camera, enabling triangulation with a single physical camera.

## Mathematical Foundation

### 1. Mirror Plane Representation

A mirror plane is defined by:
- **Normal vector** `n` (unit vector perpendicular to mirror)
- **Point on plane** `p0`

Any point on the plane satisfies: `n · (X - p0) = 0`

### 2. Point Reflection Formula

To reflect a point P across the mirror plane:

```
P' = P - 2 * (n · (P - p0)) * n
```

Where:
- `n · (P - p0)` measures signed distance from point to plane
- `n` determines reflection direction

### 3. Reflection Matrix

For general linear transformations, the reflection matrix is:

```
R_mirror = I - 2 * n * n^T
```

This 3×3 matrix reflects any vector when multiplied.

### 4. Camera Pose Reflection

Given a real camera pose `(R, t)`, the virtual mirror camera pose is:

```
R' = R_mirror * R
t' = R_mirror * (t - p0) + p0
```

Where:
- `R` is rotation matrix (3×3)
- `t` is translation vector (3×1)
- Both get transformed by the reflection

### 5. Triangulation

From two camera views (real and mirror):

1. **Create projection matrices:**
   ```
   P1 = K * [R | t]      (real camera)
   P2 = K * [R' | t']    (mirror camera)
   ```

2. **Use linear triangulation:**
   ```
   cv::triangulatePoints(P1, P2, pts1, pts2, points4D)
   ```

3. **Convert from homogeneous to 3D:**
   ```
   X = [X/w, Y/w, Z/w]  where [X,Y,Z,w]^T is homogeneous point
   ```

## Usage Guide

### Basic Example

```cpp
#include "mirror/MirrorCamera.hpp"

// 1. Load camera calibration
PoseEstimator estimator("calibration.yml");
cv::Mat K = estimator.getCameraMatrix();
cv::Mat D = estimator.getDistCoeffs();

// 2. Define mirror plane
MirrorCamera::MirrorPlane plane;
plane.normal = cv::Vec3d(1, 0, 0);        // x=0 plane (vertical mirror)
plane.pointOnPlane = cv::Vec3d(0, 0, 0);

// 3. Create mirror camera system
MirrorCamera mirrorCam(K, plane);

// 4. Detect ChArUco in real and mirror views
CharucoDetectionResult realCarcDetection = ...   // Your detection code
CharucoDetectionResult mirrorDetection = ...     

// 5. Estimate poses (real and mirror cameras)
cv::Mat realR, mirrorR;
cv::Vec3d realT, mirrorT;
// ... pose estimation code ...

// 6. Triangulate
MirrorCamera::PoseResult poseResult;
poseResult.realValid = true;
poseResult.realR = realR;
poseResult.realT = realT;
poseResult.mirrorValid = true;
poseResult.mirrorR = mirrorR;
poseResult.mirrorT = mirrorT;
poseResult.realImagePts = ...;   // 2D points in real image
poseResult.mirrorImagePts = ...;  // 2D points in mirror image

auto triResult = mirrorCam.triangulate(poseResult, D);

// 7. Access results
for (const auto& pt3D : triResult.points3D) {
    std::cout << "3D Point: " << pt3D << "\n";
}
std::cout << "Mean reprojection error: " << triResult.meanReprojError << "px\n";
```

### Mirror Image Correction

Since mirrors create left-right inversion, correct image points:

```cpp
std::vector<cv::Point2f> corrected = MirrorCamera::correctMirrorImagePoints(
    mirrorImagePoints,
    imageWidth
);
```

This flips the x-coordinate: `x_corrected = width - 1 - x_original`

### Automatic Mirror Plane Estimation

If you don't know the mirror plane beforehand:

```cpp
// Collect multiple pose pairs from different viewpoints
std::vector<std::tuple<cv::Mat, cv::Vec3d, cv::Mat, cv::Vec3d>> captures;

for (int i = 0; i < 5; ++i) {
    auto [realR, realT, mirrorR, mirrorT] = capturePoses();
    captures.push_back(std::make_tuple(realR, realT, mirrorR, mirrorT));
}

// Estimate mirror plane using PCA
auto optionalPlane = MirrorCamera::estimateMirrorPlane(captures);
if (optionalPlane.has_value()) {
    mirrorCam.setMirrorPlane(optionalPlane.value());
    mirrorCam.printMirrorPlaneInfo();
}
```

**How it works:**
1. Computes camera centers for each pose pair
2. Finds midpoints between corresponding cameras
3. Fits a plane to midpoints using PCA
4. The smallest eigenvalue's eigenvector becomes the mirror normal

## Class Reference

### `MirrorPlane`

```cpp
struct MirrorPlane {
    cv::Vec3d normal;         // Unit normal vector
    cv::Vec3d pointOnPlane;   // Any point on the plane
};
```

### `PoseResult`

```cpp
struct PoseResult {
    bool realValid;
    cv::Mat realR;
    cv::Vec3d realT;
    
    bool mirrorValid;
    cv::Mat mirrorR;
    cv::Vec3d mirrorT;
    
    std::vector<cv::Point2f> realImagePts;
    std::vector<cv::Point2f> mirrorImagePts;
};
```

### `TriangulationResult`

```cpp
struct TriangulationResult {
    std::vector<cv::Point3d> points3D;     // Triangulated 3D points
    std::vector<double> reprojErrors;      // Error for each point
    double meanReprojError;                // Root mean square error
    bool valid;                            // Success flag
};
```

### Key Methods

| Method | Purpose |
|--------|---------|
| `computeReflectionMatrix(n)` | Creates 3×3 reflection matrix from normal vector |
| `reflectPoint(P, plane)` | Reflects a 3D point across mirror plane |
| `reflectPose(R, t)` | Computes virtual camera pose |
| `createProjectionMatrix(R, t)` | Builds 3×4 projection matrix |
| `triangulate(poseResult, D)` | Triangulates 3D points from two views |
| `correctMirrorImagePoints(pts, width)` | Corrects for mirror left-right flip |
| `computeReprojectionError(...)` | Evaluates triangulation quality |
| `validateTriangulatedPoint(...)` | Checks if point is in front of cameras |
| `estimateMirrorPlane(captures)` | Auto-estimates mirror plane from data |

## Validation & Quality Control

### Reprojection Error

Triangulated points should reproject accurately to both cameras:

```
error = √[(x_proj - x_obs)² + (y_proj - y_obs)²]
```

- **Good**: < 1-2 pixels
- **Acceptable**: < 5 pixels
- **Poor**: > 5 pixels

### Point Validity

A valid triangulated point must be:
1. In front of both cameras (Z > 0)
2. Have low reprojection error
3. Satisfy epipolar geometry constraints

### Debugging

```cpp
// Enable detailed output
mirrorCam.printMirrorPlaneInfo();
mirrorCam.printTriangulationResult(triResult);

// Validate individual points
for (const auto& pt3D : triResult.points3D) {
    bool valid = mirrorCam.validateTriangulatedPoint(pt3D, poseResult, D);
    std::cout << "Point valid: " << (valid ? "Yes" : "No") << "\n";
}
```

## Running the Example Application

The included `mirror_stereo_triangulation` application demonstrates full integration:

```bash
cd build
./mirror_stereo_triangulation
```

**Controls:**
- `c` - Capture current pose pair (for mirror plane estimation)
- `e` - Estimate mirror plane from 3+ captures
- `ESC` - Exit

**Output:**
- Real and mirror views side-by-side
- Triangulated points with error estimates
- Live pose estimates
- Mirror plane information

## Common Issues & Solutions

| Issue | Cause | Solution |
|-------|-------|----------|
| No poses detected | Mirror not visible | Ensure marker is in both real and mirror views |
| High reprojection error | Poor calibration | Re-calibrate camera |
| | Mirror plane incorrect | Estimate mirror plane from multiple captures |
| Triangulated points behind camera | Bad pose estimate | Verify marker detection quality |
| Unstable results | Low feature count | Use larger/higher-contrast markers |

## Performance Tips

1. **Ensure good ChArUco detection** in both real and mirror views
2. **Use quality camera calibration** - intrinsic errors compound
3. **Place mirror perpendicular to camera** for optimal reflection
4. **Collect diverse views** when estimating mirror plane (different distances/angles)
5. **Filter triangulated points** by reprojection error before analysis

## Mathematical Reference

### Rodrigues Formula (Angle-Axis to Rotation Matrix)

```
R = I + sin(θ) * [r]_× + (1 - cos(θ)) * [r]_×²

where [r]_× is skew-symmetric matrix of unit vector r
      θ is rotation angle
```

### Camera Projection

3D world point to 2D image point:
```
p = K * R * P + K * t
p_normalized = p / p.z
```

### Homogeneous Coordinates

4D point from triangulation converted to 3D:
```
P = [X, Y, Z, W]^T → [X/W, Y/W, Z/W]^T
```

## References

- OpenCV ArUco: https://docs.opencv.org/master/d5/dae/tutorial_aruco_detection.html
- Triangulation: https://docs.opencv.org/master/d9/d0c/group__calib3d.html
- Mirror transformations: Computer Vision standard references

## Files

- `include/mirror/MirrorCamera.hpp` - Header with full API
- `src/mirror/MirrorCamera.cpp` - Implementation
- `apps/mirror_stereo_triangulation.cpp` - Example application

---

**Next Steps:**
1. Run example application to verify setup
2. Calibrate your specific mirror plane
3. Integrate triangulated points into your motion analysis pipeline
4. Validate against known physical measurements
