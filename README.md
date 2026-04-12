# 6DOF Motion System (ChArUco + Mirror Virtual Stereo)

This project provides a real-time 6DOF motion analysis pipeline in C++ with OpenCV ArUco/ChArUco using one webcam and a mirror-based dual view.

## Features

- ChArUco board detection using `DICT_4X4_50`
- Camera calibration from captured ChArUco samples
- Real-time pose estimation (`estimatePoseCharucoBoard` or optional `solvePnP`)
- Mirror-based virtual stereo from a single camera frame split into real + mirror regions
- Pose fusion across the two views for improved stability
- Motion analysis (velocity and acceleration by discrete differentiation)
- Moving-average smoothing for translation and orientation
- Real-time overlays: marker/corner visualization, axes, XYZ + Roll/Pitch/Yaw
- CSV output for post-analysis

## Build

```bash
cmake -S . -B build
cmake --build build --target charuco_mirror_virtual_stereo
```

## 1) Camera Calibration (capture 30-40 images)

Run calibration mode:

```bash
./build/charuco_mirror_virtual_stereo \
	--mode calibrate \
	--cam 0 \
	--w 1280 \
	--h 720 \
	--squares-x 5 \
	--squares-y 7 \
	--square-len 0.04 \
	--marker-len 0.02 \
	--dict 4x4_50 \
	--calib data/calibration/simple_calibration.yml \
	--min-calib-frames 30
```

Calibration controls:

- `SPACE`: capture current ChArUco sample
- `C`: calibrate and save `cameraMatrix` + `distCoeffs`
- `ESC`: exit

## 2) Real-Time Tracking (Mirror Virtual Stereo)

Run tracking mode:

```bash
./build/charuco_mirror_virtual_stereo \
	--mode track \
	--cam 0 \
	--split-x 640 \
	--w 1280 \
	--h 720 \
	--squares-x 5 \
	--squares-y 7 \
	--square-len 0.04 \
	--marker-len 0.02 \
	--dict 4x4_50 \
	--calib data/calibration/simple_calibration.yml \
	--smooth-window 7
```

Optional:

- `--solvepnp`: use `cv::solvePnP` path instead of `estimatePoseCharucoBoard`
- `--csv <name.csv>`: output CSV filename (saved under `data/output/`)

## Outputs

- Accurate pose estimate: `X, Y, Z, Roll, Pitch, Yaw`
- Smoothed tracking for stable motion readout
- Velocity and acceleration (`m/s`, `m/s^2`)
- CSV log at `data/output/mirror_charuco_pose.csv` with per-view and fused measurements

## Notes

- Use good lighting and avoid excessive motion blur.
- Keep calibration captures diverse (distance, angle, location in frame).
- For coordinate consistency, mirror-view pose is transformed into a virtual-camera-consistent frame before fusion.
- The architecture is ready to extend to true multi-camera fusion by replacing the mirror transform with extrinsic calibration between cameras.
