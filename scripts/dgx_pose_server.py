#!/usr/bin/env python3
import argparse
import socket
import struct
from typing import Tuple

import cv2
import numpy as np


def recv_exact(conn: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("Socket closed by peer")
        buf.extend(chunk)
    return bytes(buf)


def recv_packet(conn: socket.socket) -> bytes:
    header = recv_exact(conn, 4)
    (size,) = struct.unpack("!I", header)
    if size == 0:
        return b""
    return recv_exact(conn, size)


def send_packet(conn: socket.socket, payload: bytes) -> None:
    conn.sendall(struct.pack("!I", len(payload)))
    if payload:
        conn.sendall(payload)


def rotation_matrix_to_euler_degrees(R: np.ndarray) -> Tuple[float, float, float]:
    # Returns roll, pitch, yaw in degrees using XYZ convention.
    sy = np.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
    singular = sy < 1e-6

    if not singular:
        roll = np.arctan2(R[2, 1], R[2, 2])
        pitch = np.arctan2(-R[2, 0], sy)
        yaw = np.arctan2(R[1, 0], R[0, 0])
    else:
        roll = np.arctan2(-R[1, 2], R[1, 1])
        pitch = np.arctan2(-R[2, 0], sy)
        yaw = 0.0

    return float(np.degrees(roll)), float(np.degrees(pitch)), float(np.degrees(yaw))


def load_calibration(path: str):
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise RuntimeError(f"Failed to open calibration file: {path}")

    K = fs.getNode("cameraMatrix").mat()
    if K is None:
        K = fs.getNode("camera_matrix").mat()

    D = fs.getNode("distCoeffs").mat()
    if D is None:
        D = fs.getNode("dist_coeffs").mat()

    fs.release()

    if K is None or D is None:
        raise RuntimeError("Calibration file missing camera matrix or distortion coefficients")

    return K, D


def create_aruco_detector(dictionary):
    # OpenCV API changed across versions. Support both class-based and function-based detection.
    if hasattr(cv2.aruco, "DetectorParameters") and hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
        det = cv2.aruco.ArucoDetector(dictionary, params)

        def detect_markers(image):
            corners, ids, rejected = det.detectMarkers(image)
            return corners, ids, rejected

        return detect_markers

    if hasattr(cv2.aruco, "DetectorParameters_create"):
        params = cv2.aruco.DetectorParameters_create()
    else:
        params = cv2.aruco.DetectorParameters()

    def detect_markers(image):
        corners, ids, rejected = cv2.aruco.detectMarkers(image, dictionary, parameters=params)
        return corners, ids, rejected

    return detect_markers


def detect_charuco_pose(frame, corners, ids, board, K, D):
    # Returns (ok, rvec, tvec). Supports both newer and legacy ChArUco APIs.
    if ids is None or len(ids) == 0:
        return False, None, None

    # Newer API path: CharucoDetector.detectBoard
    if hasattr(cv2.aruco, "CharucoDetector"):
        try:
            charuco_detector = cv2.aruco.CharucoDetector(board)
            charuco_corners, charuco_ids, _, _ = charuco_detector.detectBoard(frame, corners, ids)
            if charuco_ids is None or len(charuco_ids) < 4:
                return False, None, None

            ok, rvec, tvec = cv2.aruco.estimatePoseCharucoBoard(
                charuco_corners,
                charuco_ids,
                board,
                K,
                D,
                None,
                None,
            )
            return bool(ok), rvec, tvec
        except Exception:
            # Fall through to legacy API if this code path fails on a specific build.
            pass

    # Legacy API path: interpolateCornersCharuco
    if hasattr(cv2.aruco, "interpolateCornersCharuco"):
        num, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
            corners,
            ids,
            frame,
            board,
            K,
            D,
        )
        if charuco_ids is None or len(charuco_ids) < 4:
            return False, None, None

        ok, rvec, tvec = cv2.aruco.estimatePoseCharucoBoard(
            charuco_corners,
            charuco_ids,
            board,
            K,
            D,
            None,
            None,
        )
        return bool(ok), rvec, tvec

    return False, None, None


def main() -> None:
    parser = argparse.ArgumentParser(description="DGX pose server (TCP + OpenCV ChArUco)")
    parser.add_argument("--host", default="0.0.0.0", help="Server bind host")
    parser.add_argument("--port", type=int, default=5000, help="Server bind port")
    parser.add_argument("--calib", required=True, help="Path to camera calibration YAML")
    parser.add_argument("--squares-x", type=int, default=5)
    parser.add_argument("--squares-y", type=int, default=7)
    parser.add_argument("--square-len", type=float, default=0.0136, help="Square length in meters")
    parser.add_argument("--marker-len", type=float, default=0.0070, help="Marker length in meters")
    parser.add_argument("--dict", default="4x4_50", choices=["4x4_50", "5x5_100"])
    args = parser.parse_args()

    K, D = load_calibration(args.calib)

    if args.dict == "5x5_100":
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    else:
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

    board = cv2.aruco.CharucoBoard(
        (args.squares_x, args.squares_y),
        args.square_len,
        args.marker_len,
        dictionary,
    )

    detect_markers = create_aruco_detector(dictionary)

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((args.host, args.port))
    server.listen(1)

    print(f"[DGX Server] Listening on {args.host}:{args.port}")
    print("[DGX Server] Waiting for client...")

    conn, addr = server.accept()
    print(f"[DGX Server] Client connected: {addr[0]}:{addr[1]}")

    try:
        while True:
            jpeg_bytes = recv_packet(conn)
            npbuf = np.frombuffer(jpeg_bytes, dtype=np.uint8)
            frame = cv2.imdecode(npbuf, cv2.IMREAD_COLOR)

            if frame is None:
                # Invalid frame, respond with invalid pose.
                send_packet(conn, b"0,0,0,0,0,0,0")
                continue

            corners, ids, _ = detect_markers(frame)

            valid = 0
            x = y = z = roll = pitch = yaw = 0.0

            ok, rvec, tvec = detect_charuco_pose(frame, corners, ids, board, K, D)
            if ok:
                valid = 1
                x, y, z = float(tvec[0][0]), float(tvec[1][0]), float(tvec[2][0])
                R, _ = cv2.Rodrigues(rvec)
                roll, pitch, yaw = rotation_matrix_to_euler_degrees(R)

            # CSV payload: valid,x,y,z,roll,pitch,yaw
            result = f"{valid},{x:.6f},{y:.6f},{z:.6f},{roll:.6f},{pitch:.6f},{yaw:.6f}"
            send_packet(conn, result.encode("utf-8"))

    except (ConnectionError, BrokenPipeError):
        print("[DGX Server] Client disconnected")
    finally:
        conn.close()
        server.close()


if __name__ == "__main__":
    main()
