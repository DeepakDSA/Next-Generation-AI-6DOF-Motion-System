#include <opencv2/opencv.hpp>
#include "aruco/ArucoDetector.hpp"
#include "aruco/PoseEstimator.hpp"
#include <vector>
#include <fstream>
#include <chrono>
#include <iostream>
#include <filesystem>

namespace fs = std::filesystem;

// Convert rotation matrix → Euler angles
cv::Vec3d rotationMatrixToEulerAngles(cv::Mat &R) {
    double sy = sqrt(R.at<double>(0,0)*R.at<double>(0,0) +
                     R.at<double>(1,0)*R.at<double>(1,0));

    bool singular = sy < 1e-6;

    double x, y, z;

    if (!singular) {
        x = atan2(R.at<double>(2,1), R.at<double>(2,2));
        y = atan2(-R.at<double>(2,0), sy);
        z = atan2(R.at<double>(1,0), R.at<double>(0,0));
    } else {
        x = atan2(-R.at<double>(1,2), R.at<double>(1,1));
        y = atan2(-R.at<double>(2,0), sy);
        z = 0;
    }

    return cv::Vec3d(x, y, z);
}

int main(int argc, char** argv) {

    // Output path
    fs::path outputPath = "pose.csv";

    if (argc > 0) {
        std::error_code pathEc;
        fs::path execPath = fs::weakly_canonical(fs::absolute(argv[0]), pathEc);
        if (pathEc) execPath = fs::absolute(argv[0]);

        fs::path execDir = execPath.parent_path();
        bool looksLikeBuildDir =
            (execDir.filename() == "build") || fs::exists(execDir / "CMakeCache.txt");

        fs::path projectRoot = looksLikeBuildDir ? execDir.parent_path() : execDir;
        fs::path dataOutputDir = projectRoot / "data" / "output";

        std::error_code ec;
        fs::create_directories(dataOutputDir, ec);
        if (!ec) outputPath = dataOutputDir / "pose.csv";
    }

    std::ofstream file(outputPath);
    if (!file.is_open()) {
        std::cout << "Failed to create pose output file\n";
        return -1;
    }

    std::cout << "Writing to: " << outputPath << std::endl;

    file << "time,x,y,z,roll,pitch,yaw,"
         << "vx,vy,vz,ax,ay,az,wx,wy,wz,freq\n";

    cv::VideoCapture cap(0);
    if (!cap.isOpened()) {
        std::cout << "Camera not opened\n";
        return -1;
    }

    ArucoDetector detector;
    PoseEstimator estimator;

    float markerLength = 0.05;

    cv::namedWindow("6DOF Tracking");

    // Motion variables
    cv::Vec3d prev_pos(0,0,0), prev_vel(0,0,0), prev_rpy(0,0,0);
    double prev_time = 0;
    bool first_frame = true;

    // FFT buffer
    std::vector<double> z_buffer;
    int windowSize = 128;

    while (true) {

        cv::Mat frame;
        cap >> frame;
        if (frame.empty()) break;

        std::vector<std::vector<cv::Point2f>> corners;
        std::vector<int> ids;

        detector.detect(frame, corners, ids);
        detector.draw(frame, corners, ids);

        std::vector<cv::Vec3d> rvecs, tvecs;
        estimator.estimate(corners, markerLength, rvecs, tvecs);
        estimator.drawAxes(frame, rvecs, tvecs);

        if (!rvecs.empty() && !tvecs.empty()) {

            double x = tvecs[0][0];
            double y = tvecs[0][1];
            double z = tvecs[0][2];

            // Orientation
            cv::Mat R;
            cv::Rodrigues(rvecs[0], R);
            cv::Vec3d euler = rotationMatrixToEulerAngles(R);

            double roll  = euler[0] * 180.0 / CV_PI;
            double pitch = euler[1] * 180.0 / CV_PI;
            double yaw   = euler[2] * 180.0 / CV_PI;

            cv::Vec3d current_pos(x, y, z);
            cv::Vec3d current_rpy(roll, pitch, yaw);

            auto now = std::chrono::system_clock::now();
            double current_time = std::chrono::duration<double>(now.time_since_epoch()).count();

            if (first_frame) {
                prev_pos = current_pos;
                prev_rpy = current_rpy;
                prev_time = current_time;
                first_frame = false;
                continue;
            }

            double dt = current_time - prev_time;
            if (dt <= 0) dt = 1e-6;

            // Velocity
            cv::Vec3d velocity = (current_pos - prev_pos) / dt;
            velocity = 0.8 * prev_vel + 0.2 * velocity;

            // Acceleration
            cv::Vec3d acceleration = (velocity - prev_vel) / dt;

            // Angular velocity
            cv::Vec3d angular_velocity = (current_rpy - prev_rpy) / dt;

            // ===== FFT =====
            double freq = 0.0;

            z_buffer.push_back(z);

            if (z_buffer.size() > windowSize)
                z_buffer.erase(z_buffer.begin());

            if (z_buffer.size() == windowSize) {

                cv::Mat signal(z_buffer);
                signal.convertTo(signal, CV_32F);

                cv::Mat complexI;
                cv::dft(signal, complexI, cv::DFT_COMPLEX_OUTPUT);

                double maxVal = 0;
                int peakIndex = 0;

                for (int i = 1; i < complexI.rows / 2; i++) {
                    float real = complexI.at<cv::Vec2f>(i)[0];
                    float imag = complexI.at<cv::Vec2f>(i)[1];
                    float mag = sqrt(real*real + imag*imag);

                    if (mag > maxVal) {
                        maxVal = mag;
                        peakIndex = i;
                    }
                }

                freq = peakIndex / (dt * windowSize);
                std::cout << "Frequency: " << freq << " Hz\n";
            }

            // DISPLAY
            cv::putText(frame, "X:" + std::to_string(x).substr(0,5) +
                               " Y:" + std::to_string(y).substr(0,5) +
                               " Z:" + std::to_string(z).substr(0,5),
                        cv::Point(20,50), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                        cv::Scalar(0,255,255),2);

            cv::putText(frame, "R:" + std::to_string(roll).substr(0,5) +
                               " P:" + std::to_string(pitch).substr(0,5) +
                               " Y:" + std::to_string(yaw).substr(0,5),
                        cv::Point(20,80), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                        cv::Scalar(255,0,0),2);

            cv::putText(frame, "V:" + std::to_string(velocity[0]).substr(0,5) + "," +
                               std::to_string(velocity[1]).substr(0,5) + "," +
                               std::to_string(velocity[2]).substr(0,5),
                        cv::Point(20,110), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                        cv::Scalar(0,255,0),2);

            cv::putText(frame, "A:" + std::to_string(acceleration[0]).substr(0,5) + "," +
                               std::to_string(acceleration[1]).substr(0,5) + "," +
                               std::to_string(acceleration[2]).substr(0,5),
                        cv::Point(20,140), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                        cv::Scalar(0,165,255),2);

            cv::putText(frame, "Freq: " + std::to_string(freq).substr(0,5) + " Hz",
                        cv::Point(20,170), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                        cv::Scalar(255,255,0),2);

            // SAVE
            file << current_time << ","
                 << x << "," << y << "," << z << ","
                 << roll << "," << pitch << "," << yaw << ","
                 << velocity[0] << "," << velocity[1] << "," << velocity[2] << ","
                 << acceleration[0] << "," << acceleration[1] << "," << acceleration[2] << ","
                 << angular_velocity[0] << "," << angular_velocity[1] << "," << angular_velocity[2] << ","
                 << freq << "\n";

            file.flush();

            // UPDATE
            prev_pos = current_pos;
            prev_vel = velocity;
            prev_rpy = current_rpy;
            prev_time = current_time;
        }

        cv::imshow("6DOF Tracking", frame);
        if (cv::waitKey(1) == 27) break;
    }

    file.close();
    return 0;
}