#include "processing/DataProcessor.hpp"

#include <algorithm>
#include <chrono>

#include "aruco/PoseEstimator.hpp"

namespace dgx {

DataProcessor::DataProcessor(const DataProcessorConfig& config) {
    PoseEstimator estimator(config.calibrationPath);
    if (!estimator.hasValidCalibration()) {
        ready = false;
        return;
    }

    cameraMatrix = estimator.getCameraMatrix().clone();
    distCoeffs = estimator.getDistCoeffs().clone();

    cv::Ptr<cv::aruco::Dictionary> dictionary = createDictionary(config.dictionary);
    board = cv::makePtr<cv::aruco::CharucoBoard>(
        cv::Size(config.squaresX, config.squaresY),
        config.squareLength,
        config.markerLength,
        *dictionary);

    ready = true;
}

bool DataProcessor::isReady() const {
    return ready;
}

cv::Ptr<cv::aruco::Dictionary> DataProcessor::createDictionary(const std::string& dictName) {
    if (dictName == "5x5_100" || dictName == "DICT_5X5_100") {
        return cv::makePtr<cv::aruco::Dictionary>(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_100));
    }

    return cv::makePtr<cv::aruco::Dictionary>(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50));
}

cv::Mat DataProcessor::makeCharucoCornersMat(const CharucoPacketView& view) {
    cv::Mat out(static_cast<int>(view.corners.size()), 1, CV_32FC2);
    for (int i = 0; i < out.rows; ++i) {
        out.at<cv::Vec2f>(i, 0) = cv::Vec2f(view.corners[static_cast<size_t>(i)].x, view.corners[static_cast<size_t>(i)].y);
    }
    return out;
}

cv::Mat DataProcessor::makeCharucoIdsMat(const CharucoPacketView& view) {
    cv::Mat out(static_cast<int>(view.ids.size()), 1, CV_32SC1);
    for (int i = 0; i < out.rows; ++i) {
        out.at<int>(i, 0) = view.ids[static_cast<size_t>(i)];
    }
    return out;
}

cv::Mat DataProcessor::localCameraMatrix(const cv::Mat& globalK, const cv::Rect& roi, bool flipX) {
    cv::Mat K = globalK.clone();
    const double localCx = globalK.at<double>(0, 2) - static_cast<double>(roi.x);
    const double localCy = globalK.at<double>(1, 2) - static_cast<double>(roi.y);

    K.at<double>(0, 2) = flipX ? (static_cast<double>(roi.width - 1) - localCx) : localCx;
    K.at<double>(1, 2) = localCy;
    return K;
}

cv::Vec3d DataProcessor::averageRvec(const cv::Vec3d& a, const cv::Vec3d& b) {
    cv::Mat RA;
    cv::Mat RB;
    cv::Rodrigues(a, RA);
    cv::Rodrigues(b, RB);

    cv::Mat avg = 0.5 * (RA + RB);
    cv::SVD svd(avg);
    cv::Mat orth = svd.u * svd.vt;
    if (cv::determinant(orth) < 0.0) {
        cv::Mat U = svd.u.clone();
        U.col(2) *= -1.0;
        orth = U * svd.vt;
    }

    cv::Vec3d out;
    cv::Rodrigues(orth, out);
    return out;
}

void DataProcessor::applyMirrorVirtualCameraTransform(cv::Vec3d& rvec, cv::Vec3d& tvec) {
    const cv::Matx33d S(-1.0, 0.0, 0.0,
                        0.0, 1.0, 0.0,
                        0.0, 0.0, 1.0);

    cv::Mat R;
    cv::Rodrigues(rvec, R);
    cv::Mat Rt = cv::Mat(S) * R * cv::Mat(S);
    cv::Rodrigues(Rt, rvec);
    tvec[0] = -tvec[0];
}

bool DataProcessor::estimatePose(
    const cv::Mat& corners,
    const cv::Mat& ids,
    const cv::Ptr<cv::aruco::CharucoBoard>& boardIn,
    const cv::Mat& cameraMatrixIn,
    const cv::Mat& distCoeffsIn,
    cv::Vec3d& rvec,
    cv::Vec3d& tvec) {
    if (!boardIn || corners.empty() || ids.empty() || ids.total() < 4) {
        return false;
    }

    if (boardIn->checkCharucoCornersCollinear(ids)) {
        return false;
    }

    return cv::aruco::estimatePoseCharucoBoard(corners, ids, boardIn, cameraMatrixIn, distCoeffsIn, rvec, tvec);
}

PoseSampleResponse DataProcessor::process(const PoseSampleRequest& request) const {
    PoseSampleResponse response;
    response.sequence = request.sequence;
    response.timestampUs = request.timestampUs;
    response.serverTimestampUs = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());

    if (!ready || request.frameWidth <= 0 || request.frameHeight <= 0 || request.splitX <= 0 ||
        request.splitX >= request.frameWidth - 1) {
        return response;
    }

    const cv::Rect realRoi(request.splitX, 0, request.frameWidth - request.splitX, request.frameHeight);
    const cv::Rect mirrorRoi(0, 0, request.splitX, request.frameHeight);

    cv::Vec3d realRvec;
    cv::Vec3d realTvec;
    cv::Vec3d mirrorRvec;
    cv::Vec3d mirrorTvec;

    bool realValid = false;
    bool mirrorValid = false;

    if (!request.realView.corners.empty() && request.realView.corners.size() == request.realView.ids.size()) {
        const cv::Mat corners = makeCharucoCornersMat(request.realView);
        const cv::Mat ids = makeCharucoIdsMat(request.realView);
        const cv::Mat Klocal = localCameraMatrix(cameraMatrix, realRoi, false);
        realValid = estimatePose(corners, ids, board, Klocal, distCoeffs, realRvec, realTvec);
    }

    if (!request.mirrorView.corners.empty() && request.mirrorView.corners.size() == request.mirrorView.ids.size()) {
        const cv::Mat corners = makeCharucoCornersMat(request.mirrorView);
        const cv::Mat ids = makeCharucoIdsMat(request.mirrorView);
        const cv::Mat Klocal = localCameraMatrix(cameraMatrix, mirrorRoi, true);
        mirrorValid = estimatePose(corners, ids, board, Klocal, distCoeffs, mirrorRvec, mirrorTvec);
        if (mirrorValid) {
            applyMirrorVirtualCameraTransform(mirrorRvec, mirrorTvec);
        }
    }

    if (realValid && mirrorValid) {
        response.valid = true;
        response.tvec = (realTvec + mirrorTvec) * 0.5;
        const cv::Vec3d fusedRvec = averageRvec(realRvec, mirrorRvec);
        cv::Mat R;
        cv::Rodrigues(fusedRvec, R);
        response.eulerDeg = rotationMatrixToEulerAngles(R) * (180.0 / CV_PI);
        return response;
    }

    if (realValid || mirrorValid) {
        response.valid = true;
        const cv::Vec3d selectedRvec = realValid ? realRvec : mirrorRvec;
        const cv::Vec3d selectedTvec = realValid ? realTvec : mirrorTvec;
        response.tvec = selectedTvec;
        cv::Mat R;
        cv::Rodrigues(selectedRvec, R);
        response.eulerDeg = rotationMatrixToEulerAngles(R) * (180.0 / CV_PI);
    }

    return response;
}

}  // namespace dgx
