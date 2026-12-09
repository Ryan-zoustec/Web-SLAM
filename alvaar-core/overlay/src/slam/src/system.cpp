#include "system.hpp"
#include "multi_view_geometry.hpp"
#include <memory>
#include <iostream>
#include <random>
#include <cmath>
#include <Eigen/Eigenvalues>
#include <algorithm>

System::System()
{
}

System::~System()
{
}

void System::configure(int imageWidth, int imageHeight, double fx, double fy, double cx, double cy, double k1, double k2, double p1, double p2)
{
    state_ = std::make_shared<State>(imageWidth, imageHeight, 40);
    state_->debug_ = false;
    state_->claheEnabled_ = false;
    state_->mapKeyframeFilteringRatio_ = 0.95;
    state_->p3pEnabled_ = true;

    std::cout << "- [System]: Configure";
    std::cout << ": width: " << state_->imgWidth_;
    std::cout << ", height: " << state_->imgHeight_;
    std::cout << ", Frame Max Cell Size: " << state_->frameMaxCellSize_;
    std::cout << ", CLAHE Enabled: " << state_->claheEnabled_;
    std::cout << ", Map Keyframe Filtering Ratio: " << state_->mapKeyframeFilteringRatio_;
    std::cout << ", P3P Enabled: " << state_->p3pEnabled_ << std::endl;

    cameraCalibration_ = std::make_shared<CameraCalibration>(fx, fy, cx, cy, k1, k2, p1, p2, imageWidth, imageHeight, 20);

    currFrame_ = std::make_shared<Frame>(cameraCalibration_, state_->frameMaxCellSize_);

    featureExtractor_ = std::make_shared<FeatureExtractor>(state_->extractorMaxQuality_);
    featureTracker_ = std::make_shared<FeatureTracker>(state_->trackerMaxIterations_, state_->trackerMaxPxPrecision_);

    mapManager_ = std::make_shared<MapManager>(state_, currFrame_, featureExtractor_);
    mapper_ = std::make_shared<Mapper>(state_, mapManager_, currFrame_);

    visualFrontend_ = std::make_unique<VisualFrontend>(state_, currFrame_, mapManager_, mapper_, featureTracker_);
}

void System::reset()
{
    if (state_->debug_)
    {
        std::cout << "- [System]: Reset" << std::endl;
    }

    currFrame_->reset();
    visualFrontend_->reset();
    mapManager_->reset();
    state_->reset();

    prevTranslation_.setZero();
}

int System::findCameraPoseWithIMU(int imageRGBADataPtr, int imuDataPtr, int posePtr)
{
    auto *imageData = reinterpret_cast<uint8_t *>(imageRGBADataPtr);
    auto *imuData = reinterpret_cast<double *>(imuDataPtr);
    auto *poseData = reinterpret_cast<float *>(posePtr);

    cv::Mat image = cv::Mat(state_->imgHeight_, state_->imgWidth_, CV_8UC4, imageData);
    cv::cvtColor(image, image, cv::COLOR_RGBA2GRAY);

    //quaternion format: wxyz. -x to mirror slam format
    Eigen::Quaterniond orientation(imuData[0], -imuData[1], imuData[2], imuData[3]);
    Eigen::Matrix3d qwc = orientation.toRotationMatrix().inverse();
    Eigen::Vector3d twc(0.0, 0.0, 0.0);
    Sophus::SE3d Twc(qwc, twc);

    int motionSampleSize = 7;
    int motionSampleNum = (int) imuData[4] * motionSampleSize;

    for (int i = 5; i < motionSampleNum; i += motionSampleSize)
    {
        // { timestamp, gx, gy, gz, ax, ay, az }
        auto timestamp = (uint64_t) imuData[i];
        Eigen::Vector3d gyr(imuData[i + 1], imuData[i + 2], imuData[i + 3]);
        Eigen::Vector3d acc(imuData[i + 4], imuData[i + 5], imuData[i + 6]);
    }

    uint64_t timestamp = (uint64_t) frameTime();

    int status = processCameraPose(image, timestamp);

    if (status == 1)
    {
        Eigen::Vector3d transition = currFrame_->getTwc().translation();

        currTranslation_ = currTranslation_ + transition - prevTranslation_;
        prevTranslation_ = transition;
    }
    else
    {
        prevTranslation_.setZero();
    }

    Twc.translation() = currTranslation_;

    Utils::toPoseArray(Twc, poseData);

    return 1;
}

double System::frameTime() const
{
    if (frameTimeMs_ >= 0.0) return frameTimeMs_;
    return (double) std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

void System::setFrameTime(double ms)
{
    frameTimeMs_ = ms;
}

void System::setDeterministic(bool on)
{
    deterministic_ = on;
    MultiViewGeometry::deterministic = on;
    planeRng_.seed(12345);
    cv::theRNG().state = 0xffffffff;
}

int System::findCameraPose(int imageRGBADataPtr, int posePtr)
{
    auto *imageData = reinterpret_cast<uint8_t *>(imageRGBADataPtr);
    auto *poseData = reinterpret_cast<float *>(posePtr);

    cv::Mat image = cv::Mat(state_->imgHeight_, state_->imgWidth_, CV_8UC4, imageData);
    cv::cvtColor(image, image, cv::COLOR_RGBA2GRAY);

    uint64_t timestamp = (uint64_t) frameTime();

    int status = processCameraPose(image, timestamp);

    Utils::toPoseArray(currFrame_->getTwc(), poseData);

    return status;
}

int System::findCameraPoseWithSensors(int imageRGBADataPtr, int sensorDataPtr, int posePtr)
{
    // [Web-SLAM] sensor layout (double[8]):
    //   [0] flags (bit0: gyro valid, bit1: up valid)
    //   [1..4] gyro delta quaternion w, x, y, z (previous -> current camera, OpenCV camera axes)
    //   [5..7] gravity "up" in the current camera frame (OpenCV camera axes)
    auto *s = reinterpret_cast<double *>(sensorDataPtr);
    const int flags = (int) s[0];
    const Eigen::Quaterniond q(s[1], s[2], s[3], s[4]);
    const Eigen::Vector3d up(s[5], s[6], s[7]);

    visualFrontend_->setSensorData((flags & 1) != 0, q, (flags & 2) != 0, up);

    return findCameraPose(imageRGBADataPtr, posePtr);
}

void System::forceLost()
{
    visualFrontend_->forceLost();
}

int System::getFrameKeypoints(int pointsPtr, int maxCount)
{
    auto *out = reinterpret_cast<float *>(pointsPtr);
    int n = 0;

    for (const auto &it: currFrame_->mapKeypoints_)
    {
        if (n >= maxCount)
        {
            break;
        }

        out[n * 3 + 0] = (float) it.first;
        out[n * 3 + 1] = it.second.px_.x;
        out[n * 3 + 2] = it.second.px_.y;
        n++;
    }

    return n;
}

int System::initFromDepth(int dataPtr, int count)
{
    if (state_->slamReadyForInit_ || state_->slamResetRequested_)
    {
        return 0;
    }

    auto *d = reinterpret_cast<float *>(dataPtr);
    const auto &cal = currFrame_->cameraCalibration_;

    std::vector<std::pair<int, Eigen::Vector3d> > pts;
    pts.reserve(count);

    for (int i = 0; i < count; i++)
    {
        const int id = (int) d[i * 4 + 0];
        const float depth = d[i * 4 + 3];

        if (!(depth > 0.05f && depth < 20.0f))
        {
            continue;
        }

        // Only map points still observed by the current frame
        if (!currFrame_->isObservingKeypoint(id))
        {
            continue;
        }

        auto mp = mapManager_->getMapPoint(id);

        if (mp == nullptr)
        {
            continue;
        }

        const cv::Point2f unpx = cal->undistortImagePoint(cv::Point2f(d[i * 4 + 1], d[i * 4 + 2]));
        const Eigen::Vector3d ray((unpx.x - cal->cx_) / cal->fx_, (unpx.y - cal->cy_) / cal->fy_, 1.0);
        pts.emplace_back(id, ray * (double) depth); // camera frame = world frame (identity pose)
    }

    if (pts.size() < 40)
    {
        return 0;
    }

    for (const auto &p: pts)
    {
        mapManager_->updateMapPoint(p.first, p.second);
    }

    currFrame_->setTwc(Sophus::SE3d());
    state_->slamReadyForInit_ = true;
    visualFrontend_->depthInitialized();

    std::cout << "- [System]: Initialized from depth with " << pts.size() << " points" << std::endl;

    return (int) pts.size();
}

int System::rescaleMap(double s)
{
    if (!(s > 0.2 && s < 5.0) || !state_->slamReadyForInit_)
    {
        return 0;
    }

    for (auto &it: mapManager_->mapMapPoints_)
    {
        auto &mp = it.second;

        if (mp == nullptr)
        {
            continue;
        }

        if (mp->is3d_)
        {
            mp->point3d_ *= s;
        }

        // inverse depth anchored on a keyframe (used by bundle adjustment)
        if (mp->invDepth_ > 0.)
        {
            mp->invDepth_ /= s;
        }
    }

    auto scaled = [s](const Sophus::SE3d &T) { return Sophus::SE3d(T.so3(), T.translation() * s); };

    for (auto &it: mapManager_->mapKeyframes_)
    {
        if (it.second != nullptr)
        {
            it.second->setTwc(scaled(it.second->getTwc()));
        }
    }

    currFrame_->setTwc(scaled(currFrame_->getTwc()));
    visualFrontend_->rescale(s);

    return 1;
}

int System::statusAfterFrame()
{
    if (state_->slamResetRequested_)
    {
        reset();
        return 2;
    }

    if (!state_->slamReadyForInit_)
    {
        return 3;
    }

    if (state_->slamLost_)
    {
        return 4;
    }

    return 1;
}

int System::beginFrameExternal(int imageRGBADataPtr, int sensorDataPtr, int requestPtr, int maxRequests, int posePtr)
{
    auto *imageData = reinterpret_cast<uint8_t *>(imageRGBADataPtr);
    auto *s = reinterpret_cast<double *>(sensorDataPtr);
    auto *req = reinterpret_cast<float *>(requestPtr);
    auto *poseData = reinterpret_cast<float *>(posePtr);

    const int flags = (int) s[0];
    visualFrontend_->setSensorData((flags & 1) != 0, Eigen::Quaterniond(s[1], s[2], s[3], s[4]), (flags & 2) != 0, Eigen::Vector3d(s[5], s[6], s[7]));

    // New gray buffer every frame (the frontend keeps the previous one as prevImage_)
    cv::Mat rgba(state_->imgHeight_, state_->imgWidth_, CV_8UC4, imageData);
    cv::Mat gray;
    cv::cvtColor(rgba, gray, cv::COLOR_RGBA2GRAY);
    extImage_ = gray;

    const double timestamp = frameTime();

    currFrame_->id_++;
    currFrame_->timestamp_ = timestamp;

    const int n = visualFrontend_->trackExternalBegin(extImage_, timestamp);

    if (n < 0)
    {
        visualFrontend_->finishFrame(extImage_, visualFrontend_->extHeadKeyframe_);
        const int status = statusAfterFrame();
        Utils::toPoseArray(currFrame_->getTwc(), poseData);
        return -status;
    }

    const int m = std::min(n, maxRequests);

    for (int i = 0; i < m; i++)
    {
        req[i * 5 + 0] = visualFrontend_->extPrev_[i].x;
        req[i * 5 + 1] = visualFrontend_->extPrev_[i].y;
        req[i * 5 + 2] = visualFrontend_->extPrior_[i].x;
        req[i * 5 + 3] = visualFrontend_->extPrior_[i].y;
        req[i * 5 + 4] = visualFrontend_->extIs3d_[i] ? 1.0f : 0.0f;
    }

    return m;
}

int System::endFrameExternal(int resultPtr, int count, int posePtr)
{
    auto *res = reinterpret_cast<float *>(resultPtr);
    auto *poseData = reinterpret_cast<float *>(posePtr);

    const bool keyframe = visualFrontend_->trackExternalEnd(res, count);
    visualFrontend_->finishFrame(extImage_, keyframe);

    const int status = statusAfterFrame();
    Utils::toPoseArray(currFrame_->getTwc(), poseData);
    return status;
}

int System::findPlane(int locationPtr, int numIterations)
{
    cv::Mat mat = processPlane(mapManager_->getCurrentFrameMapPoints(), currFrame_->getTwc(), numIterations);

    if (mat.empty())
    {
        return 0;
    }

    auto *poseData = reinterpret_cast<float *>(locationPtr);

    Utils::toPoseArray(mat, poseData);

    return 1;
}

int System::getFramePoints(int pointsPtr)
{
    auto *data = reinterpret_cast<int *>(pointsPtr);

    int numPoints = currFrame_->getKeypoints2d().size();
    int n = std::min(numPoints * 2, 4096);

    for (int i = 0, j = 0; i < n; ++i)
    {
        cv::Point2f p = currFrame_->getKeypoints2d()[i].unpx_;
        data[j++] = (int) p.x;
        data[j++] = (int) p.y;
    }

    return numPoints;
}

int System::processCameraPose(cv::Mat &image, double timestamp)
{
    currFrame_->id_++;
    currFrame_->timestamp_ = timestamp;

    visualFrontend_->track(image, timestamp);

    if (state_->slamResetRequested_)
    {
        reset();
        return 2;
    }

    if (!state_->slamReadyForInit_)
    {
        return 3;
    }

    // [Web-SLAM] lost but map kept: relocalizing (pose is not valid)
    if (state_->slamLost_)
    {
        return 4;
    }

    return 1;
}

cv::Mat System::processPlane(std::vector<Eigen::Vector3d> mapPoints, Sophus::SE3d Twc, int numIterations)
{
    // [Web-SLAM] Rewritten plane detection.
    //  - Original "horizontal" test used the un-normalized SVD normal (always passed for planes far
    //    from the origin) and only accepted planes facing the initial camera direction.
    //    Now: with gravity from the phone, accept planes within 12 deg of horizontal; otherwise any plane.
    //  - Original point-to-plane distance divided by |(a,b,c,d)| instead of |(a,b,c)|.
    //  - Original camera center used -R^T t, but Twc's translation already is the camera center.
    //  - Output rotation: column 0 = plane normal (pointing to the camera side), columns 1/2 = in-plane axes.
    const long numMapPoints = mapPoints.size();

    // [Web-SLAM] 20 points are enough with the gravity / PCA checks (original required 32)
    if (numMapPoints < 20)
    {
        return cv::Mat();
    }

    const bool hasUp = visualFrontend_->hasUpWorld();
    const Eigen::Vector3d upW = hasUp ? visualFrontend_->upWorld() : Eigen::Vector3d::Zero();
    const double cosMaxTilt = std::cos(12.0 * 3.14159265358979323846 / 180.0);

    std::mt19937 rng{deterministic_ ? planeRng_() : std::random_device{}()};
    std::uniform_int_distribution<long> pick(0, numMapPoints - 1);

    const long k = std::min<long>(numMapPoints - 1, std::max<long>((long) (0.2 * numMapPoints), 20));
    std::vector<double> dists(numMapPoints, 0.0);

    double bestScore = 1e30;
    Eigen::Vector3d bestN = Eigen::Vector3d::Zero();
    double bestD = 0.0;

    for (int it = 0; it < numIterations; it++)
    {
        const long i0 = pick(rng);
        const long i1 = pick(rng);
        const long i2 = pick(rng);

        if (i0 == i1 || i0 == i2 || i1 == i2)
        {
            continue;
        }

        Eigen::Vector3d n = (mapPoints[i1] - mapPoints[i0]).cross(mapPoints[i2] - mapPoints[i0]);

        if (n.norm() < 1e-12)
        {
            continue;
        }

        n.normalize();

        if (hasUp && std::abs(n.dot(upW)) < cosMaxTilt)
        {
            continue; // not horizontal
        }

        const double d = -n.dot(mapPoints[i0]);

        for (long i = 0; i < numMapPoints; i++)
        {
            dists[i] = std::abs(n.dot(mapPoints[i]) + d);
        }

        std::vector<double> tmp = dists;
        std::nth_element(tmp.begin(), tmp.begin() + k, tmp.end());

        if (tmp[k] < bestScore)
        {
            bestScore = tmp[k];
            bestN = n;
            bestD = d;
        }
    }

    if (bestN.norm() < 0.5)
    {
        return cv::Mat();
    }

    // Inliers of the best hypothesis
    const double threshold = std::max(1.4 * bestScore, 1e-9);
    std::vector<Eigen::Vector3d> inliers;
    inliers.reserve(numMapPoints);

    for (long i = 0; i < numMapPoints; i++)
    {
        if (std::abs(bestN.dot(mapPoints[i]) + bestD) < threshold)
        {
            inliers.push_back(mapPoints[i]);
        }
    }

    if (inliers.size() < 20)
    {
        return cv::Mat();
    }

    // Refine with PCA: normal = eigenvector of the smallest eigenvalue of the covariance
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();

    for (const auto &p: inliers)
    {
        centroid += p;
    }

    centroid /= (double) inliers.size();

    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();

    for (const auto &p: inliers)
    {
        const Eigen::Vector3d q = p - centroid;
        cov += q * q.transpose();
    }

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
    Eigen::Vector3d n = eig.eigenvectors().col(0).normalized();

    if (hasUp && std::abs(n.dot(upW)) < cosMaxTilt)
    {
        n = bestN; // refinement drifted away from horizontal, keep the RANSAC normal
    }

    // Normal points to the camera side (camera center is Twc's translation)
    if (n.dot(Twc.translation() - centroid) < 0)
    {
        n = -n;
    }

    // Orthonormal basis [n, e1, e2]
    Eigen::Vector3d ref = std::abs(n.x()) < 0.9 ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
    Eigen::Vector3d e1 = (ref - ref.dot(n) * n).normalized();
    Eigen::Vector3d e2 = n.cross(e1);

    cv::Mat planePose = cv::Mat::eye(4, 4, CV_32F);

    for (int r = 0; r < 3; r++)
    {
        planePose.at<float>(r, 0) = (float) n(r);
        planePose.at<float>(r, 1) = (float) e1(r);
        planePose.at<float>(r, 2) = (float) e2(r);
        planePose.at<float>(r, 3) = (float) centroid(r);
    }

    return planePose;
}
