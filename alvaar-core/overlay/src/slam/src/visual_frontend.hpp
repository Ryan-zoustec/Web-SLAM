#pragma once

#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include "state.hpp"
#include "map_manager.hpp"
#include "mapper.hpp"
#include "feature_tracker.hpp"

class MotionModel
{

public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    void applyMotionModel(Sophus::SE3d &Twc, double time)
    {
        if (prevTime_ > 0)
        {
            // Provided Twc and prevTwc should be equal here as prevTwc is updated right after pose computation
            if (!(Twc * prevTwc_.inverse()).log().isZero(1.e-5))
            {
                // Might happen in case of LC! So update prevPose to stay consistent
                prevTwc_ = Twc;
            }

            double dt = (time - prevTime_);
            Twc = Twc * Sophus::SE3d::exp(logRelT_ * dt);
        }
    }

    void updateMotionModel(const Sophus::SE3d &Twc, double time)
    {
        if (prevTime_ < 0.)
        {
            prevTime_ = time;
            prevTwc_ = Twc;
        }
        else
        {
            double dt = time - prevTime_;

            prevTime_ = time;

            if (dt < 0.)
            {
                std::cerr << "\nGot image older than previous image! LEAVING!\n";
                exit(-1);
            }

            Sophus::SE3d Tprevcur = prevTwc_.inverse() * Twc;
            logRelT_ = Tprevcur.log() / dt;
            prevTwc_ = Twc;
        }
    }

    void reset()
    {
        prevTime_ = -1.;
        logRelT_ = Eigen::Matrix<double, 6, 1>::Zero();
    }

    double prevTime_ = -1.;

    Sophus::SE3d prevTwc_;
    Eigen::Matrix<double, 6, 1> logRelT_ = Eigen::Matrix<double, 6, 1>::Zero();
};

class VisualFrontend
{

public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    VisualFrontend()
    {}

    VisualFrontend(std::shared_ptr<State> state, std::shared_ptr<Frame> frame, std::shared_ptr<MapManager> mapManager, std::shared_ptr<Mapper> mapper, std::shared_ptr<FeatureTracker> featureTracker);

    void track(cv::Mat &image, double timestamp);

    void reset();

    // [Web-SLAM] External (GPU) optical flow, frame processing split in two calls:
    //   trackExternalBegin(): preprocessing + prediction; returns the number of points to track
    //                         (requests in extPrev_/extPrior_), or -1 when the frame is already done
    //   trackExternalEnd():   applies tracked positions [x, y, ok]*n and finishes the frame
    //   finishFrame():        keyframe creation / mapping (same as the end of track())
    int trackExternalBegin(cv::Mat &image, double timestamp);

    bool trackExternalEnd(const float *results, int count);

    void finishFrame(cv::Mat &image, bool isKeyFrameRequired);

    bool extHeadKeyframe_ = false;
    std::vector<cv::Point2f> extPrev_;
    std::vector<cv::Point2f> extPrior_;
    std::vector<bool> extIs3d_;

    // [Web-SLAM] Phone sensor data for the next frame (set by System before track()).
    // gyroDelta: camera rotation from the previous frame to this frame, expressed in the previous
    //            camera frame (OpenCV camera axes: x right, y down, z forward).
    // upCam:     gravity "up" direction in the current camera frame (sign may be unreliable on iOS).
    void setSensorData(bool gyroValid, const Eigen::Quaterniond &gyroDelta, bool upValid, const Eigen::Vector3d &upCam);

    bool hasUpWorld() const { return upWorldCount_ > 0; }

    // [Web-SLAM] the whole map was scaled by s (metric scale correction): scale the cached poses too
    void rescale(double s)
    {
        auto scaled = [s](const Sophus::SE3d &T) { return Sophus::SE3d(T.so3(), T.translation() * s); };
        lastGoodTwc_ = scaled(lastGoodTwc_);
        coastTwc_ = scaled(coastTwc_);
        gyroPredTwc_ = scaled(gyroPredTwc_);
        pureRotT_ *= s;
        motionModel_.reset(); // velocity was in the old scale
    }

    // [Web-SLAM] map was initialized from external depth: start tracking from a clean state
    void depthInitialized()
    {
        motionModel_.reset();
        poseFailedCounter_ = 0;
        p3pReq_ = true; // first pose from P3P on the new 3D points
    }

    // [Web-SLAM] testing: enter the lost / relocalizing state as if tracking had failed
    void forceLost()
    {
        if (state_->slamReadyForInit_)
        {
            lost_ = true;
            state_->slamLost_ = true;
            lostFrames_ = 0;
            resetFrame();
        }
    }

    Eigen::Vector3d upWorld() const { return upWorld_.normalized(); }

private:
    bool process(cv::Mat &image, double timestamp);

    int processHead(cv::Mat &image, double timestamp);

    bool processTail(double timestamp);

    void preprocessImage(cv::Mat &image);

    void kltTrackingFromMotionPrior();

    bool computePose();

    // [Web-SLAM] Relocalization against the existing map (ORB descriptors + P3P RANSAC + Ceres PnP)
    bool relocalize();

    // compute parallax (in px.) between current frame and the provided keyframe
    float computeParallax(const int keyframeId, bool doUnRotate, bool doMedian);

    bool checkReadyForInit();

    bool checkNewKeyframeRequired();

    void resetFrame();

    std::shared_ptr<State> state_;
    std::shared_ptr<Frame> currFrame_;
    std::shared_ptr<MapManager> mapManager_;
    std::shared_ptr<Mapper> mapper_;
    std::shared_ptr<FeatureTracker> featureTracker_;

    cv::Ptr<cv::CLAHE> clahe_;
    cv::Mat currImage_;
    cv::Mat prevImage_;
    std::vector<cv::Mat> currPyramid_;
    std::vector<cv::Mat> prevPyramid_;
    std::vector<cv::Mat> keyframePyramid_;

    MotionModel motionModel_;

    bool p3pReq_ = false;
    int poseFailedCounter_ = 0;

    // [Web-SLAM] sensor fusion state
    bool gyroValid_ = false;
    Eigen::Quaterniond gyroDelta_ = Eigen::Quaterniond::Identity();
    bool hasGyroPrediction_ = false;
    Sophus::SE3d gyroPredTwc_;
    Sophus::SE3d lastGoodTwc_;
    Sophus::SE3d coastTwc_;

    // [Web-SLAM] pure rotation (turning in place): no parallax, so no new keyframes / triangulation,
    // translation locked to where the turn started, rotation from tracking or the gyro
    bool pureRotation_ = false;
    int pureRotCount_ = 0;
    Eigen::Vector3d pureRotT_ = Eigen::Vector3d::Zero();
    void updatePureRotation(bool success);

    bool upValid_ = false;
    Eigen::Vector3d upCam_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d upWorld_ = Eigen::Vector3d::Zero();
    int upWorldCount_ = 0;

    // [Web-SLAM] external KLT state
    bool externalKlt_ = false;
    double extTimestamp_ = 0.0;
    std::vector<int> extIds_;

    // [Web-SLAM] relocalization state
    bool lost_ = false;
    int lostFrames_ = 0;
    int relocSkip_ = 0;
    std::shared_ptr<FeatureExtractor> relocExtractor_;
};
