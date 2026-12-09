#pragma once

#include <memory>
#include <vector>
#include <queue>
#include <random>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <Eigen/Core>
#include "camera_calibration.hpp"
#include "feature_extractor.hpp"
#include "feature_tracker.hpp"
#include "frame.hpp"
#include "mapper.hpp"
#include "map_manager.hpp"
#include "state.hpp"
#include "utils.hpp"
#include "visual_frontend.hpp"

class System
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    System();

    ~System();

    void configure(int imageWidth, int imageHeight, double fx, double fy, double cx, double cy, double k1, double k2, double p1, double p2);

    void reset();

    int findCameraPoseWithIMU(int imageRGBADataPtr, int imuDataPtr, int posePtr);

    int findCameraPose(int imageRGBADataPtr, int posePtr);

    // [Web-SLAM] same as findCameraPose, with phone gyro / gravity data for this frame
    int findCameraPoseWithSensors(int imageRGBADataPtr, int sensorDataPtr, int posePtr);

    int findPlane(int locationPtr, int numIterations);

    // [Web-SLAM] testing: force the relocalizing state
    void forceLost();

    // Web-SLAM: frame time from the caller (ms, e.g. video frame time) instead of the wall clock when processed.
    // The motion model divides by the time between frames; using processing time adds noise and makes test runs irreproducible.
    void setFrameTime(double ms);

    // Web-SLAM: fixed random seeds (RANSAC, plane sampling) so a test video gives the same result every run
    void setDeterministic(bool on);

    // [Web-SLAM] GPU optical flow (WebGPU in JS): frame processing in two calls.
    // beginFrameExternal: returns n >= 0 points to track, written to requestPtr as float[n*5]
    //   = [prevX, prevY, priorX, priorY, is3d]; or a negative status (-1..-4) when the frame
    //   is already finished (first frame, relocalizing, ...), pose written to posePtr.
    // endFrameExternal: resultPtr = float[n*3] = [x, y, ok]; returns status (1..4), pose to posePtr.
    int beginFrameExternal(int imageRGBADataPtr, int sensorDataPtr, int requestPtr, int maxRequests, int posePtr);

    int endFrameExternal(int resultPtr, int count, int posePtr);

    // [Web-SLAM] Depth-assisted initialization (depth from an AI model, in meters).
    // getFrameKeypoints: current frame keypoints as float[n*3] = [id, x, y]; returns n.
    // initFromDepth: float[n*4] = [id, x, y, depth] measured on a recent frame (pixel position on that
    //   frame); back-projects them with an identity pose, makes them 3D map points and marks the
    //   map as initialized. Returns the number of points used (0 = not initialized).
    int getFrameKeypoints(int pointsPtr, int maxCount);

    int initFromDepth(int dataPtr, int count);

    // [Web-SLAM] Continuous metric scale correction: multiply every map point, keyframe and the
    // current camera position by s (about the world origin). Projections are unchanged, so tracking
    // continues seamlessly; only the unit of the map changes. Returns 1 if applied.
    int rescaleMap(double s);

    int getFramePoints(int pointsPtr);

private:
    double frameTimeMs_ = -1.0;
    bool deterministic_ = false;
    std::mt19937 planeRng_{12345};
    double frameTime() const;

    cv::Mat processPlane(std::vector<Eigen::Vector3d> mapPoints, Sophus::SE3d Twc, int numIterations = 50);

    int processCameraPose(cv::Mat &image, double timestamp);

    int statusAfterFrame();

    cv::Mat extImage_; // gray image of the frame between beginFrameExternal / endFrameExternal

    std::shared_ptr<State> state_;
    std::shared_ptr<Frame> currFrame_;
    std::shared_ptr<CameraCalibration> cameraCalibration_;
    std::shared_ptr<MapManager> mapManager_;
    std::shared_ptr<Mapper> mapper_;
    std::unique_ptr<VisualFrontend> visualFrontend_;
    std::shared_ptr<FeatureExtractor> featureExtractor_;
    std::shared_ptr<FeatureTracker> featureTracker_;

    Eigen::Vector3d currTranslation_;
    Eigen::Vector3d prevTranslation_;
};
