#include "visual_frontend.hpp"
#include "multi_view_geometry.hpp"
#include <opencv2/video/tracking.hpp>
#include <opencv2/features2d.hpp>

VisualFrontend::VisualFrontend(std::shared_ptr<State> state,
                               std::shared_ptr<Frame> frame,
                               std::shared_ptr<MapManager> mapManager,
                               std::shared_ptr<Mapper> mapper,
                               std::shared_ptr<FeatureTracker> featureTracker) :
        state_(state),
        currFrame_(frame),
        mapManager_(mapManager),
        mapper_(mapper),
        featureTracker_(featureTracker)
{
    cv::Size gridSize(state_->imgWidth_ / state_->claheTileSize_, state_->imgHeight_ / state_->claheTileSize_);

    clahe_ = cv::createCLAHE(state_->claheContrastLimit_, gridSize);

    relocExtractor_ = std::make_shared<FeatureExtractor>(state_->extractorMaxQuality_);
}

void VisualFrontend::track(cv::Mat &image, double timestamp)
{
    externalKlt_ = false;
    finishFrame(image, process(image, timestamp));
}

bool VisualFrontend::process(cv::Mat &image, double timestamp)
{
    const int head = processHead(image, timestamp);

    if (head != 2)
    {
        return head == 1;
    }

    kltTrackingFromMotionPrior();

    return processTail(timestamp);
}

void VisualFrontend::finishFrame(cv::Mat &image, bool isKeyFrameRequired)
{
    if (isKeyFrameRequired)
    {
        mapManager_->createKeyframe(currImage_, image);

        if (!state_->slamResetRequested_ && state_->slamReadyForInit_)
        {
            Keyframe kf(currFrame_->keyframeId_, image);
            mapper_->processNewKeyframe(kf);
        }
    }
}

int VisualFrontend::trackExternalBegin(cv::Mat &image, double timestamp)
{
    externalKlt_ = true;
    extTimestamp_ = timestamp;
    extIds_.clear();
    extPrev_.clear();
    extPrior_.clear();
    extIs3d_.clear();

    const int head = processHead(image, timestamp);

    if (head != 2)
    {
        extHeadKeyframe_ = (head == 1);
        return -1;
    }

    // Same requests as kltTrackingFromMotionPrior(): 3D keypoints start at their projection
    // under the predicted (gyro-aided) pose, the others at their previous position.
    for (const auto &it: currFrame_->mapKeypoints_)
    {
        const auto &keypoint = it.second;
        cv::Point2f prior = keypoint.px_;
        bool is3d = false;

        if (state_->kltUsePrior_ && keypoint.is3d_)
        {
            cv::Point2f projpx = currFrame_->projWorldToImageDist(mapManager_->mapMapPoints_.at(keypoint.keypointId_)->getPoint());

            if (currFrame_->isInImage(projpx))
            {
                prior = projpx;
                is3d = true;
            }
        }

        extIds_.push_back(keypoint.keypointId_);
        extPrev_.push_back(keypoint.px_);
        extPrior_.push_back(prior);
        extIs3d_.push_back(is3d);
    }

    return (int) extIds_.size();
}

bool VisualFrontend::trackExternalEnd(const float *results, int count)
{
    // results: [x, y, ok] per requested point
    size_t num3d = 0;
    size_t good3d = 0;
    const size_t n = std::min((size_t) count, extIds_.size());

    for (size_t i = 0; i < n; i++)
    {
        const bool ok = results[i * 3 + 2] > 0.5f;

        if (extIs3d_[i])
        {
            num3d++;
            good3d += ok ? 1 : 0;
        }

        if (ok)
        {
            currFrame_->updateKeypoint(extIds_[i], cv::Point2f(results[i * 3], results[i * 3 + 1]));
        }
        else
        {
            mapManager_->removeObsFromCurrFrameById(extIds_[i]);
        }
    }

    for (size_t i = n; i < extIds_.size(); i++)
    {
        mapManager_->removeObsFromCurrFrameById(extIds_[i]);
    }

    if (num3d > 0 && good3d < 0.33 * num3d)
    {
        // Motion prior might be quite wrong: use P3P next (as in kltTrackingFromMotionPrior)
        p3pReq_ = true;
    }

    return processTail(extTimestamp_);
}

// [Web-SLAM] process() split in two around the KLT step, so the optical flow can run elsewhere
// (WebGPU). Head: 1 = done, keyframe required; 0 = done, no keyframe; 2 = continue with KLT.
int VisualFrontend::processHead(cv::Mat &image, double timestamp)
{
    preprocessImage(image);

    // Create keyframe if this is the first frame
    if (currFrame_->id_ == 0)
    {
        return 1;
    }

    // Apply motion model to predict current frame pose
    Sophus::SE3d Twc = currFrame_->getTwc();
    const Sophus::SE3d TwcPrev = Twc;
    motionModel_.applyMotionModel(Twc, timestamp);

    // [Web-SLAM] Gyro-aided prediction: the constant-velocity model breaks on fast or sudden
    // rotations, which is the most common cause of tracking loss on a handheld phone.
    // Use the measured gyro rotation for the rotational part; keep the motion model translation.
    hasGyroPrediction_ = false;
    if (gyroValid_)
    {
        const Sophus::SO3d Rpred = TwcPrev.so3() * Sophus::SO3d(gyroDelta_.normalized());
        Twc = Sophus::SE3d(Rpred, Twc.translation());
        gyroPredTwc_ = Twc;
        hasGyroPrediction_ = true;
    }

    currFrame_->setTwc(Twc);

    // [Web-SLAM] Lost: the map is kept. Try to relocalize against it instead of rebuilding.
    if (lost_)
    {
        lostFrames_++;

        // Relocalization costs more than tracking: try every other frame
        bool relocalized = false;
        if (++relocSkip_ % 2 == 0)
        {
            relocalized = relocalize();
        }

        if (relocalized)
        {
            lost_ = false;
            state_->slamLost_ = false;
            lostFrames_ = 0;
            poseFailedCounter_ = 0;
            lastGoodTwc_ = currFrame_->getTwc();
            motionModel_.reset();
            motionModel_.updateMotionModel(currFrame_->getTwc(), timestamp);

            // Create a keyframe at the recovered pose: the mapper then re-associates the
            // local map points (matchingToLocalMap) and normal tracking continues.
            return 1;
        }

        // Give up after ~10 s (300 frames) and rebuild the map as before
        if (lostFrames_ > 300)
        {
            state_->slamResetRequested_ = true;
        }

        return 0;
    }

    return 2;
}

bool VisualFrontend::processTail(double timestamp)
{
    if (!state_->slamReadyForInit_)
    {
        if (currFrame_->numKeypoints2d_ < 50)
        {
            state_->slamResetRequested_ = true;
            return false;
        }

        if (checkReadyForInit())
        {
            state_->slamReadyForInit_ = true;
            return true;
        }

        if (state_->debug_)
        {
            std::cout << "- [Visual-Frontend]: Not ready for initialization" << std::endl;
        }

        return false;
    }
    else
    {
        bool success = computePose();

        // [Web-SLAM] Gyro consistency check: reject a visual pose whose rotation disagrees with
        // the gyro prediction by more than ~20 degrees (usually a wrong P3P/PnP solution).
        if (success && hasGyroPrediction_)
        {
            const double dAngle = (gyroPredTwc_.so3().inverse() * currFrame_->getTwc().so3()).log().norm();

            if (dAngle > 0.35)
            {
                success = false;
            }
        }

        if (!success)
        {
            if (state_->debug_)
            {
                std::cout << "- [Visual-Frontend]: Failed to compute pose num times: " << poseFailedCounter_ << std::endl;
            }

            poseFailedCounter_++;

            // [Web-SLAM] Coast on the gyro prediction instead of keeping a bad pose, so the next
            // keyframe can re-associate local map points (matchingToLocalMap) and recover.
            // Translation is frozen while coasting (the last velocity would only add drift).
            if (hasGyroPrediction_)
            {
                coastTwc_ = Sophus::SE3d(gyroPredTwc_.so3(), poseFailedCounter_ == 1 ? lastGoodTwc_.translation() : coastTwc_.translation());
                currFrame_->setTwc(coastTwc_);
            }

            // [Web-SLAM] With gyro, keep trying to re-associate the map for ~1 s (30 frames)
            // before giving up and rebuilding the map. Without gyro keep the original limit.
            // [Web-SLAM] While turning in place, the old map points leave the view: keep coasting on the gyro
            // (translation locked) for up to ~8 s so the map is re-associated when the camera turns back.
            const int maxFailures = gyroValid_ ? (pureRotation_ ? 240 : 30) : 3;

            if (poseFailedCounter_ > maxFailures)
            {
                // [Web-SLAM] Keep the map and relocalize, if there is a map worth keeping
                int num3d = 0;
                for (const auto &it: mapManager_->mapMapPoints_)
                {
                    if (it.second != nullptr && it.second->is3d_ && !it.second->desc_.empty())
                    {
                        num3d++;
                    }
                }

                if (num3d >= 50)
                {
                    lost_ = true;
                    state_->slamLost_ = true;
                    lostFrames_ = 0;
                    resetFrame();
                    return false;
                }

                state_->slamResetRequested_ = true;
                return false;
            }
        }
        else
        {
            // [Web-SLAM] Count consecutive failures only. The original counter was never cleared,
            // so any 4 failed frames during the whole session forced a full map reset.
            poseFailedCounter_ = 0;
            lastGoodTwc_ = currFrame_->getTwc();

            // Accumulate gravity in world coordinates (used by plane detection)
            if (upValid_)
            {
                const Eigen::Vector3d upW = currFrame_->getTwc().so3() * upCam_;

                if (upWorldCount_ < 200)
                {
                    upWorldCount_++;
                }

                upWorld_ += (upW - upWorld_) / (double) upWorldCount_;
            }
        }

        // [Web-SLAM] Pure rotation: lock the translation and do not add keyframes (they would get
        // zero-baseline, wrongly-placed points that later make translation look like no motion)
        updatePureRotation(success);

        if (pureRotation_)
        {
            currFrame_->setTwc(Sophus::SE3d(currFrame_->getTwc().so3(), pureRotT_));

            if (success)
            {
                lastGoodTwc_ = currFrame_->getTwc();
            }

            coastTwc_ = Sophus::SE3d(coastTwc_.so3(), pureRotT_);
        }

        if ((!success && hasGyroPrediction_) || pureRotation_)
        {
            // [Web-SLAM] While coasting or turning in place, do not learn a velocity
            motionModel_.reset();
        }

        motionModel_.updateMotionModel(currFrame_->Twc_, timestamp);

        bool keyFrameRequired = pureRotation_ ? false : checkNewKeyframeRequired();

        return keyFrameRequired;
    }
}

void VisualFrontend::kltTrackingFromMotionPrior()
{
    // Get current kps and init priors for tracking
    std::vector<int> v3dkpids;
    std::vector<int> vkpids;
    std::vector<cv::Point2f> v3dkps;
    std::vector<cv::Point2f> v3dpriors;
    std::vector<cv::Point2f> vkps;
    std::vector<cv::Point2f> vpriors;
    std::vector<bool> vkpis3d;

    // First track 3d kps on only 2 levels
    v3dkpids.reserve(currFrame_->numKeypoints3d_);
    v3dkps.reserve(currFrame_->numKeypoints3d_);
    v3dpriors.reserve(currFrame_->numKeypoints3d_);

    // Then track 2d kps on full pyramid levels
    vkpids.reserve(currFrame_->numKeypoints_);
    vkps.reserve(currFrame_->numKeypoints_);
    vpriors.reserve(currFrame_->numKeypoints_);
    vkpis3d.reserve(currFrame_->numKeypoints_);

    for (const auto &it: currFrame_->mapKeypoints_)
    {
        auto &keypoint = it.second;

        // Init prior px pos. from motion model
        if (state_->kltUsePrior_)
        {
            if (keypoint.is3d_)
            {
                cv::Point2f projpx = currFrame_->projWorldToImageDist(mapManager_->mapMapPoints_.at(keypoint.keypointId_)->getPoint());

                // Add prior if projected into image
                if (currFrame_->isInImage(projpx))
                {
                    v3dkps.push_back(keypoint.px_);
                    v3dpriors.push_back(projpx);
                    v3dkpids.push_back(keypoint.keypointId_);
                    vkpis3d.push_back(true);
                    continue;
                }
            }
        }

        // For other kps init prior with prev px pos.
        vkpids.push_back(keypoint.keypointId_);
        vkps.push_back(keypoint.px_);
        vpriors.push_back(keypoint.px_);
    }

    // 1st track 3d kps if using prior
    if (state_->kltUsePrior_ && !v3dpriors.empty())
    {
        // Good / bad kps vector
        std::vector<bool> keypointStatus;

        auto vprior = v3dpriors;

        featureTracker_->fbKltTracking(
                prevPyramid_,
                currPyramid_,
                state_->kltWinSizeWH_,
                1, // number of pyramid levels
                state_->kltError_,
                state_->kltMaxFbDistance_,
                v3dkps,
                v3dpriors,
                keypointStatus);

        size_t numGood = 0;
        size_t numKeypoints = v3dkps.size();

        for (size_t i = 0; i < numKeypoints; i++)
        {
            if (keypointStatus.at(i))
            {
                currFrame_->updateKeypoint(v3dkpids.at(i), v3dpriors.at(i));
                numGood++;
            }
            else
            {
                // If tracking failed, try on full pyramid size
                vkpids.push_back(v3dkpids.at(i));
                vkps.push_back(v3dkps.at(i));
                vpriors.push_back(v3dpriors.at(i));
            }
        }

        if (state_->debug_)
        {
            std::cout << "- [Visual-Frontend]: FromMotionPrior - w. priors : " << numGood << " out of " << numKeypoints << " kps tracked" << std::endl;
        }

        if (numGood < 0.33 * numKeypoints)
        {
            // Motion model might be quite wrong, P3P is recommended next and not using any prior
            p3pReq_ = true;
            vpriors = vkps;
        }
    }

    // 2nd track other keypoints if any
    if (!vkps.empty())
    {
        // Good / bad kps vector
        std::vector<bool> keypointStatus;

        featureTracker_->fbKltTracking(
                prevPyramid_,
                currPyramid_,
                state_->kltWinSizeWH_,
                state_->kltPyramidLevels_,
                state_->kltError_,
                state_->kltMaxFbDistance_,
                vkps,
                vpriors,
                keypointStatus);

        size_t numGood = 0;
        size_t numKeypoints = vkps.size();

        for (size_t i = 0; i < numKeypoints; i++)
        {
            if (keypointStatus.at(i))
            {
                currFrame_->updateKeypoint(vkpids.at(i), vpriors.at(i));
                numGood++;
            }
            else
            {
                mapManager_->removeObsFromCurrFrameById(vkpids.at(i));
            }
        }

        if (state_->debug_)
        {
            std::cout << "- [Visual-Frontend]: FromMotionPrior - no prior : " << numGood << " out of " << numKeypoints << " kps tracked" << std::endl;
        }
    }
}

bool VisualFrontend::computePose()
{
    size_t num3dKeypoints = currFrame_->numKeypoints3d_;

    if (num3dKeypoints < 4)
    {
        if (state_->debug_)
        {
            std::cout << "- [Visual-Frontend]: Pose - Not enough kps to compute P3P/PnP" << std::endl;
        }

        return false;
    }

    // setup P3P-Ransac computation for OpenGV-based Pose estimation + motion-only BA with Ceres
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d> > vbvs;
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d> > vwpts;
    std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d> > vkps;
    std::vector<int> vkpids;
    std::vector<int> outliersIndices;

    vbvs.reserve(num3dKeypoints);
    vwpts.reserve(num3dKeypoints);
    vkpids.reserve(num3dKeypoints);
    outliersIndices.reserve(num3dKeypoints);
    vkps.reserve(num3dKeypoints);

    bool doP3P = p3pReq_ || state_->p3pEnabled_;

    // store every 3d bvs, map points and their related ids
    for (const auto &it: currFrame_->mapKeypoints_)
    {
        if (!it.second.is3d_)
        {
            continue;
        }

        auto &kp = it.second;
        auto plm = mapManager_->mapMapPoints_.at(kp.keypointId_);

        if (plm == nullptr)
        {
            continue;
        }

        if (doP3P)
        {
            vbvs.push_back(kp.bv_);
        }

        vkps.push_back(Eigen::Vector2d(kp.unpx_.x, kp.unpx_.y));
        vwpts.push_back(plm->getPoint());
        vkpids.push_back(kp.keypointId_);
    }

    Sophus::SE3d Twc = currFrame_->getTwc();
    bool doOptimize = false;
    bool success = false;

    if (doP3P)
    {
        success = MultiViewGeometry::p3pRansac(
                vbvs,
                vwpts,
                state_->multiViewRansacNumIterations_,
                state_->multiViewRansacError_,
                doOptimize,
                state_->multiViewRandomEnabled_,
                currFrame_->cameraCalibration_->fx_,
                currFrame_->cameraCalibration_->fy_,
                Twc,
                outliersIndices
        );

        if (state_->debug_)
        {
            std::cout << "- [Visual-Frontend]: Pose - P3P num outliers : " << outliersIndices.size() << std::endl;
        }

        // Check that pose estimation was good enough
        size_t numInliers = vwpts.size() - outliersIndices.size();

        if (!success || numInliers < 5 || Twc.translation().array().isInf().any() || Twc.translation().array().isNaN().any())
        {
            if (state_->debug_)
            {
                std::cout << "- [Visual-Frontend]: Pose - Not enough inliers for reliable pose est. Resetting keyframe state" << std::endl;
            }

            resetFrame();

            return false;
        }

        // pose seems to be OK

        // update frame pose
        currFrame_->setTwc(Twc);

        // Remove outliers before PnP refinement
        int k = 0;
        for (const auto &index: outliersIndices)
        {
            mapManager_->removeObsFromCurrFrameById(vkpids.at(index - k));
            vkps.erase(vkps.begin() + index - k);
            vwpts.erase(vwpts.begin() + index - k);
            vkpids.erase(vkpids.begin() + index - k);
            k++;
        }

        // Clear before robust PnP refinement using Ceres
        outliersIndices.clear();
    }

    // Ceres-based PnP (motion-only BA)
    bool useRobust = true;
    size_t maxIterations = 5;

    success = MultiViewGeometry::ceresPnP(
            vkps,
            vwpts,
            Twc,
            maxIterations,
            state_->robustCostThreshold_,
            useRobust,
            state_->robustCostRefineWithL2_,
            currFrame_->cameraCalibration_->fx_,
            currFrame_->cameraCalibration_->fy_,
            currFrame_->cameraCalibration_->cx_,
            currFrame_->cameraCalibration_->cy_,
            outliersIndices);

    // Check that pose estimation was good enough
    size_t numInliers = vwpts.size() - outliersIndices.size();

    if (state_->debug_)
    {
        std::cout << "- [Visual-Frontend]: Pose - Ceres PnP outliers : " << outliersIndices.size() << ", inliers: " << numInliers << std::endl;
    }

    if (!success || numInliers < 5 || outliersIndices.size() > 0.5 * vwpts.size() || Twc.translation().array().isInf().any() || Twc.translation().array().isNaN().any())
    {
        if (!doP3P)
        {
            // Weird results, skipping here and applying p3p next
            p3pReq_ = true;
        }

        if (state_->debug_)
        {
            std::cout << "- [Visual-Frontend]: Pose - Not enough inliers for reliable pose est. Resetting keyframe state" << std::endl;
        }

        resetFrame();

        return false;
    }

    // Pose seems to be OK

    // Update frame pose
    currFrame_->setTwc(Twc);

    // Set p3p req to false as it is triggered either because of bad PnP or by bad klt tracking
    p3pReq_ = false;

    for (const auto &idx: outliersIndices)
    {
        mapManager_->removeObsFromCurrFrameById(vkpids.at(idx));
    }

    return true;
}

bool VisualFrontend::relocalize()
{
    // 1. Map points with a 3D position and a descriptor
    std::vector<int> mapPointIds;
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d> > mapPointPos;
    cv::Mat mapPointDesc;

    for (const auto &it: mapManager_->mapMapPoints_)
    {
        const auto &mp = it.second;

        if (mp == nullptr || !mp->is3d_ || mp->desc_.empty())
        {
            continue;
        }

        mapPointIds.push_back(it.first);
        mapPointPos.push_back(mp->getPoint());
        mapPointDesc.push_back(mp->desc_);
    }

    if (mapPointIds.size() < 30)
    {
        return false;
    }

    // 2. Features of the current image, described exactly like the map points (same ORB setup)
    std::vector<cv::Point2f> points = relocExtractor_->detectFeaturePoints(
            currImage_, std::max(20, state_->frameMaxCellSize_ / 2), std::vector<cv::Point2f>(), currFrame_->cameraCalibration_->roi_rect_);

    if (points.size() < 30)
    {
        return false;
    }

    std::vector<cv::Mat> descs = relocExtractor_->describeFeaturePoints(currImage_, points);

    std::vector<cv::Point2f> validPx;
    cv::Mat queryDesc;

    for (size_t i = 0; i < points.size() && i < descs.size(); i++)
    {
        if (!descs[i].empty())
        {
            validPx.push_back(points[i]);
            queryDesc.push_back(descs[i]);
        }
    }

    if (validPx.size() < 30)
    {
        return false;
    }

    // 3. Descriptor matching (Hamming, ratio test)
    cv::BFMatcher matcher(cv::NORM_HAMMING);
    std::vector<std::vector<cv::DMatch> > knn;
    matcher.knnMatch(queryDesc, mapPointDesc, knn, 2);

    const float maxDist = mapPointDesc.cols * 8 * 0.25f; // 25 % of the bits
    const double fx = currFrame_->cameraCalibration_->fx_;
    const double fy = currFrame_->cameraCalibration_->fy_;
    const double cx = currFrame_->cameraCalibration_->cx_;
    const double cy = currFrame_->cameraCalibration_->cy_;

    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d> > vbvs;
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d> > vwpts;
    std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d> > vkps;
    std::vector<bool> usedMapPoint(mapPointIds.size(), false);

    for (const auto &m: knn)
    {
        if (m.size() < 2 || m[0].distance > maxDist || m[0].distance > 0.8f * m[1].distance)
        {
            continue;
        }

        if (usedMapPoint[m[0].trainIdx])
        {
            continue;
        }

        usedMapPoint[m[0].trainIdx] = true;

        const cv::Point2f unpx = currFrame_->cameraCalibration_->undistortImagePoint(validPx[m[0].queryIdx]);
        vbvs.push_back(Eigen::Vector3d((unpx.x - cx) / fx, (unpx.y - cy) / fy, 1.0).normalized());
        vkps.push_back(Eigen::Vector2d(unpx.x, unpx.y));
        vwpts.push_back(mapPointPos[m[0].trainIdx]);
    }

    if (vwpts.size() < 15)
    {
        return false;
    }

    // 4. P3P RANSAC, then Ceres PnP refinement on the inliers
    Sophus::SE3d Twc = currFrame_->getTwc();
    std::vector<int> outliers;

    bool ok = MultiViewGeometry::p3pRansac(vbvs, vwpts, 200, state_->multiViewRansacError_, false, true, fx, fy, Twc, outliers);

    if (!ok || vwpts.size() - outliers.size() < 15 || Twc.translation().array().isNaN().any())
    {
        return false;
    }

    std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d> > inKps;
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d> > inPts;
    std::vector<bool> isOutlier(vwpts.size(), false);

    for (const int idx: outliers)
    {
        isOutlier[idx] = true;
    }

    for (size_t i = 0; i < vwpts.size(); i++)
    {
        if (!isOutlier[i])
        {
            inKps.push_back(vkps[i]);
            inPts.push_back(vwpts[i]);
        }
    }

    std::vector<int> pnpOutliers;
    ok = MultiViewGeometry::ceresPnP(inKps, inPts, Twc, 10, state_->robustCostThreshold_, true, state_->robustCostRefineWithL2_, fx, fy, cx, cy, pnpOutliers);

    if (!ok || inPts.size() - pnpOutliers.size() < 15 || Twc.translation().array().isNaN().any())
    {
        return false;
    }

    // 5. With gyro: the recovered rotation must agree with the gyro-coasted rotation (~25 deg)
    if (hasGyroPrediction_)
    {
        const double dAngle = (gyroPredTwc_.so3().inverse() * Twc.so3()).log().norm();

        if (dAngle > 0.45)
        {
            return false;
        }
    }

    currFrame_->setTwc(Twc);

    // Let the mapper search all known map points around the recovered pose
    currFrame_->localMapPointIds_.clear();
    currFrame_->localMapPointIds_.insert(mapPointIds.begin(), mapPointIds.end());

    if (state_->debug_)
    {
        std::cout << "- [Visual-Frontend]: Relocalized with " << inPts.size() - pnpOutliers.size() << " inliers" << std::endl;
    }

    return true;
}

bool VisualFrontend::checkReadyForInit()
{
    double avgComputedRotParallax = computeParallax(currFrame_->keyframeId_, false, true);

    if (avgComputedRotParallax <= state_->minAvgRotationParallax_)
    {
        return false;
    }

    auto prevKeyframe = mapManager_->mapKeyframes_.at(currFrame_->keyframeId_);

    if (prevKeyframe == nullptr)
    {
        return false;
    }

    size_t numKeypoints = currFrame_->numKeypoints_;

    if (numKeypoints < 8)
    {
        if (state_->debug_)
        {
            std::cout << "- [Visual-Frontend]: CheckReady - Can't compute 5-pt Essential matrix. Not enough keypoints" << std::endl;
        }

        return false;
    }

    // Setup Essential Matrix computation for OpenGV-based filtering
    std::vector<int> keypointIds;
    std::vector<int> outliersIndices;
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d> > vkfbvs;
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d> > vcurbvs;

    keypointIds.reserve(numKeypoints);
    outliersIndices.reserve(numKeypoints);
    vkfbvs.reserve(numKeypoints);
    vcurbvs.reserve(numKeypoints);

    Eigen::Matrix3d RCurrKeyframe = prevKeyframe->getTcw().rotationMatrix() * currFrame_->getTwc().rotationMatrix();
    int numParallax = 0;
    float avgRotParallax = 0.;

    // Get bvs and compute the rotation compensated parallax for all current keypoints
    for (const auto &it: currFrame_->mapKeypoints_)
    {
        auto &keypoint = it.second;

        // get the prev keyframe related kp if it exists
        auto keyframeKeypoint = prevKeyframe->getKeypointById(keypoint.keypointId_);

        if (keyframeKeypoint.keypointId_ != keypoint.keypointId_)
        {
            continue;
        }

        // Store the bvs and their ids
        vkfbvs.push_back(keyframeKeypoint.bv_);
        vcurbvs.push_back(keypoint.bv_);
        keypointIds.push_back(keypoint.keypointId_);

        // compute rotation compensated parallax
        Eigen::Vector3d rotBv = RCurrKeyframe * keypoint.bv_;
        Eigen::Vector3d unpx = currFrame_->cameraCalibration_->K_ * rotBv;
        cv::Point2f rotpx(unpx.x() / unpx.z(), unpx.y() / unpx.z());

        avgRotParallax += cv::norm(rotpx - keyframeKeypoint.unpx_);
        numParallax++;
    }

    if (numParallax < 8)
    {
        if (state_->debug_)
        {
            std::cout << "- [Visual-Frontend]: CheckReady - Can't compute 5-pt Essential matrix. Not enough keypoints in prev keyframe" << std::endl;
        }

        return false;
    }

    // average parallax
    avgRotParallax /= float(numParallax);

    if (avgRotParallax < state_->minAvgRotationParallax_)
    {
        if (state_->debug_)
        {
            std::cout << "- [Visual-Frontend]: CheckReady - Can't compute 5-pt Essential matrix. Not enough parallax " << avgRotParallax << " px)" << std::endl;
        }

        return false;
    }

    Eigen::Matrix3d Rwc;
    Eigen::Vector3d twc;
    Rwc.setIdentity();
    twc.setZero();

    bool success = MultiViewGeometry::compute5ptEssentialMatrix(
            vkfbvs,
            vcurbvs,
            state_->multiViewRansacNumIterations_,
            state_->multiViewRansacError_,
            true, // optimize
            state_->multiViewRandomEnabled_,
            currFrame_->cameraCalibration_->fx_,
            currFrame_->cameraCalibration_->fy_,
            Rwc,
            twc,
            outliersIndices);

    if (!success)
    {
        if (state_->debug_)
        {
            std::cout << "- [Visual-Frontend]: CheckReady - 5-pt Essential Matrix failed" << std::endl;
        }

        return false;
    }

    // Remove outliers from current frame
    for (const auto &index: outliersIndices)
    {
        mapManager_->removeObsFromCurrFrameById(keypointIds.at(index));
    }

    // Normalize the translation scale
    twc.normalize();

    currFrame_->setTwc(Rwc, twc);

    return true;
}

void VisualFrontend::updatePureRotation(bool success)
{
    if (!gyroValid_ || !hasGyroPrediction_)
    {
        pureRotation_ = false;
        pureRotCount_ = 0;
        return;
    }

    auto kfIt = mapManager_->mapKeyframes_.find(currFrame_->keyframeId_);

    if (kfIt == mapManager_->mapKeyframes_.end())
    {
        return;
    }

    // rotation since the keyframe, and the rotation-compensated (median) parallax: near zero when only turning
    const Sophus::SE3d Tkf = kfIt->second->getTwc();
    const double rotKf = (Tkf.so3().inverse() * currFrame_->getTwc().so3()).log().norm();
    const double parallax = success ? computeParallax(currFrame_->keyframeId_, true, true) : 0.0;
    const double thr = 0.006 * std::max(state_->imgWidth_, state_->imgHeight_); // ~4 px at 640

    if (!pureRotation_)
    {
        if (success && rotKf > 0.09 && parallax < thr)
        {
            if (++pureRotCount_ >= 3)
            {
                pureRotation_ = true;
                pureRotT_ = Tkf.translation(); // since the keyframe the camera has only turned
            }
        }
        else
        {
            pureRotCount_ = 0;
        }
    }
    else if (success && parallax > 2.5 * thr)
    {
        // the camera clearly moves again: back to normal tracking (and keyframes)
        pureRotation_ = false;
        pureRotCount_ = 0;
    }
}

bool VisualFrontend::checkNewKeyframeRequired()
{
    // get prev keyframe
    auto keyframeIt = mapManager_->mapKeyframes_.find(currFrame_->keyframeId_);

    if (keyframeIt == mapManager_->mapKeyframes_.end())
    {
        return false; // should not happen
    }

    auto keyframe = keyframeIt->second;

    // Compute median parallax unrot : false / median : true
    double medianRotParallax = computeParallax(keyframe->keyframeId_, true, true);

    int idDiff = currFrame_->id_ - keyframe->id_;

    if (idDiff >= 5 && currFrame_->numOccupiedCells_ < 0.33 * state_->frameMaxNumKeypoints_)
    {
        return true;
    }

    if (idDiff >= 2 && currFrame_->numKeypoints3d_ < 20)
    {
        return true;
    }

    if (idDiff < 2 && currFrame_->numKeypoints3d_ > 0.5 * state_->frameMaxNumKeypoints_)
    {
        return false;
    }

    bool cx = medianRotParallax >= state_->minAvgRotationParallax_ / 2.;
    bool c0 = medianRotParallax >= state_->minAvgRotationParallax_;
    bool c1 = currFrame_->numKeypoints3d_ < 0.75 * keyframe->numKeypoints3d_;
    bool c2 = currFrame_->numOccupiedCells_ < 0.5 * state_->frameMaxNumKeypoints_ && currFrame_->numKeypoints3d_ < 0.85 * keyframe->numKeypoints3d_;

    bool keyFrameRequired = (c0 || c1 || c2) && cx;

    return keyFrameRequired;
}

float VisualFrontend::computeParallax(const int keyframeId, bool doUnRotate, bool doMedian)
{
    // Get prev keyframe
    auto keyframeIt = mapManager_->mapKeyframes_.find(keyframeId);

    if (keyframeIt == mapManager_->mapKeyframes_.end())
    {
        return 0.;
    }

    // Compute relative rotation between current frame and previous keyframe if required
    Eigen::Matrix3d Rkfcur(Eigen::Matrix3d::Identity());

    if (doUnRotate)
    {
        Eigen::Matrix3d Rkfw = keyframeIt->second->getRcw();
        Eigen::Matrix3d Rwcur = currFrame_->getRwc();
        Rkfcur = Rkfw * Rwcur;
    }

    // Compute parallax
    float avgParallax = 0.;
    int numParallax = 0;

    std::set<float> parallaxSet;

    // Compute parallax for all keypoints seen in prev keyframe
    for (const auto &it: currFrame_->mapKeypoints_)
    {
        auto &kp = it.second;

        // get prev keyframe keypoint if it exists
        auto keypoint = keyframeIt->second->getKeypointById(kp.keypointId_);

        if (keypoint.keypointId_ != kp.keypointId_)
        {
            continue;
        }

        // Compute parallax with unpx position
        cv::Point2f unpx = kp.unpx_;

        // Rotate bv into keyframe cam frame and back project into image
        if (doUnRotate)
        {
            unpx = keyframeIt->second->projCamToImage(Rkfcur * kp.bv_);
        }

        // Compute rotation-compensated parallax
        float parallax = cv::norm(unpx - keypoint.unpx_);
        avgParallax += parallax;
        numParallax++;

        if (doMedian)
        {
            parallaxSet.insert(parallax);
        }
    }

    if (numParallax == 0)
    {
        return 0.;
    }

    avgParallax /= float(numParallax);

    if (doMedian)
    {
        auto it = parallaxSet.begin();
        std::advance(it, parallaxSet.size() / 2);
        avgParallax = *it;
    }

    return avgParallax;
}

void VisualFrontend::preprocessImage(cv::Mat &image)
{
    // update prev image
    cv::swap(currImage_, prevImage_);

    // update curr image
    if (state_->claheEnabled_)
    {
        clahe_->apply(image, currImage_);
    }
    else
    {
        currImage_ = image;
    }

    // pre-building the pyramid used for KLT speed-up ([Web-SLAM] not needed when KLT runs on the GPU)
    if (state_->kltEnabled_ && !externalKlt_)
    {
        // If tracking from prev image, swap the pyramid
        if (!currPyramid_.empty())
        {
            prevPyramid_.swap(currPyramid_);
        }

        cv::buildOpticalFlowPyramid(currImage_, currPyramid_, state_->kltWinSize_, state_->kltPyramidLevels_);
    }
}

void VisualFrontend::resetFrame()
{
    auto mapKeypoints = currFrame_->mapKeypoints_;

    for (const auto &keypoint: mapKeypoints)
    {
        mapManager_->removeObsFromCurrFrameById(keypoint.first);
    }

    currFrame_->mapKeypoints_.clear();
    currFrame_->gridKeypointsIds_.clear();
    currFrame_->gridKeypointsIds_.resize(currFrame_->gridCells_);
    currFrame_->numKeypoints_ = 0;
    currFrame_->numKeypoints2d_ = 0;
    currFrame_->numKeypoints3d_ = 0;
    currFrame_->numOccupiedCells_ = 0;
}

void VisualFrontend::setSensorData(bool gyroValid, const Eigen::Quaterniond &gyroDelta, bool upValid, const Eigen::Vector3d &upCam)
{
    gyroValid_ = gyroValid;
    gyroDelta_ = gyroDelta;
    upValid_ = upValid && upCam.norm() > 0.5;
    upCam_ = upValid_ ? upCam.normalized() : Eigen::Vector3d::Zero();
}

void VisualFrontend::reset()
{
    hasGyroPrediction_ = false;
    pureRotation_ = false;
    pureRotCount_ = 0;
    lost_ = false;
    lostFrames_ = 0;
    upWorld_.setZero();
    upWorldCount_ = 0;

    currImage_.release();
    prevImage_.release();

    currPyramid_.clear();
    prevPyramid_.clear();
    keyframePyramid_.clear();

    poseFailedCounter_ = 0;
}
