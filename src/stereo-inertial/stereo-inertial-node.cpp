#include "stereo-inertial-node.hpp"

#include <opencv2/core/core.hpp>

#include <sstream>

using std::placeholders::_1;

StereoInertialNode::StereoInertialNode(ORB_SLAM3::System *SLAM, const string &strSettingsFile, const string &strDoRectify, const string &strDoEqual) :
    Node("ORB_SLAM3_ROS2"),
    SLAM_(SLAM)
{
    stringstream ss_rec(strDoRectify);
    ss_rec >> boolalpha >> doRectify_;

    stringstream ss_eq(strDoEqual);
    ss_eq >> boolalpha >> doEqual_;

    bClahe_ = doEqual_;
    std::cout << "Rectify: " << doRectify_ << std::endl;
    std::cout << "Equal: " << doEqual_ << std::endl;

    if (doRectify_)
    {
        // Load settings related to stereo calibration
        cv::FileStorage fsSettings(strSettingsFile, cv::FileStorage::READ);
        if (!fsSettings.isOpened())
        {
            cerr << "ERROR: Wrong path to settings" << endl;
            assert(0);
        }

        cv::Mat K_l, K_r, P_l, P_r, R_l, R_r, D_l, D_r;
        fsSettings["LEFT.K"] >> K_l;
        fsSettings["RIGHT.K"] >> K_r;

        fsSettings["LEFT.P"] >> P_l;
        fsSettings["RIGHT.P"] >> P_r;

        fsSettings["LEFT.R"] >> R_l;
        fsSettings["RIGHT.R"] >> R_r;

        fsSettings["LEFT.D"] >> D_l;
        fsSettings["RIGHT.D"] >> D_r;

        int rows_l = fsSettings["LEFT.height"];
        int cols_l = fsSettings["LEFT.width"];
        int rows_r = fsSettings["RIGHT.height"];
        int cols_r = fsSettings["RIGHT.width"];

        if (K_l.empty() || K_r.empty() || P_l.empty() || P_r.empty() || R_l.empty() || R_r.empty() || D_l.empty() || D_r.empty() ||
            rows_l == 0 || rows_r == 0 || cols_l == 0 || cols_r == 0)
        {
            cerr << "ERROR: Calibration parameters to rectify stereo are missing!" << endl;
            assert(0);
        }

        cv::initUndistortRectifyMap(K_l, D_l, R_l, P_l.rowRange(0, 3).colRange(0, 3), cv::Size(cols_l, rows_l), CV_32F, M1l_, M2l_);
        cv::initUndistortRectifyMap(K_r, D_r, R_r, P_r.rowRange(0, 3).colRange(0, 3), cv::Size(cols_r, rows_r), CV_32F, M1r_, M2r_);
    }

    subImu_ = this->create_subscription<ImuMsg>("imu", 1000, std::bind(&StereoInertialNode::GrabImu, this, _1));
    diagnosticsPub_ = this->create_publisher<std_msgs::msg::String>(
        "/orbslam3/diagnostics", 30);

    // Pair left/right frames by timestamp. The Int-Ball2 sim cameras are not
    // hardware-synchronized: left and right stamps are offset by ~13-14 ms
    // (frame period ~33 ms), so a strict 10 ms limit never forms a pair.
    // ApproximateTime keeps a small queue per side; max_stereo_time_diff only
    // rejects pairs from different frame periods.
    const double maxStereoTimeDiff = this->declare_parameter<double>("max_stereo_time_diff", 0.02);
    const int configuredImagePairBuffer =
        this->declare_parameter<int>("max_image_pair_buffer", 5);
    maxImagePairBuffer_ = configuredImagePairBuffer > 0
        ? static_cast<size_t>(configuredImagePairBuffer)
        : 1U;
    RCLCPP_INFO(this->get_logger(), "max_stereo_time_diff: %.3f s", maxStereoTimeDiff);
    RCLCPP_INFO(this->get_logger(), "max_image_pair_buffer: %zu", maxImagePairBuffer_);

    subImgLeft_ = std::make_shared<message_filters::Subscriber<ImageMsg>>(this, "camera/left");
    subImgRight_ = std::make_shared<message_filters::Subscriber<ImageMsg>>(this, "camera/right");
    syncApproximate_ = std::make_shared<message_filters::Synchronizer<approximate_sync_policy>>(
        approximate_sync_policy(10), *subImgLeft_, *subImgRight_);
    syncApproximate_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(maxStereoTimeDiff));
    syncApproximate_->registerCallback(&StereoInertialNode::GrabStereo, this);

    map_frame_id_ = this->declare_parameter<std::string>("map_frame_id", "orbslam3_map");
    camera_frame_id_ = this->declare_parameter<std::string>("camera_frame_id", "orbslam3_camera");
    visualization_ = std::make_shared<orbslam3_ros2::Visualization>(
        this, "/orbslam3/map_points", "/orbslam3/current_frame",
        map_frame_id_, camera_frame_id_);
    mapSaver_ = std::make_shared<orbslam3_ros2::MapSaver>(this, SLAM_, strSettingsFile);
    orbslam3_ros2::SetupLocalizationMode(this, SLAM_);

    syncThread_ = new std::thread(&StereoInertialNode::SyncWithImu, this);
}

StereoInertialNode::~StereoInertialNode()
{
    // Stop and join the sync thread
    running_ = false;
    syncThread_->join();
    delete syncThread_;

    // Stop all threads
    SLAM_->Shutdown();

    // Save camera trajectory
    SLAM_->SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
}

void StereoInertialNode::GrabImu(const ImuMsg::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(bufMutex_);
    imuBuf_.push_back(msg);
}

void StereoInertialNode::GrabStereo(const ImageMsg::SharedPtr msgLeft, const ImageMsg::SharedPtr msgRight)
{
    std::lock_guard<std::mutex> lock(bufMutexImg_);

    // Keep latency bounded in live operation.  Bag replay can set a larger
    // capacity so dropped pairs cannot create a false timestamp jump.
    while (imgPairBuf_.size() >= maxImagePairBuffer_)
        imgPairBuf_.pop_front();
    imgPairBuf_.emplace_back(msgLeft, msgRight);
}

void StereoInertialNode::PublishDiagnostics(const rclcpp::Time &stamp)
{
    const ORB_SLAM3::System::TrackingDiagnostics diagnostics =
        SLAM_->GetTrackingDiagnostics();
    std_msgs::msg::String message;
    std::ostringstream stream;
    stream << "stamp_ns=" << stamp.nanoseconds()
           << ";tracking_state=" << diagnostics.tracking_state
           << ";has_active_map=" << (diagnostics.has_active_map ? "true" : "false")
           << ";map_id=" << diagnostics.map_id
           << ";imu_initialized=" << (diagnostics.imu_initialized ? "true" : "false")
           << ";inertial_ba1=" << (diagnostics.inertial_ba1 ? "true" : "false")
           << ";inertial_ba2=" << (diagnostics.inertial_ba2 ? "true" : "false");
    message.data = stream.str();
    diagnosticsPub_->publish(message);
}

cv::Mat StereoInertialNode::GetImage(const ImageMsg::SharedPtr msg)
{
    // Copy the ros image message to cv::Mat.
    try
    {
        return cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::MONO8)->image.clone();
    }
    catch (cv_bridge::Exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return cv::Mat();
    }
}

cv::Mat StereoInertialNode::GetColorImage(const ImageMsg::SharedPtr msg, std::string &encoding)
{
    try
    {
        if (sensor_msgs::image_encodings::isColor(msg->encoding))
        {
            encoding = sensor_msgs::image_encodings::RGB8;
            return cv_bridge::toCvShare(msg, encoding)->image.clone();
        }
    }
    catch (cv_bridge::Exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    }
    encoding = sensor_msgs::image_encodings::MONO8;
    return cv::Mat();
}

void StereoInertialNode::SyncWithImu()
{
    const std::chrono::milliseconds tSleep(1);

    while (running_ && rclcpp::ok())
    {
        ImageMsg::SharedPtr msgLeft, msgRight;
        {
            std::lock_guard<std::mutex> lockImg(bufMutexImg_);
            std::lock_guard<std::mutex> lockImu(bufMutex_);

            // Wait until the IMU buffer covers the oldest stereo pair.
            if (imgPairBuf_.empty() || imuBuf_.empty() ||
                Utility::StampToSec(imgPairBuf_.front().first->header.stamp) >
                    Utility::StampToSec(imuBuf_.back()->header.stamp))
            {
                msgLeft.reset();
            }
            else
            {
                msgLeft = imgPairBuf_.front().first;
                msgRight = imgPairBuf_.front().second;
                imgPairBuf_.pop_front();
            }
        }

        if (!msgLeft)
        {
            std::this_thread::sleep_for(tSleep);
            continue;
        }

        const double tImLeft = Utility::StampToSec(msgLeft->header.stamp);

        cv::Mat imLeft = GetImage(msgLeft);
        cv::Mat imRight = GetImage(msgRight);
        if (imLeft.empty() || imRight.empty())
            continue;

        vector<ORB_SLAM3::IMU::Point> vImuMeas;
        {
            // Load imu measurements up to the image timestamp
            std::lock_guard<std::mutex> lock(bufMutex_);
            while (!imuBuf_.empty() && Utility::StampToSec(imuBuf_.front()->header.stamp) <= tImLeft)
            {
                const ImuMsg::SharedPtr &imu = imuBuf_.front();
                double t = Utility::StampToSec(imu->header.stamp);
                cv::Point3f acc(imu->linear_acceleration.x, imu->linear_acceleration.y, imu->linear_acceleration.z);
                cv::Point3f gyr(imu->angular_velocity.x, imu->angular_velocity.y, imu->angular_velocity.z);
                vImuMeas.push_back(ORB_SLAM3::IMU::Point(acc, gyr, t));
                imuBuf_.pop_front();
            }
        }

        // Un-equalized color left image, for the map point colors.
        std::string colorEncoding;
        cv::Mat imLeftColor = GetColorImage(msgLeft, colorEncoding);

        if (bClahe_)
        {
            clahe_->apply(imLeft, imLeft);
            clahe_->apply(imRight, imRight);
        }

        if (doRectify_)
        {
            cv::remap(imLeft, imLeft, M1l_, M2l_, cv::INTER_LINEAR);
            cv::remap(imRight, imRight, M1r_, M2r_, cv::INTER_LINEAR);
            if (!imLeftColor.empty())
                cv::remap(imLeftColor, imLeftColor, M1l_, M2l_, cv::INTER_LINEAR);
        }

        // Held until the map has been read for visualization; /orbslam3/save_map
        // takes it too, so tracking waits here while a map is being saved.
        std::lock_guard<std::mutex> lockTrack(mapSaver_->TrackMutex());

        Sophus::SE3f Tcw = SLAM_->TrackStereo(imLeft, imRight, tImLeft, vImuMeas);

        // Publish the rectified/equalized left image actually handed to
        // SLAM, plus the current snapshot of the active map (anchored to the
        // origin KF, so the IMU-init gravity alignment does not rotate it).
        rclcpp::Time stamp(msgLeft->header.stamp);
        PublishDiagnostics(stamp);
        if (!imLeftColor.empty())
            visualization_->UpdateMapPointColors(imLeftColor, colorEncoding, SLAM_);
        else
            visualization_->UpdateMapPointColors(imLeft, "mono8", SLAM_);
        visualization_->PublishCurrentFrame(imLeft, stamp, "mono8", SLAM_);
        visualization_->PublishMapPoints(SLAM_, stamp, true);
        visualization_->PublishOdometry(SLAM_, Tcw, stamp, true);
    }
}
