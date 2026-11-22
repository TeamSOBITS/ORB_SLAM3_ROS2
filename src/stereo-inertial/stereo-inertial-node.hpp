#ifndef __STEREO_INERTIAL_NODE_HPP__
#define __STEREO_INERTIAL_NODE_HPP__

#include <atomic>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/string.hpp"

#include "message_filters/subscriber.h"
#include "message_filters/synchronizer.h"
#include "message_filters/sync_policies/approximate_time.h"

#include <cv_bridge/cv_bridge.h>

#include "System.h"
#include "Frame.h"
#include "Map.h"
#include "Tracking.h"

#include "utility.hpp"
#include "orbslam3-visualization.hpp"
#include "orbslam3-map-saver.hpp"

using ImuMsg = sensor_msgs::msg::Imu;
using ImageMsg = sensor_msgs::msg::Image;

class StereoInertialNode : public rclcpp::Node
{
public:
    StereoInertialNode(ORB_SLAM3::System* pSLAM, const string &strSettingsFile, const string &strDoRectify, const string &strDoEqual);
    ~StereoInertialNode();

private:
    typedef message_filters::sync_policies::ApproximateTime<ImageMsg, ImageMsg> approximate_sync_policy;

    void GrabImu(const ImuMsg::SharedPtr msg);
    void GrabStereo(const ImageMsg::SharedPtr msgLeft, const ImageMsg::SharedPtr msgRight);
    cv::Mat GetImage(const ImageMsg::SharedPtr msg);
    // Color copy of `msg` for map point colors, with its encoding ("mono8"
    // if the input has no color, empty on failure).
    cv::Mat GetColorImage(const ImageMsg::SharedPtr msg, std::string &encoding);
    void SyncWithImu();
    void PublishDiagnostics(const rclcpp::Time &stamp);

    rclcpp::Subscription<ImuMsg>::SharedPtr subImu_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnosticsPub_;
    std::shared_ptr<message_filters::Subscriber<ImageMsg>> subImgLeft_;
    std::shared_ptr<message_filters::Subscriber<ImageMsg>> subImgRight_;
    std::shared_ptr<message_filters::Synchronizer<approximate_sync_policy>> syncApproximate_;

    ORB_SLAM3::System *SLAM_;
    std::thread *syncThread_;
    std::atomic<bool> running_{true};

    // IMU
    std::deque<ImuMsg::SharedPtr> imuBuf_;
    std::mutex bufMutex_;

    // Time-synchronized stereo pairs (left, right)
    std::deque<std::pair<ImageMsg::SharedPtr, ImageMsg::SharedPtr>> imgPairBuf_;
    std::mutex bufMutexImg_;
    size_t maxImagePairBuffer_{5};

    bool doRectify_;
    bool doEqual_;
    cv::Mat M1l_, M2l_, M1r_, M2r_;

    bool bClahe_;
    cv::Ptr<cv::CLAHE> clahe_ = cv::createCLAHE(3.0, cv::Size(8, 8));

    std::shared_ptr<orbslam3_ros2::Visualization> visualization_;

    std::shared_ptr<orbslam3_ros2::MapSaver> mapSaver_;

    std::string map_frame_id_;
    std::string camera_frame_id_;
};

#endif
