#include "rgbd-slam-node.hpp"

#include <opencv2/core/core.hpp>

using std::placeholders::_1;

RgbdSlamNode::RgbdSlamNode(ORB_SLAM3::System* pSLAM, const std::string &strSettingsFile)
:   Node("ORB_SLAM3_ROS2"),
    m_SLAM(pSLAM)
{
    // intball2_stereo publishes sensor data with Best Effort QoS.  Use the
    // matching sensor profile so RGB-D bag replay and live input both connect.
    rgb_sub = std::make_shared<message_filters::Subscriber<ImageMsg> >();
    depth_sub = std::make_shared<message_filters::Subscriber<ImageMsg> >();
    rgb_sub->subscribe(this, "camera/rgb", rmw_qos_profile_sensor_data);
    depth_sub->subscribe(this, "camera/depth", rmw_qos_profile_sensor_data);

    syncApproximate = std::make_shared<message_filters::Synchronizer<approximate_sync_policy> >(approximate_sync_policy(10), *rgb_sub, *depth_sub);
    syncApproximate->registerCallback(&RgbdSlamNode::GrabRGBD, this);

    const auto map_frame_id = declare_parameter<std::string>("map_frame_id", "orbslam3_map");
    const auto camera_frame_id = declare_parameter<std::string>("camera_frame_id", "orbslam3_camera");
    m_visualization = std::make_shared<orbslam3_ros2::Visualization>(
        this, "/orbslam3/map_points", "/orbslam3/current_frame", map_frame_id, camera_frame_id);
    m_mapSaver = std::make_shared<orbslam3_ros2::MapSaver>(this, m_SLAM, strSettingsFile);
}

RgbdSlamNode::~RgbdSlamNode()
{
    // Stop all threads
    m_SLAM->Shutdown();

    // Save camera trajectory
    m_SLAM->SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
}

void RgbdSlamNode::GrabRGBD(const ImageMsg::SharedPtr msgRGB, const ImageMsg::SharedPtr msgD)
{
    // Copy the ros rgb image message to cv::Mat.
    try
    {
        cv_ptrRGB = cv_bridge::toCvShare(msgRGB);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    // Copy the ros depth image message to cv::Mat.
    try
    {
        cv_ptrD = cv_bridge::toCvShare(msgD);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    // Held until the map has been read for visualization; /orbslam3/save_map
    // takes it too.
    std::lock_guard<std::mutex> lock(m_mapSaver->TrackMutex());
    const Sophus::SE3f Tcw = m_SLAM->TrackRGBD(
        cv_ptrRGB->image, cv_ptrD->image, Utility::StampToSec(msgRGB->header.stamp));

    // Publish the RGB frame that was just handed to SLAM, plus the current
    // snapshot of the active map, for RViz2 visualization.
    m_visualization->UpdateMapPointColors(cv_ptrRGB->image, cv_ptrRGB->encoding, m_SLAM);
    m_visualization->PublishCurrentFrame(cv_ptrRGB->image, msgRGB->header.stamp, cv_ptrRGB->encoding, m_SLAM);
    m_visualization->PublishMapPoints(m_SLAM, msgRGB->header.stamp);
    m_visualization->PublishOdometry(m_SLAM, Tcw, msgRGB->header.stamp);
}
