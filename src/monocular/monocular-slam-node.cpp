#include "monocular-slam-node.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/core/core.hpp>

using std::placeholders::_1;

MonocularSlamNode::MonocularSlamNode(ORB_SLAM3::System* pSLAM, const std::string &strSettingsFile)
:   Node("ORB_SLAM3_ROS2"),
    m_SLAM(pSLAM),
    m_settingsFile(strSettingsFile)
{
    m_image_subscriber = this->create_subscription<ImageMsg>(
        "camera",
        10,
        std::bind(&MonocularSlamNode::GrabImage, this, _1));

    m_camera_info_subscriber = this->create_subscription<CameraInfoMsg>(
        "camera_info",
        10,
        std::bind(&MonocularSlamNode::CheckCameraInfo, this, _1));

    m_visualization = std::make_shared<orbslam3_ros2::Visualization>(this);
    m_mapSaver = std::make_shared<orbslam3_ros2::MapSaver>(this, m_SLAM, m_settingsFile);
}

MonocularSlamNode::~MonocularSlamNode()
{
    // Stop all threads
    m_SLAM->Shutdown();

    // Save camera trajectory
    m_SLAM->SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
}

void MonocularSlamNode::CheckCameraInfo(const CameraInfoMsg::SharedPtr msg)
{
    // Only the first message is needed.
    m_camera_info_subscriber.reset();

    cv::FileStorage fsSettings(m_settingsFile, cv::FileStorage::READ);
    if (!fsSettings.isOpened())
        return;

    const double fx = fsSettings["Camera.fx"].real();
    const double fy = fsSettings["Camera.fy"].real();
    const double cx = fsSettings["Camera.cx"].real();
    const double cy = fsSettings["Camera.cy"].real();
    const int width = static_cast<int>(fsSettings["Camera.width"].real());
    const int height = static_cast<int>(fsSettings["Camera.height"].real());

    const double tol = 1e-3;
    const bool distorted = std::any_of(msg->d.begin(), msg->d.end(), [tol](double d) { return std::abs(d) > tol; });
    if (std::abs(msg->k[0] - fx) > tol || std::abs(msg->k[4] - fy) > tol ||
        std::abs(msg->k[2] - cx) > tol || std::abs(msg->k[5] - cy) > tol ||
        static_cast<int>(msg->width) != width || static_cast<int>(msg->height) != height || distorted)
    {
        RCLCPP_WARN(this->get_logger(),
            "camera_info (fx=%.3f fy=%.3f cx=%.3f cy=%.3f %ux%u%s) does not match settings "
            "'%s' (fx=%.3f fy=%.3f cx=%.3f cy=%.3f %dx%d). ORB-SLAM3 uses the settings file.",
            msg->k[0], msg->k[4], msg->k[2], msg->k[5], msg->width, msg->height,
            distorted ? ", distorted" : "",
            m_settingsFile.c_str(), fx, fy, cx, cy, width, height);
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), "camera_info matches the settings file.");
    }
}

void MonocularSlamNode::GrabImage(const ImageMsg::SharedPtr msg)
{
    // Share the ros image message as cv::Mat (TrackMonocular copies it).
    try
    {
        m_cvImPtr = cv_bridge::toCvShare(msg);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    // Held until the map has been read for visualization; /orbslam3/save_map
    // takes it too.
    std::lock_guard<std::mutex> lock(m_mapSaver->TrackMutex());
    Sophus::SE3f Tcw = m_SLAM->TrackMonocular(m_cvImPtr->image, Utility::StampToSec(msg->header.stamp));

    // Publish the same image that was just handed to SLAM, the current
    // snapshot of the active map and the camera pose, for RViz2 visualization.
    rclcpp::Time stamp(msg->header.stamp);
    m_visualization->UpdateMapPointColors(m_cvImPtr->image, m_cvImPtr->encoding, m_SLAM);
    m_visualization->PublishCurrentFrame(m_cvImPtr->image, stamp, m_cvImPtr->encoding, m_SLAM);
    m_visualization->PublishMapPoints(m_SLAM, stamp);
    m_visualization->PublishOdometry(m_SLAM, Tcw, stamp);
}
