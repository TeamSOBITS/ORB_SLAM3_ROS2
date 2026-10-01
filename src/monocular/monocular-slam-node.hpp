#ifndef __MONOCULAR_SLAM_NODE_HPP__
#define __MONOCULAR_SLAM_NODE_HPP__

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

#include <cv_bridge/cv_bridge.h>

#include "System.h"
#include "Frame.h"
#include "Map.h"
#include "Tracking.h"

#include "utility.hpp"
#include "orbslam3-visualization.hpp"
#include "orbslam3-map-saver.hpp"

class MonocularSlamNode : public rclcpp::Node
{
public:
    MonocularSlamNode(ORB_SLAM3::System* pSLAM, const std::string &strSettingsFile);

    ~MonocularSlamNode();

private:
    using ImageMsg = sensor_msgs::msg::Image;
    using CameraInfoMsg = sensor_msgs::msg::CameraInfo;

    void GrabImage(const ImageMsg::SharedPtr msg);

    // Compares the first camera_info with the settings YAML (ORB-SLAM3 reads
    // the intrinsics only from the YAML) and warns on a mismatch.
    void CheckCameraInfo(const CameraInfoMsg::SharedPtr msg);

    ORB_SLAM3::System* m_SLAM;

    std::string m_settingsFile;

    cv_bridge::CvImageConstPtr m_cvImPtr;

    rclcpp::Subscription<ImageMsg>::SharedPtr m_image_subscriber;

    rclcpp::Subscription<CameraInfoMsg>::SharedPtr m_camera_info_subscriber;

    std::shared_ptr<orbslam3_ros2::Visualization> m_visualization;

    std::shared_ptr<orbslam3_ros2::MapSaver> m_mapSaver;
};

#endif
