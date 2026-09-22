#ifndef __ORBSLAM3_VISUALIZATION_HPP__
#define __ORBSLAM3_VISUALIZATION_HPP__

#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/image.hpp"

#include <opencv2/core/core.hpp>

#include "System.h"

namespace orbslam3_ros2
{

// Shared RViz2 output for all four SLAM nodes (mono / rgbd / stereo / stereo-inertial).
//
//  - /orbslam3/map_points   : sensor_msgs/PointCloud2, "map" frame.
//                             All valid MapPoints of the *active* Atlas map
//                             (same set Pangolin's Map Viewer draws), not just
//                             the points tracked in the current frame.
//  - /orbslam3/current_frame: sensor_msgs/Image.
//                             The image actually handed to SLAM->Track*() for
//                             this frame (post rectify/equalize for stereo and
//                             stereo-inertial, the RGB frame for RGB-D, the raw
//                             input for mono).
class Visualization
{
public:
    explicit Visualization(
        rclcpp::Node *node,
        const std::string &map_points_topic = "/orbslam3/map_points",
        const std::string &current_frame_topic = "/orbslam3/current_frame",
        const std::string &map_frame_id = "map",
        const std::string &image_frame_id = "camera");

    // Publishes every valid (non-bad) MapPoint of SLAM's current active map.
    void PublishMapPoints(ORB_SLAM3::System *pSLAM, const rclcpp::Time &stamp);

    // Publishes the image that was just handed to Track*(). `encoding` must be
    // a valid sensor_msgs::image_encodings string (e.g. "mono8", "bgr8", "rgb8").
    void PublishCurrentFrame(const cv::Mat &image, const rclcpp::Time &stamp, const std::string &encoding);

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_points_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr current_frame_pub_;
    std::string map_frame_id_;
    std::string image_frame_id_;
};

}  // namespace orbslam3_ros2

#endif  // __ORBSLAM3_VISUALIZATION_HPP__
