#ifndef __ORBSLAM3_VISUALIZATION_HPP__
#define __ORBSLAM3_VISUALIZATION_HPP__

#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"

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
//  - /orbslam3/odom         : nav_msgs/Odometry, "map" frame, child "camera".
//                             Left camera (optical frame) pose, published only
//                             while tracking is OK.
//  - /orbslam3/path         : nav_msgs/Path of the above; cleared when the
//                             active map changes (reset / new map).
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
    //
    // anchor_to_origin_kf: express the points in the camera frame of the
    // active map's origin KeyFrame instead of ORB-SLAM3's world frame. In the
    // inertial modes, IMU initialization rotates the whole map by the
    // estimated gravity direction (arbitrary in microgravity); the origin KF
    // rotates with it, so this keeps "map" = first left camera frame, the same
    // as the visual-only modes.
    void PublishMapPoints(ORB_SLAM3::System *pSLAM, const rclcpp::Time &stamp, bool anchor_to_origin_kf = false);

    // Publishes the camera pose returned by Track*() (Tcw, world -> camera)
    // as odometry + path. anchor_to_origin_kf: same meaning as for
    // PublishMapPoints, so the pose stays consistent with the point cloud.
    void PublishOdometry(ORB_SLAM3::System *pSLAM, const Sophus::SE3f &Tcw, const rclcpp::Time &stamp, bool anchor_to_origin_kf = false);

    // Publishes the image that was just handed to Track*(). `encoding` must be
    // a valid sensor_msgs::image_encodings string (e.g. "mono8", "bgr8", "rgb8").
    //
    // With pSLAM, the features of this frame matched to map points are drawn as
    // green dots (mono8 input is then published as bgr8). Call right after
    // Track*() so the features belong to this image.
    void PublishCurrentFrame(const cv::Mat &image, const rclcpp::Time &stamp, const std::string &encoding,
                             ORB_SLAM3::System *pSLAM = nullptr);

private:
    // Origin KeyFrame of the active map, reached through any valid MapPoint
    // (System has no public accessor for the Atlas). nullptr if none.
    static ORB_SLAM3::KeyFrame *FindOriginKF(const std::vector<ORB_SLAM3::MapPoint *> &vpMapPoints);

    // Draws the current frame's features matched to map points as green dots
    // onto `im` (3-channel).
    static void DrawTrackedFeatures(cv::Mat &im, ORB_SLAM3::System *pSLAM);

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_points_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr current_frame_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    nav_msgs::msg::Path path_;
    ORB_SLAM3::KeyFrame *path_origin_kf_ = nullptr;
    std::string map_frame_id_;
    std::string image_frame_id_;
};

}  // namespace orbslam3_ros2

#endif  // __ORBSLAM3_VISUALIZATION_HPP__
