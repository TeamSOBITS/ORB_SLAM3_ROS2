#ifndef __ORBSLAM3_VISUALIZATION_HPP__
#define __ORBSLAM3_VISUALIZATION_HPP__

#include <cstdint>
#include <string>
#include <unordered_map>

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
//                             Fields x, y, z, rgb (PCL-style packed RGB8).
//                             The color is the mean pixel color at the point's
//                             feature over the frames that tracked it (see
//                             UpdateMapPointColors); white if never sampled.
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

    // Samples the pixel color under each feature of the current frame matched
    // to a map point and accumulates it into that point's color. Call right
    // after Track*(), with an image in the same geometry as the one tracked
    // (e.g. the rectified left image, possibly the color version of it).
    // `encoding`: "mono8", "rgb8", "rgba8", "bgr8" or "bgra8"; other encodings
    // are ignored.
    void UpdateMapPointColors(const cv::Mat &image, const std::string &encoding, ORB_SLAM3::System *pSLAM);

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

    // Drops the colors of points no longer in `vpMapPoints` (culled, or of a
    // map that was reset / replaced).
    void PruneColors(const std::vector<ORB_SLAM3::MapPoint *> &vpMapPoints);

    // Running color sum of one map point. Sampling stops after kMaxColorSamples
    // observations, so the color settles and the update cost stays bounded.
    struct ColorAcc
    {
        uint32_t sum_r = 0, sum_g = 0, sum_b = 0, n = 0;
    };
    static constexpr uint32_t kMaxColorSamples = 20;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_points_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr current_frame_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    nav_msgs::msg::Path path_;
    ORB_SLAM3::KeyFrame *path_origin_kf_ = nullptr;
    // Keyed by MapPoint::mnId (unique for the whole run, unlike the pointer).
    std::unordered_map<long unsigned int, ColorAcc> point_colors_;
    // point_colors_ size above which PruneColors runs.
    size_t color_prune_size_ = 10000;
    std::string map_frame_id_;
    std::string image_frame_id_;
};

}  // namespace orbslam3_ros2

#endif  // __ORBSLAM3_VISUALIZATION_HPP__
