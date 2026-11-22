#ifndef __STEREO_SLAM_NODE_HPP__
#define __STEREO_SLAM_NODE_HPP__

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"

#include "message_filters/subscriber.h"
#include "message_filters/synchronizer.h"
#include "message_filters/sync_policies/approximate_time.h"

#include <cv_bridge/cv_bridge.h>

#include "System.h"
#include "Frame.h"
#include "Map.h"
#include "MapPoint.h"
#include "Tracking.h"

#include "utility.hpp"
#include "orbslam3-visualization.hpp"
#include "orbslam3-map-saver.hpp"

class StereoSlamNode : public rclcpp::Node
{
public:

    StereoSlamNode(
        ORB_SLAM3::System* pSLAM,
        const string &strSettingsFile,
        const string &strDoRectify
    );

    ~StereoSlamNode();

private:

    using ImageMsg = sensor_msgs::msg::Image;

    typedef message_filters::sync_policies::ApproximateTime<
        sensor_msgs::msg::Image,
        sensor_msgs::msg::Image
    > approximate_sync_policy;

    void GrabStereo(
        const sensor_msgs::msg::Image::SharedPtr msgRGB,
        const sensor_msgs::msg::Image::SharedPtr msgD
    );

    ORB_SLAM3::System* m_SLAM;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;

    rclcpp::Publisher<
        sensor_msgs::msg::PointCloud2
    >::SharedPtr map_points_pub;

    nav_msgs::msg::Path slam_path;

    bool doRectify;

    cv::Mat M1l;
    cv::Mat M2l;

    cv::Mat M1r;
    cv::Mat M2r;

    cv_bridge::CvImageConstPtr cv_ptrLeft;

    cv_bridge::CvImageConstPtr cv_ptrRight;

    std::shared_ptr<
        message_filters::Subscriber<
            sensor_msgs::msg::Image
        >
    > left_sub;

    std::shared_ptr<
        message_filters::Subscriber<
            sensor_msgs::msg::Image
        >
    > right_sub;

    std::shared_ptr<
        message_filters::Synchronizer<
            approximate_sync_policy
        >
    > syncApproximate;

    std::shared_ptr<orbslam3_ros2::Visualization> m_visualization;

    std::shared_ptr<orbslam3_ros2::MapSaver> m_mapSaver;

    std::string map_frame_id_;
    std::string camera_frame_id_;
};

#endif
