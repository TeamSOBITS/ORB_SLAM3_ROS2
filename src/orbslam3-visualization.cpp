#include "orbslam3-visualization.hpp"

#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace orbslam3_ros2
{

Visualization::Visualization(
    rclcpp::Node *node,
    const std::string &map_points_topic,
    const std::string &current_frame_topic,
    const std::string &map_frame_id,
    const std::string &image_frame_id)
    : map_frame_id_(map_frame_id),
      image_frame_id_(image_frame_id)
{
    // Both topics are latched-like via a small queue depth; visualization data
    // doesn't need reliability guarantees, so we use the default QoS (depth 10).
    map_points_pub_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(map_points_topic, 10);
    current_frame_pub_ = node->create_publisher<sensor_msgs::msg::Image>(current_frame_topic, 10);
}

void Visualization::PublishMapPoints(ORB_SLAM3::System *pSLAM, const rclcpp::Time &stamp)
{
    if (map_points_pub_->get_subscription_count() == 0)
        return;

    std::vector<ORB_SLAM3::MapPoint *> vpMapPoints = pSLAM->GetAllMapPoints();

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = map_frame_id_;
    cloud.height = 1;
    cloud.is_bigendian = false;
    cloud.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(vpMapPoints.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

    size_t nValid = 0;
    for (ORB_SLAM3::MapPoint *pMP : vpMapPoints)
    {
        if (!pMP || pMP->isBad())
            continue;

        Eigen::Vector3f pos = pMP->GetWorldPos();
        *iter_x = pos.x();
        *iter_y = pos.y();
        *iter_z = pos.z();

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++nValid;
    }

    // Shrink the cloud down to the number of valid points actually written.
    modifier.resize(nValid);

    map_points_pub_->publish(cloud);
}

void Visualization::PublishCurrentFrame(const cv::Mat &image, const rclcpp::Time &stamp, const std::string &encoding)
{
    if (current_frame_pub_->get_subscription_count() == 0)
        return;

    if (image.empty())
        return;

    std_msgs::msg::Header header;
    header.stamp = stamp;
    header.frame_id = image_frame_id_;

    cv_bridge::CvImage cv_image(header, encoding, image);
    current_frame_pub_->publish(*cv_image.toImageMsg());
}

}  // namespace orbslam3_ros2
