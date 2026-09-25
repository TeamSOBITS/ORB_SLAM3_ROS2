#include "orbslam3-visualization.hpp"

#include <algorithm>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "KeyFrame.h"
#include "Map.h"
#include "MapPoint.h"
#include "Tracking.h"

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
    odom_pub_ = node->create_publisher<nav_msgs::msg::Odometry>("/orbslam3/odom", 10);
    path_pub_ = node->create_publisher<nav_msgs::msg::Path>("/orbslam3/path", 10);
    path_.header.frame_id = map_frame_id_;
}

ORB_SLAM3::KeyFrame *Visualization::FindOriginKF(const std::vector<ORB_SLAM3::MapPoint *> &vpMapPoints)
{
    for (ORB_SLAM3::MapPoint *pMP : vpMapPoints)
    {
        if (!pMP || pMP->isBad() || !pMP->GetMap())
            continue;
        return pMP->GetMap()->GetOriginKF();
    }
    return nullptr;
}

void Visualization::UpdateMapPointColors(const cv::Mat &image, const std::string &encoding,
                                         ORB_SLAM3::System *pSLAM)
{
    if (!pSLAM || image.empty() || image.depth() != CV_8U)
        return;

    // Channel indices of R, G, B in a pixel.
    int ir, ig, ib;
    if (encoding == "mono8" && image.channels() == 1)
        ir = ig = ib = 0;
    else if ((encoding == "rgb8" && image.channels() == 3) || (encoding == "rgba8" && image.channels() == 4))
        ir = 0, ig = 1, ib = 2;
    else if ((encoding == "bgr8" && image.channels() == 3) || (encoding == "bgra8" && image.channels() == 4))
        ir = 2, ig = 1, ib = 0;
    else
        return;

    // Keypoints live in the (possibly resized) image ORB-SLAM3 tracked.
    const float scale = pSLAM->GetImageScale();
    const float invScale = scale > 0.f ? 1.f / scale : 1.f;

    const std::vector<cv::KeyPoint> vKeys = pSLAM->GetTrackedKeyPointsUn();
    const std::vector<ORB_SLAM3::MapPoint *> vpMPs = pSLAM->GetTrackedMapPoints();
    const size_t n = std::min(vKeys.size(), vpMPs.size());
    const int nChannels = image.channels();
    for (size_t i = 0; i < n; ++i)
    {
        ORB_SLAM3::MapPoint *pMP = vpMPs[i];
        if (!pMP || pMP->isBad())
            continue;

        ColorAcc &acc = point_colors_[pMP->mnId];
        if (acc.n >= kMaxColorSamples)
            continue;

        const int u = cvRound(vKeys[i].pt.x * invScale);
        const int v = cvRound(vKeys[i].pt.y * invScale);
        if (u < 0 || v < 0 || u >= image.cols || v >= image.rows)
            continue;

        const uint8_t *px = image.ptr<uint8_t>(v) + u * nChannels;
        acc.sum_r += px[ir];
        acc.sum_g += px[ig];
        acc.sum_b += px[ib];
        ++acc.n;
    }
}

void Visualization::PruneColors(const std::vector<ORB_SLAM3::MapPoint *> &vpMapPoints)
{
    std::unordered_map<long unsigned int, ColorAcc> kept;
    kept.reserve(vpMapPoints.size());
    for (ORB_SLAM3::MapPoint *pMP : vpMapPoints)
    {
        if (!pMP || pMP->isBad())
            continue;
        auto it = point_colors_.find(pMP->mnId);
        if (it != point_colors_.end())
            kept.emplace(it->first, it->second);
    }
    point_colors_.swap(kept);
    color_prune_size_ = std::max<size_t>(10000, 2 * point_colors_.size());
}

void Visualization::PublishMapPoints(ORB_SLAM3::System *pSLAM, const rclcpp::Time &stamp, bool anchor_to_origin_kf)
{
    const bool hasSubscribers = map_points_pub_->get_subscription_count() > 0;
    const bool needPrune = point_colors_.size() > color_prune_size_;
    if (!hasSubscribers && !needPrune)
        return;

    std::vector<ORB_SLAM3::MapPoint *> vpMapPoints = pSLAM->GetAllMapPoints();

    if (needPrune)
        PruneColors(vpMapPoints);
    if (!hasSubscribers)
        return;

    // World -> origin KF camera (identity unless anchoring). All points belong
    // to the active map, so any valid point gives access to it.
    Sophus::SE3f Tc0w;
    if (anchor_to_origin_kf)
    {
        ORB_SLAM3::KeyFrame *pKF0 = FindOriginKF(vpMapPoints);
        if (pKF0)
            Tc0w = pKF0->GetPose();
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = map_frame_id_;
    cloud.height = 1;
    cloud.is_bigendian = false;
    cloud.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
    modifier.resize(vpMapPoints.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_r(cloud, "r");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_g(cloud, "g");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_b(cloud, "b");

    size_t nValid = 0;
    for (ORB_SLAM3::MapPoint *pMP : vpMapPoints)
    {
        if (!pMP || pMP->isBad())
            continue;

        Eigen::Vector3f pos = Tc0w * pMP->GetWorldPos();
        if (!pos.allFinite())
            continue;

        *iter_x = pos.x();
        *iter_y = pos.y();
        *iter_z = pos.z();

        // Points never sampled stay white, as in the previous flat display.
        uint8_t r = 255, g = 255, b = 255;
        auto it = point_colors_.find(pMP->mnId);
        if (it != point_colors_.end() && it->second.n > 0)
        {
            const ColorAcc &acc = it->second;
            r = static_cast<uint8_t>(acc.sum_r / acc.n);
            g = static_cast<uint8_t>(acc.sum_g / acc.n);
            b = static_cast<uint8_t>(acc.sum_b / acc.n);
        }
        *iter_r = r;
        *iter_g = g;
        *iter_b = b;

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_r;
        ++iter_g;
        ++iter_b;
        ++nValid;
    }

    // Shrink the cloud down to the number of valid points actually written.
    modifier.resize(nValid);

    map_points_pub_->publish(cloud);
}

void Visualization::PublishOdometry(ORB_SLAM3::System *pSLAM, const Sophus::SE3f &Tcw, const rclcpp::Time &stamp, bool anchor_to_origin_kf)
{
    if (pSLAM->GetTrackingState() != ORB_SLAM3::Tracking::OK)
        return;

    // The points tracked in this frame belong to the active map.
    ORB_SLAM3::KeyFrame *pKF0 = FindOriginKF(pSLAM->GetTrackedMapPoints());
    if (!pKF0)
        return;

    // New map (reset or new Atlas map): its origin is a different frame, so
    // the previous path is no longer comparable.
    if (pKF0 != path_origin_kf_)
    {
        path_.poses.clear();
        path_origin_kf_ = pKF0;
    }

    Sophus::SE3f Twc = Tcw.inverse();
    if (anchor_to_origin_kf)
        Twc = pKF0->GetPose() * Twc;

    const Eigen::Vector3f t = Twc.translation();
    const Eigen::Quaternionf q = Twc.unit_quaternion();
    if (!t.allFinite() || !q.coeffs().allFinite())
        return;

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = map_frame_id_;
    odom.child_frame_id = image_frame_id_;
    odom.pose.pose.position.x = t.x();
    odom.pose.pose.position.y = t.y();
    odom.pose.pose.position.z = t.z();
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom_pub_->publish(odom);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = odom.header;
    pose.pose = odom.pose.pose;
    path_.header.stamp = stamp;
    path_.poses.push_back(pose);
    path_pub_->publish(path_);
}

void Visualization::DrawTrackedFeatures(cv::Mat &im, ORB_SLAM3::System *pSLAM)
{
    // Features of the current frame matched to map points (the ones Pangolin's
    // FrameDrawer marks in green). Green is the same in RGB and BGR order.
    const std::vector<cv::KeyPoint> vKeys = pSLAM->GetTrackedKeyPointsUn();
    const std::vector<ORB_SLAM3::MapPoint *> vpMPs = pSLAM->GetTrackedMapPoints();
    const size_t n = std::min(vKeys.size(), vpMPs.size());
    for (size_t i = 0; i < n; ++i)
    {
        if (vpMPs[i] && !vpMPs[i]->isBad())
            cv::circle(im, vKeys[i].pt, 3, cv::Scalar(0, 255, 0), -1);
    }
}

void Visualization::PublishCurrentFrame(const cv::Mat &image, const rclcpp::Time &stamp, const std::string &encoding,
                                        ORB_SLAM3::System *pSLAM)
{
    if (current_frame_pub_->get_subscription_count() == 0)
        return;

    if (image.empty())
        return;

    std_msgs::msg::Header header;
    header.stamp = stamp;
    header.frame_id = image_frame_id_;

    if (!pSLAM || image.depth() != CV_8U)
    {
        cv_bridge::CvImage cv_image(header, encoding, image);
        current_frame_pub_->publish(*cv_image.toImageMsg());
        return;
    }

    // Draw on a 3-channel copy so the green dots are visible.
    cv::Mat im;
    std::string outEncoding = encoding;
    const bool rgbOrder = encoding.rfind("rgb", 0) == 0;
    if (image.channels() == 1)
    {
        cv::cvtColor(image, im, cv::COLOR_GRAY2BGR);
        outEncoding = "bgr8";
    }
    else if (image.channels() == 4)
    {
        cv::cvtColor(image, im, rgbOrder ? cv::COLOR_RGBA2RGB : cv::COLOR_BGRA2BGR);
        outEncoding = rgbOrder ? "rgb8" : "bgr8";
    }
    else
    {
        im = image.clone();
    }

    DrawTrackedFeatures(im, pSLAM);

    cv_bridge::CvImage cv_image(header, outEncoding, im);
    current_frame_pub_->publish(*cv_image.toImageMsg());
}

}  // namespace orbslam3_ros2
