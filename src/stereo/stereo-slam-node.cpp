#include "stereo-slam-node.hpp"

#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <cmath>
#include <cstdint>
#include <vector>

using std::placeholders::_1;
using std::placeholders::_2;

StereoSlamNode::StereoSlamNode(
    ORB_SLAM3::System* pSLAM,
    const string &strSettingsFile,
    const string &strDoRectify)
: Node("ORB_SLAM3_ROS2"),
  m_SLAM(pSLAM)
{
    map_frame_id_ = this->declare_parameter<std::string>("map_frame_id", "orbslam3_map");
    camera_frame_id_ = this->declare_parameter<std::string>("camera_frame_id", "orbslam3_camera");
    odom_pub = this->create_publisher<nav_msgs::msg::Odometry>(
        "/stereo_slam/odom",
        10
    );

    path_pub = this->create_publisher<nav_msgs::msg::Path>(
        "/stereo_slam/path",
        10
    );

    map_points_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/stereo_slam/points",
        10
    );

    m_visualization = std::make_shared<orbslam3_ros2::Visualization>(
        this, "/orbslam3/map_points", "/orbslam3/current_frame",
        map_frame_id_, camera_frame_id_);
    m_mapSaver = std::make_shared<orbslam3_ros2::MapSaver>(this, m_SLAM, strSettingsFile);
    orbslam3_ros2::SetupLocalizationMode(this, m_SLAM);

    slam_path.header.frame_id = map_frame_id_;

    stringstream ss(strDoRectify);
    ss >> boolalpha >> doRectify;

    if (doRectify)
    {
        cv::FileStorage fsSettings(
            strSettingsFile,
            cv::FileStorage::READ
        );

        if (!fsSettings.isOpened())
        {
            cerr << "ERROR: Wrong path to settings" << endl;
            assert(0);
        }

        cv::Mat K_l, K_r, P_l, P_r, R_l, R_r, D_l, D_r;

        fsSettings["LEFT.K"] >> K_l;
        fsSettings["RIGHT.K"] >> K_r;

        fsSettings["LEFT.P"] >> P_l;
        fsSettings["RIGHT.P"] >> P_r;

        fsSettings["LEFT.R"] >> R_l;
        fsSettings["RIGHT.R"] >> R_r;

        fsSettings["LEFT.D"] >> D_l;
        fsSettings["RIGHT.D"] >> D_r;

        int rows_l = fsSettings["LEFT.height"];
        int cols_l = fsSettings["LEFT.width"];
        int rows_r = fsSettings["RIGHT.height"];
        int cols_r = fsSettings["RIGHT.width"];

        if (
            K_l.empty() ||
            K_r.empty() ||
            P_l.empty() ||
            P_r.empty() ||
            R_l.empty() ||
            R_r.empty() ||
            D_l.empty() ||
            D_r.empty() ||
            rows_l == 0 ||
            rows_r == 0 ||
            cols_l == 0 ||
            cols_r == 0
        )
        {
            cerr << "ERROR: Calibration parameters to rectify stereo are missing!" << endl;
            assert(0);
        }

        cv::initUndistortRectifyMap(
            K_l,
            D_l,
            R_l,
            P_l.rowRange(0, 3).colRange(0, 3),
            cv::Size(cols_l, rows_l),
            CV_32F,
            M1l,
            M2l
        );

        cv::initUndistortRectifyMap(
            K_r,
            D_r,
            R_r,
            P_r.rowRange(0, 3).colRange(0, 3),
            cv::Size(cols_r, rows_r),
            CV_32F,
            M1r,
            M2r
        );
    }

    left_sub = std::make_shared<
        message_filters::Subscriber<ImageMsg>
    >(
        this,
        "camera/left"
    );

    right_sub = std::make_shared<
        message_filters::Subscriber<ImageMsg>
    >(
        this,
        "camera/right"
    );

    syncApproximate =
        std::make_shared<
            message_filters::Synchronizer<approximate_sync_policy>
        >(
            approximate_sync_policy(10),
            *left_sub,
            *right_sub
        );

    syncApproximate->registerCallback(
        &StereoSlamNode::GrabStereo,
        this
    );
}

StereoSlamNode::~StereoSlamNode()
{
    m_SLAM->Shutdown();

    m_SLAM->SaveKeyFrameTrajectoryTUM(
        "KeyFrameTrajectory.txt"
    );
}

void StereoSlamNode::GrabStereo(
    const ImageMsg::SharedPtr msgLeft,
    const ImageMsg::SharedPtr msgRight)
{
    RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "Stereo timestamp: L=%u.%09u R=%u.%09u",
        msgLeft->header.stamp.sec,
        msgLeft->header.stamp.nanosec,
        msgRight->header.stamp.sec,
        msgRight->header.stamp.nanosec
    );

    try
    {
        cv_ptrLeft = cv_bridge::toCvShare(msgLeft);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(
            this->get_logger(),
            "cv_bridge exception: %s",
            e.what()
        );
        return;
    }

    try
    {
        cv_ptrRight = cv_bridge::toCvShare(msgRight);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(
            this->get_logger(),
            "cv_bridge exception: %s",
            e.what()
        );
        return;
    }

    Sophus::SE3f Tcw;

    cv::Mat imLeft;
    cv::Mat imRight;

    if (doRectify)
    {
        cv::remap(
            cv_ptrLeft->image,
            imLeft,
            M1l,
            M2l,
            cv::INTER_LINEAR
        );

        cv::remap(
            cv_ptrRight->image,
            imRight,
            M1r,
            M2r,
            cv::INTER_LINEAR
        );
    }
    else
    {
        imLeft = cv_ptrLeft->image;
        imRight = cv_ptrRight->image;
    }

    // Held until the map has been read for visualization; /orbslam3/save_map
    // takes it too.
    std::lock_guard<std::mutex> lock(m_mapSaver->TrackMutex());
    Tcw = m_SLAM->TrackStereo(
        imLeft,
        imRight,
        Utility::StampToSec(msgLeft->header.stamp)
    );

    m_visualization->UpdateMapPointColors(imLeft, cv_ptrLeft->encoding, m_SLAM);
    m_visualization->PublishCurrentFrame(imLeft, msgLeft->header.stamp, cv_ptrLeft->encoding, m_SLAM);
    m_visualization->PublishMapPoints(m_SLAM, msgLeft->header.stamp);
    m_visualization->PublishOdometry(m_SLAM, Tcw, msgLeft->header.stamp);

    Sophus::SE3f Twc = Tcw.inverse();

    Eigen::Vector3f t = Twc.translation();
    Eigen::Quaternionf q(Twc.rotationMatrix());

    nav_msgs::msg::Odometry odom;

    odom.header.stamp = msgLeft->header.stamp;
    odom.header.frame_id = map_frame_id_;
    odom.child_frame_id = camera_frame_id_;

    odom.pose.pose.position.x = t.x();
    odom.pose.pose.position.y = t.y();
    odom.pose.pose.position.z = t.z();

    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();

    odom_pub->publish(odom);

    geometry_msgs::msg::PoseStamped pose_stamped;

    pose_stamped.header.stamp = msgLeft->header.stamp;
    pose_stamped.header.frame_id = map_frame_id_;

    pose_stamped.pose.position.x = t.x();
    pose_stamped.pose.position.y = t.y();
    pose_stamped.pose.position.z = t.z();

    pose_stamped.pose.orientation.x = q.x();
    pose_stamped.pose.orientation.y = q.y();
    pose_stamped.pose.orientation.z = q.z();
    pose_stamped.pose.orientation.w = q.w();

    slam_path.header.stamp = msgLeft->header.stamp;

    slam_path.poses.push_back(
        pose_stamped
    );

    path_pub->publish(slam_path);

    std::vector<ORB_SLAM3::MapPoint*> map_points =
        m_SLAM->GetTrackedMapPoints();

    std::vector<Eigen::Vector3f> valid_points;

    std::vector<cv::Vec3b> valid_colors;

    valid_points.reserve(
        map_points.size()
    );

    valid_colors.reserve(
        map_points.size()
    );

    Eigen::Matrix3f Rcw =
        Tcw.rotationMatrix();

    Eigen::Vector3f tcw =
        Tcw.translation();

    Eigen::Matrix3f R_center_cam;

    R_center_cam =
        Eigen::AngleAxisf(
            static_cast<float>(M_PI / 2.0),
            Eigen::Vector3f::UnitZ()
        ).toRotationMatrix();

    Eigen::Vector3f t_center_cam(
        -0.025f,
        0.0f,
        0.0f
    );

    for (auto* map_point : map_points)
    {
        if (map_point == nullptr)
        {
            continue;
        }

        if (map_point->isBad())
        {
            continue;
        }

        Eigen::Vector3f position =
            map_point->GetWorldPos();

        if (!std::isfinite(position.x()) ||
            !std::isfinite(position.y()) ||
            !std::isfinite(position.z()))
        {
            continue;
        }

        Eigen::Vector3f point_camera =
            Rcw * position + tcw;

        Eigen::Vector3f point_center =
            R_center_cam.transpose() *
            (point_camera - t_center_cam);

        if (!std::isfinite(point_center.x()) ||
            !std::isfinite(point_center.y()) ||
            !std::isfinite(point_center.z()))
        {
            continue;
        }

        cv::Vec3b color(
            255,
            255,
            255
        );

        valid_points.push_back(
            point_center
        );

        valid_colors.push_back(
            color
        );
    }

    sensor_msgs::msg::PointCloud2 cloud;

    cloud.header.stamp =
        msgLeft->header.stamp;

    cloud.header.frame_id =
        "stereo_center";

    cloud.height = 1;

    cloud.width =
        valid_points.size();

    cloud.is_bigendian = false;

    cloud.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(
        cloud
    );

    modifier.setPointCloud2Fields(
        4,
        "x",
        1,
        sensor_msgs::msg::PointField::FLOAT32,
        "y",
        1,
        sensor_msgs::msg::PointField::FLOAT32,
        "z",
        1,
        sensor_msgs::msg::PointField::FLOAT32,
        "rgb",
        1,
        sensor_msgs::msg::PointField::UINT32
    );

    modifier.resize(
        valid_points.size()
    );

    sensor_msgs::PointCloud2Iterator<float> iter_x(
        cloud,
        "x"
    );

    sensor_msgs::PointCloud2Iterator<float> iter_y(
        cloud,
        "y"
    );

    sensor_msgs::PointCloud2Iterator<float> iter_z(
        cloud,
        "z"
    );

    sensor_msgs::PointCloud2Iterator<uint32_t> iter_rgb(
        cloud,
        "rgb"
    );

    for (size_t i = 0; i < valid_points.size(); ++i)
    {
        const auto& position =
            valid_points[i];

        const auto& color =
            valid_colors[i];

        *iter_x =
            position.x();

        *iter_y =
            position.y();

        *iter_z =
            position.z();

        uint32_t r =
            static_cast<uint32_t>(
                color[2]
            );

        uint32_t g =
            static_cast<uint32_t>(
                color[1]
            );

        uint32_t b =
            static_cast<uint32_t>(
                color[0]
            );

        *iter_rgb =
            (r << 16) |
            (g << 8) |
            b;

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_rgb;
    }

    map_points_pub->publish(
        cloud
    );
}
