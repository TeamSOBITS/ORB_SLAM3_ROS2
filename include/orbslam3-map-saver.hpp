#ifndef __ORBSLAM3_MAP_SAVER_HPP__
#define __ORBSLAM3_MAP_SAVER_HPP__

#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "orbslam3/srv/save_map.hpp"

#include "System.h"

namespace orbslam3_ros2
{

// Shared map saving for all four SLAM nodes (mono / rgbd / stereo / stereo-inertial).
//
//  - /orbslam3/save_map : orbslam3/srv/SaveMap.
//                         Writes <map_dir>/<map_name>.osa (the whole Atlas,
//                         via System::SaveMap) and <map_dir>/<map_name>.yaml,
//                         a copy of the settings YAML with
//                         System.LoadAtlasFromFile pointing at the saved map
//                         (and System.SaveAtlasToFile removed), so launching
//                         with config_file:=<map_dir>/<map_name>.yaml reloads it.
//
// The nodes must hold TrackMutex() while calling SLAM->Track*() (and reading
// the map for visualization), so a save never runs concurrently with tracking.
// The service has its own callback group: with a MultiThreadedExecutor the
// node's sensor callbacks keep buffering while a save is in progress.
class MapSaver
{
public:
    MapSaver(
        rclcpp::Node *node,
        ORB_SLAM3::System *pSLAM,
        const std::string &settings_file,
        const std::string &service_name = "/orbslam3/save_map");

    std::mutex &TrackMutex() { return track_mutex_; }

private:
    using SaveMapSrv = orbslam3::srv::SaveMap;

    void HandleSaveMap(
        const std::shared_ptr<SaveMapSrv::Request> request,
        std::shared_ptr<SaveMapSrv::Response> response);

    // Copies settings_file_ to yaml_path with System.LoadAtlasFromFile set to
    // osa_path_no_ext. Returns false with a reason in err on failure.
    bool WriteSettingsCopy(
        const std::string &yaml_path,
        const std::string &osa_path_no_ext,
        std::string &err) const;

    rclcpp::Node *node_;
    ORB_SLAM3::System *slam_;
    std::string settings_file_;
    std::mutex track_mutex_;
    rclcpp::CallbackGroup::SharedPtr callback_group_;
    rclcpp::Service<SaveMapSrv>::SharedPtr service_;
};

// Reads the node parameter `localization_only` (default false). If true, the
// map loaded via System.LoadAtlasFromFile (e.g. a <name>.yaml written by
// /orbslam3/save_map) is used as a fixed map: System::LocalizeInLoadedMap()
// switches SLAM to localization mode, so camera frames are only matched
// against it and it is never modified. Call from the node constructor, before
// the first Track*(). On failure the error is logged and rclcpp is shut down.
// Returns whether localization mode is active.
bool SetupLocalizationMode(rclcpp::Node *node, ORB_SLAM3::System *pSLAM);

}  // namespace orbslam3_ros2

#endif
