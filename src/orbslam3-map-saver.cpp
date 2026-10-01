#include "orbslam3-map-saver.hpp"

#include <filesystem>
#include <fstream>

namespace orbslam3_ros2
{

namespace fs = std::filesystem;

MapSaver::MapSaver(
    rclcpp::Node *node,
    ORB_SLAM3::System *pSLAM,
    const std::string &settings_file,
    const std::string &service_name)
:   node_(node),
    slam_(pSLAM),
    settings_file_(settings_file)
{
    callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    service_ = node_->create_service<SaveMapSrv>(
        service_name,
        std::bind(&MapSaver::HandleSaveMap, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        callback_group_);
}

void MapSaver::HandleSaveMap(
    const std::shared_ptr<SaveMapSrv::Request> request,
    std::shared_ptr<SaveMapSrv::Response> response)
{
    response->success = false;

    std::string name = request->map_name;
    if (name.size() > 4 && name.compare(name.size() - 4, 4, ".osa") == 0)
        name.resize(name.size() - 4);
    if (name.empty() || name.find('/') != std::string::npos || name == "." || name == "..")
    {
        response->message = "invalid map name '" + request->map_name + "'";
        RCLCPP_ERROR(node_->get_logger(), "save_map: %s", response->message.c_str());
        return;
    }
    if (request->map_dir.empty())
    {
        response->message = "map_dir is empty";
        RCLCPP_ERROR(node_->get_logger(), "save_map: %s", response->message.c_str());
        return;
    }

    std::error_code ec;
    const fs::path dir = fs::absolute(request->map_dir, ec).lexically_normal();
    fs::create_directories(dir, ec);
    if (ec)
    {
        response->message = "cannot create '" + dir.string() + "': " + ec.message();
        RCLCPP_ERROR(node_->get_logger(), "save_map: %s", response->message.c_str());
        return;
    }

    const std::string path_no_ext = (dir / name).string();
    const std::string osa_path = path_no_ext + ".osa";
    const std::string yaml_path = path_no_ext + ".yaml";

    RCLCPP_INFO(node_->get_logger(), "Saving map to %s ...", osa_path.c_str());
    std::string err;
    bool ok;
    {
        std::lock_guard<std::mutex> lock(track_mutex_);
        ok = slam_->SaveMap(path_no_ext, err);
    }
    if (!ok)
    {
        response->message = "map not saved: " + err;
        RCLCPP_ERROR(node_->get_logger(), "save_map: %s", response->message.c_str());
        return;
    }

    if (!WriteSettingsCopy(yaml_path, path_no_ext, err))
    {
        response->osa_path = osa_path;
        response->message = "map saved to " + osa_path + " but the settings copy failed: " + err;
        RCLCPP_ERROR(node_->get_logger(), "save_map: %s", response->message.c_str());
        return;
    }

    response->success = true;
    response->osa_path = osa_path;
    response->yaml_path = yaml_path;
    response->message = "saved " + osa_path + " and " + yaml_path;
    RCLCPP_INFO(node_->get_logger(), "save_map: %s", response->message.c_str());
}

bool MapSaver::WriteSettingsCopy(
    const std::string &yaml_path,
    const std::string &osa_path_no_ext,
    std::string &err) const
{
    std::ifstream in(settings_file_);
    if (!in)
    {
        err = "cannot read settings file '" + settings_file_ + "'";
        return false;
    }

    std::ofstream out(yaml_path, std::ios::trunc);
    if (!out)
    {
        err = "cannot write '" + yaml_path + "'";
        return false;
    }

    // Drop any existing load/save entries (commented-out ones are kept).
    std::string line;
    while (std::getline(in, line))
    {
        const auto first = line.find_first_not_of(" \t");
        const std::string body = (first == std::string::npos) ? "" : line.substr(first);
        if (body.rfind("System.LoadAtlasFromFile", 0) == 0 ||
            body.rfind("System.SaveAtlasToFile", 0) == 0)
            continue;
        out << line << '\n';
    }

    out << "\n"
        << "#--------------------------------------------------------------------------------------------\n"
        << "# Map saved by /orbslam3/save_map from " << settings_file_ << "\n"
        << "#--------------------------------------------------------------------------------------------\n"
        << "System.LoadAtlasFromFile: \"" << osa_path_no_ext << "\"\n";

    out.close();
    if (out.fail())
    {
        err = "failed to write '" + yaml_path + "'";
        return false;
    }
    return true;
}

bool SetupLocalizationMode(rclcpp::Node *node, ORB_SLAM3::System *pSLAM)
{
    if (!node->declare_parameter<bool>("localization_only", false))
        return false;

    std::string err;
    if (!pSLAM->LocalizeInLoadedMap(err))
    {
        RCLCPP_FATAL(node->get_logger(), "localization_only: %s", err.c_str());
        rclcpp::shutdown();
        return false;
    }
    RCLCPP_INFO(node->get_logger(),
        "localization_only: matching camera frames against the loaded map (map is fixed). "
        "/orbslam3/odom is published once the camera is relocalized in it.");
    return true;
}

}  // namespace orbslam3_ros2
