#include "scene/obstacle_id.h"
#include "brs_experiment/scene_io.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <yaml-cpp/yaml.h>

namespace brs_experiment {
namespace {
bool ReadPose(const YAML::Node& node, Pose2d* pose) {
  if (!node || !node.IsMap()) return false;
  pose->x = node["x"].as<double>();
  pose->y = node["y"].as<double>();
  pose->yaw = node["yaw"].as<double>();
  return std::isfinite(pose->x) && std::isfinite(pose->y) && std::isfinite(pose->yaw);
}
YAML::Node WritePose(const Pose2d& pose) {
  YAML::Node n;
  n["x"] = pose.x; n["y"] = pose.y; n["yaw"] = pose.yaw;
  return n;
}
}  // namespace

bool LoadScene(const std::string& file, Scene* scene, std::string* error) {
  if (!scene) { if (error) *error = "null scene output"; return false; }
  try {
    const YAML::Node root = YAML::LoadFile(file);
    Scene value;
    if (root["task_id"]) value.task_id = root["task_id"].as<int>();
    if (root["frame_id"]) value.frame_id = root["frame_id"].as<std::string>();
    const auto map = root["map"];
    value.bounds = {{map["x_min"].as<double>(), map["x_max"].as<double>(),
                     map["y_min"].as<double>(), map["y_max"].as<double>()}};
    if (!ReadPose(root["start"], &value.start) ||
        !ReadPose(root["goal"], &value.goal)) {
      throw std::runtime_error("start/goal must contain x, y and yaw");
    }
    if (root["obstacles"]) {
      if (!root["obstacles"].IsSequence())
        throw std::runtime_error("obstacles must be a sequence");
      for (const auto& item : root["obstacles"]) {
        Obstacle o;
        o.id = item["id"].as<std::string>();
        o.x = item["x"].as<double>(); o.y = item["y"].as<double>();
        o.yaw = item["yaw"].as<double>();
        o.length = item["length"].as<double>();
        o.width = item["width"].as<double>();
        if (!std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.yaw) ||
            !std::isfinite(o.length) || !std::isfinite(o.width) ||
            o.length <= 0 || o.width <= 0)
          throw std::runtime_error("Invalid geometry: " + o.id);
        value.obstacles.push_back(o);
      }
    }
    scene::CheckObstacleIds(value.obstacles);
    for (double bound : value.bounds)
      if (!std::isfinite(bound)) throw std::runtime_error("Invalid map bounds");
    if (std::abs(value.bounds[0]) > 1e-12 ||
        std::abs(value.bounds[1] - 2.5) > 1e-12 ||
        std::abs(value.bounds[2]) > 1e-12 ||
        std::abs(value.bounds[3] - 4.5) > 1e-12 ||
        value.goal.x < value.bounds[0] || value.goal.x > value.bounds[1] ||
        value.goal.y < value.bounds[2] || value.goal.y > value.bounds[3])
      throw std::runtime_error("Invalid experiment bounds or goal outside the map");
    *scene = std::move(value);
    return true;
  } catch (const std::exception& e) {
    if (error) *error = "Cannot load scene '" + file + "': " + e.what();
    return false;
  }
}

bool SaveScene(const std::string& file, const Scene& scene, std::string* error) {
  try {
    const std::filesystem::path path(file);
    if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
    YAML::Node root;
    root["task_id"] = scene.task_id; root["frame_id"] = scene.frame_id;
    root["map"]["x_min"] = scene.bounds[0]; root["map"]["x_max"] = scene.bounds[1];
    root["map"]["y_min"] = scene.bounds[2]; root["map"]["y_max"] = scene.bounds[3];
    root["start"] = WritePose(scene.start); root["goal"] = WritePose(scene.goal);
    scene::CheckObstacleIds(scene.obstacles);
    root["obstacles"] = YAML::Node(YAML::NodeType::Sequence);
    for (const auto& o : scene.obstacles) {
      YAML::Node n; n["id"] = o.id; n["x"] = o.x; n["y"] = o.y;
      n["yaw"] = o.yaw; n["length"] = o.length; n["width"] = o.width;
      root["obstacles"].push_back(n);
    }
    std::ofstream stream(file);
    if (!stream) throw std::runtime_error("cannot create file");
    YAML::Emitter emitter; emitter.SetDoublePrecision(17); emitter << root;
    stream << emitter.c_str() << '\n';
    if (!stream) throw std::runtime_error("write failed");
    return true;
  } catch (const std::exception& e) {
    if (error) *error = "Cannot save scene '" + file + "': " + e.what();
    return false;
  }
}
}  // namespace brs_experiment
