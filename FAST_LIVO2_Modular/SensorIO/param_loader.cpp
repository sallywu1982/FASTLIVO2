#include <livo/param_loader.hpp>
#include "calib_stream_loader.h"

#include <yaml-cpp/yaml.h>
#include <ros/ros.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace livo {

namespace {

namespace fs = std::filesystem;

std::string to_lower_copy(std::string s) {
    for (char &c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

YAML::Node load_yaml_unicode(const std::string &path) {
    const fs::path p = livo::io::path_from_str(path);
    std::ifstream fin(p, std::ios::binary);
    if (!fin) {
        throw std::runtime_error("Cannot open YAML config file: " + path);
    }
    return YAML::Load(fin);
}

void flatten(const YAML::Node &node, const std::string &prefix) {
    if (!node || !node.IsMap()) return;
    for (const auto &kv : node) {
        const std::string key = prefix + kv.first.as<std::string>();
        const YAML::Node &v = kv.second;
        if (v.IsMap()) {
            flatten(v, key + "/");
        } else if (v.IsSequence()) {
            std::ostringstream oss;
            oss << "[";
            for (size_t i = 0; i < v.size(); ++i) {
                if (i) oss << ",";
                oss << v[i].as<double>();
            }
            oss << "]";
            ros::NodeHandle::store()[key] = oss.str();
        } else if (v.IsScalar()) {
            ros::NodeHandle::store()[key] = v.as<std::string>();
        }
    }
}

void set_kv(const std::string &prefix, const char *rel_key, const char *val) {
    ros::NodeHandle::store()[prefix + rel_key] = val;
}

void apply_presets_from_node(const YAML::Node &root, const std::string &prefix) {
    if (!root || !root.IsMap()) return;
    const YAML::Node preset = root["preset"];
    if (!preset || !preset.IsMap()) return;

    if (preset["mode"] && preset["mode"].IsScalar()) {
        const std::string mode = to_lower_copy(preset["mode"].as<std::string>());
        if (mode == "livo") {
            set_kv(prefix, "common/lidar_en", "1");
            set_kv(prefix, "common/img_en", "1");
            set_kv(prefix, "imu/imu_en", "true");
        } else if (mode == "lio") {
            set_kv(prefix, "common/lidar_en", "1");
            set_kv(prefix, "common/img_en", "0");
            set_kv(prefix, "imu/imu_en", "true");
        } else if (mode == "lo") {
            set_kv(prefix, "common/lidar_en", "1");
            set_kv(prefix, "common/img_en", "0");
            set_kv(prefix, "imu/imu_en", "false");
        } else {
            throw std::runtime_error("Unknown preset/mode: '" + mode + "' (expected livo | lio | lo)");
        }
    }

    if (preset["scene"] && preset["scene"].IsScalar()) {
        const std::string scene = to_lower_copy(preset["scene"].as<std::string>());
        if (scene == "indoor") {
            set_kv(prefix, "adaptive/scene_adapt_en", "false");
            set_kv(prefix, "preprocess/filter_size_surf", "0.03");
            set_kv(prefix, "preprocess/blind", "0.3");
            set_kv(prefix, "preprocess/max_range", "0.0");
            set_kv(prefix, "lio/voxel_size", "0.2");
            set_kv(prefix, "lio/max_layer", "2");
            set_kv(prefix, "lio/min_eigen_value", "0.0025");
            set_kv(prefix, "lio/max_points_num", "100");
            set_kv(prefix, "lio/max_iterations", "20");
            set_kv(prefix, "vio/img_point_cov", "1000");
            set_kv(prefix, "vio/max_iterations", "15");
        } else if (scene == "outdoor") {
            set_kv(prefix, "adaptive/scene_adapt_en", "false");
            set_kv(prefix, "preprocess/filter_size_surf", "0.1");
            set_kv(prefix, "preprocess/blind", "0.6");
            set_kv(prefix, "preprocess/max_range", "0.0");
            set_kv(prefix, "lio/voxel_size", "0.5");
            set_kv(prefix, "lio/max_layer", "2");
            set_kv(prefix, "lio/min_eigen_value", "0.005");
            set_kv(prefix, "lio/max_points_num", "50");
            set_kv(prefix, "lio/max_iterations", "10");
            set_kv(prefix, "vio/img_point_cov", "200");
            set_kv(prefix, "vio/max_iterations", "5");
        } else if (scene == "auto") {
            set_kv(prefix, "adaptive/scene_adapt_en", "true");
            set_kv(prefix, "preprocess/filter_size_surf", "0.05");
            set_kv(prefix, "preprocess/blind", "0.3");
            set_kv(prefix, "preprocess/max_range", "0.0");
            set_kv(prefix, "lio/voxel_size", "0.5");
            set_kv(prefix, "lio/max_layer", "2");
            set_kv(prefix, "lio/min_eigen_value", "0.0025");
            set_kv(prefix, "lio/max_points_num", "80");
            set_kv(prefix, "lio/max_iterations", "15");
            set_kv(prefix, "vio/img_point_cov", "1000");
            set_kv(prefix, "vio/max_iterations", "10");
        } else {
            throw std::runtime_error("Unknown preset/scene: '" + scene + "' (expected auto | indoor | outdoor)");
        }
    }
}

std::string auto_find_base_defaults(const LayeredConfigSpec &spec) {
    if (!spec.base_path.empty()) return spec.base_path;
    std::vector<fs::path> candidates;
    if (!spec.device_path.empty()) {
        const fs::path dp = livo::io::path_from_str(spec.device_path).parent_path();
        candidates.push_back(dp.parent_path() / L"base_defaults.yaml");
        candidates.push_back(dp / L"base_defaults.yaml");
    }
    if (!spec.run_path.empty()) {
        const fs::path rp = livo::io::path_from_str(spec.run_path).parent_path();
        candidates.push_back(rp / L"base_defaults.yaml");
        candidates.push_back(rp.parent_path() / L"base_defaults.yaml");
    }
    candidates.push_back(fs::path(L"Config") / L"base_defaults.yaml");

    std::error_code ec;
    for (const fs::path &c : candidates) {
        if (fs::exists(c, ec) && fs::is_regular_file(c, ec)) {
            return livo::io::path_to_utf8(c);
        }
    }
    return std::string();
}

bool is_yaml_bare_scalar(const std::string &v) {
    if (v.empty()) return false;
    if (v == "true" || v == "false") return true;
    if (v.front() == '[' && v.back() == ']') return true;
    char *endp = nullptr;
    std::strtod(v.c_str(), &endp);
    return endp != nullptr && *endp == '\0';
}

std::string format_yaml_value(const std::string &v) {
    if (is_yaml_bare_scalar(v)) return v;
    std::string esc;
    esc.reserve(v.size() + 2);
    esc.push_back('"');
    for (char c : v) {
        if (c == '\\' || c == '"') esc.push_back('\\');
        esc.push_back(c);
    }
    esc.push_back('"');
    return esc;
}

} // namespace

void load_ros_params(const std::string &path, const std::string &prefix) {
    const YAML::Node root = load_yaml_unicode(path);
    apply_presets_from_node(root, prefix);
    flatten(root, prefix);
}

void clear_ros_params() {
    ros::NodeHandle::store().clear();
}

void load_layered_params(const LayeredConfigSpec &spec, const std::string &prefix) {
    const bool use_layered = !spec.base_path.empty() || !spec.device_path.empty() || !spec.run_path.empty();
    if (use_layered) {
        const std::string base = auto_find_base_defaults(spec);
        if (!base.empty()) {
            std::printf("[Config] Layer1 底座默认: %s\n", base.c_str());
            flatten(load_yaml_unicode(base), prefix);
        }
        if (!spec.device_path.empty()) {
            std::printf("[Config] Layer2 设备档案: %s\n", spec.device_path.c_str());
            flatten(load_yaml_unicode(spec.device_path), prefix);
        }
        if (!spec.run_path.empty()) {
            std::printf("[Config] Layer3 任务配置: %s\n", spec.run_path.c_str());
            const YAML::Node run_node = load_yaml_unicode(spec.run_path);
            apply_presets_from_node(run_node, prefix);
            flatten(run_node, prefix);
        }
    }
    if (!spec.legacy_params_path.empty()) {
        load_ros_params(spec.legacy_params_path, prefix);
    }
    if (!spec.legacy_camera_path.empty()) {
        load_ros_params(spec.legacy_camera_path, prefix);
    }
}

bool save_effective_params(const std::string &out_yaml_path, const std::string &prefix) {
    if (out_yaml_path.empty()) return false;
    const fs::path dst = livo::io::path_from_str(out_yaml_path);
    std::error_code ec;
    if (dst.has_parent_path()) {
        fs::create_directories(dst.parent_path(), ec);
    }
    std::ofstream fout(dst, std::ios::binary | std::ios::trunc);
    if (!fout) return false;

    std::map<std::string, std::string> top_level;
    std::map<std::string, std::map<std::string, std::string>> sections;
    for (const auto &kv : ros::NodeHandle::store()) {
        std::string key = kv.first;
        if (!prefix.empty() && key.compare(0, prefix.size(), prefix) == 0) {
            key.erase(0, prefix.size());
        }
        const size_t slash = key.find('/');
        if (slash == std::string::npos) {
            top_level[key] = kv.second;
        } else {
            sections[key.substr(0, slash)][key.substr(slash + 1)] = kv.second;
        }
    }

    fout << "# Auto-generated effective parameters snapshot (merged layers)\n";
    for (const auto &kv : top_level) {
        fout << kv.first << ": " << format_yaml_value(kv.second) << "\n";
    }
    for (const auto &sec : sections) {
        fout << "\n" << sec.first << ":\n";
        for (const auto &kv : sec.second) {
            fout << "  " << kv.first << ": " << format_yaml_value(kv.second) << "\n";
        }
    }
    return fout.good();
}

} // namespace livo
