#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <ros/console.h>
#include <vikit/camera_loader.h>

#include <livo/param_loader.hpp>
#include "calib_stream_loader.h"
#include "SceneAdapter.h"

namespace fs = std::filesystem;

namespace {

int g_failures = 0;

void expect(bool cond, const char *msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    }
}

fs::path config_dir() {
    return fs::path(__FILE__).parent_path().parent_path() / "Config";
}

void test_layered_override_and_camera() {
    livo::clear_ros_params();
    const fs::path cfg = config_dir();
    const fs::path tmp_run = fs::path("D:/Stone/WorkSpace_AntiGravity/06_FAST-LIVO2/test_run_override.yaml");
    std::error_code ec;
    fs::create_directories(tmp_run.parent_path(), ec);
    {
        std::ofstream fout(tmp_run, std::ios::binary | std::ios::trunc);
        fout << "preset:\n"
             << "  mode: \"lio\"\n"
             << "  scene: \"outdoor\"\n"
             << "evo:\n"
             << "  seq_name: \"unit_override\"\n"
             << "vio:\n"
             << "  img_point_cov: 333\n";
    }

    livo::LayeredConfigSpec spec;
    spec.device_path = livo::io::path_to_utf8(cfg / "devices" / "203G_26076410.yaml");
    spec.run_path = livo::io::path_to_utf8(tmp_run);
    livo::load_layered_params(spec, "laserMapping/");

    ros::NodeHandle nh;
    // Layer 1 base_defaults inherited
    expect(nh.param<int>("lio/max_voxel_capacity", 0) == 4000000, "base_defaults lio/max_voxel_capacity loaded");
    // Layer 2 device profile applied
    expect(nh.param<int>("preprocess/scan_line", 0) == 4, "device 203G scan_line=4");
    // Layer 3 preset/mode=lio applied
    expect(nh.param<int>("common/img_en", -1) == 0, "preset mode=lio sets img_en=0");
    expect(nh.param<bool>("imu/imu_en", false) == true, "preset mode=lio keeps imu_en=true");
    // Layer 3 preset/scene=outdoor applied
    expect(std::fabs(nh.param<double>("lio/voxel_size", 0.0) - 0.5) < 1e-9, "preset scene=outdoor sets voxel_size=0.5");
    expect(std::fabs(nh.param<double>("lio/min_eigen_value", 0.0) - 0.005) < 1e-9, "preset scene=outdoor sets min_eigen_value=0.005");
    expect(!nh.param<bool>("adaptive/scene_adapt_en", true), "preset scene=outdoor disables scene_adapt_en");
    // Explicit run.yaml override beats preset/scene=outdoor (which sets 200)
    expect(std::fabs(nh.param<double>("vio/img_point_cov", 0.0) - 333.0) < 1e-9, "explicit run override beats preset");
    expect(nh.param<std::string>("evo/seq_name", "") == "unit_override", "explicit evo/seq_name applied");

    // Unified single-file device loads vikit camera cleanly without --camera
    vk::AbstractCamera *cam = nullptr;
    expect(vk::camera_loader::loadFromRosNs("laserMapping", cam) && cam != nullptr,
           "203G single-file device loads camera intrinsics");
    if (cam) {
        expect(cam->width() == 640 && cam->height() == 540, "203G scaled pinhole 640x540");
        delete cam;
    }

    // Save effective snapshot and verify reload
    const fs::path snap = fs::path("D:/Stone/WorkSpace_AntiGravity/06_FAST-LIVO2/test_effective_params.yaml");
    expect(livo::save_effective_params(livo::io::path_to_utf8(snap), "laserMapping/"),
           "save_effective_params succeeded");
    livo::clear_ros_params();
    livo::load_ros_params(livo::io::path_to_utf8(snap), "laserMapping/");
    expect(std::fabs(nh.param<double>("vio/img_point_cov", 0.0) - 333.0) < 1e-9, "effective snapshot reloads identically");
    expect(nh.param<std::string>("evo/seq_name", "") == "unit_override", "effective snapshot string reloads");
    std::printf("[ConfigAdaptTests] PASS 3-layer override, 203G single-file camera & snapshot\n");
}

void test_133g_device_and_auto_preset() {
    livo::clear_ros_params();
    const fs::path cfg = config_dir();
    livo::LayeredConfigSpec spec;
    spec.device_path = livo::io::path_to_utf8(cfg / "devices" / "133G_26086449.yaml");
    spec.run_path = livo::io::path_to_utf8(cfg / "run.yaml");
    livo::load_layered_params(spec, "laserMapping/");

    ros::NodeHandle nh;
    expect(nh.param<bool>("adaptive/scene_adapt_en", false), "Config/run.yaml preset scene=auto enables adaptation");
    expect(std::fabs(nh.param<double>("lio/voxel_size", 0.0) - 0.5) < 1e-9, "scene=auto initial voxel_size=0.5");
    expect(nh.param<int>("lio/max_layer", 0) == 2, "scene=auto sets max_layer=2");
    expect(nh.param<int>("preprocess/scan_line", 0) == 32, "133G device scan_line=32 preserved");
    std::vector<double> m2b_t;
    nh.param<std::vector<double>>("raw_calib/motor_to_body_t", m2b_t, std::vector<double>());
    expect(m2b_t.size() == 3 && std::fabs(m2b_t[1] - 0.109) < 1e-6, "133G device motor_to_body_t loaded");

    vk::AbstractCamera *cam = nullptr;
    expect(vk::camera_loader::loadFromRosNs("laserMapping", cam) && cam != nullptr,
           "133G single-file device loads camera intrinsics");
    delete cam;

    // Invalid preset must throw
    const fs::path bad_run = fs::path("D:/Stone/WorkSpace_AntiGravity/06_FAST-LIVO2/test_bad_preset.yaml");
    {
        std::ofstream fout(bad_run, std::ios::binary | std::ios::trunc);
        fout << "preset:\n  scene: \"mars\"\n";
    }
    bool threw = false;
    try {
        livo::clear_ros_params();
        livo::load_ros_params(livo::io::path_to_utf8(bad_run), "laserMapping/");
    } catch (const std::runtime_error &) {
        threw = true;
    }
    expect(threw, "invalid preset/scene throws runtime_error");
    std::printf("[ConfigAdaptTests] PASS 133G device, scene=auto preset & invalid preset guard\n");
}

void test_scene_adapter_math() {
    livo::SceneAdapter adapter;
    livo::SceneAdaptConfig cfg;
    adapter.configure(cfg);

    // 1) Indoor range cloud (r50 ~ 4m, r90 ~ 8m) -> fine leaf ~0.048m, max_range clamped to 25m
    std::vector<float> indoor_r(200);
    for (int i = 0; i < 200; ++i) indoor_r[i] = 1.5f + 0.04f * float(i);
    adapter.updateFromRanges(indoor_r, 12.0f, 0.3);
    expect(adapter.state().leaf > 0.04 && adapter.state().leaf < 0.08, "indoor leaf ~0.05m");
    expect(std::fabs(adapter.state().max_range - 25.0) < 1e-6, "indoor max_range clamped at 25m");

    // 2) Outdoor range cloud (r50 ~ 25m, r90 ~ 45m) over multiple frames -> converges to coarse leaf 0.20m
    std::vector<float> outdoor_r(200);
    for (int i = 0; i < 200; ++i) outdoor_r[i] = 10.0f + 0.20f * float(i);
    for (int f = 0; f < 30; ++f) {
        adapter.updateFromRanges(outdoor_r, 90.0f, 0.3);
    }
    expect(adapter.state().leaf >= 0.18 && adapter.state().leaf <= 0.201, "outdoor leaf converges ~0.20m");
    expect(adapter.state().max_range > 90.0 && adapter.state().max_range <= 120.0, "outdoor max_range expands");

    // 3) Huge outlier span -> PCL VoxelGrid overflow guard raises leaf >= span/1000
    adapter.updateFromRanges(indoor_r, 500.0f, 0.3);
    expect(adapter.state().leaf >= 0.5 - 1e-6, "VoxelGrid overflow guard raises leaf for 500m span");

    // 4) Well-constrained 3D room normals -> img_point_cov stays near 1000
    Eigen::Matrix3d room_gram = Eigen::Vector3d(400.0, 350.0, 300.0).asDiagonal();
    adapter.updateFromNormals(room_gram, 1050);
    expect(adapter.state().img_point_cov > 990.0, "well-constrained room keeps img_point_cov=1000");

    // 5) Degenerate long corridor (X axis unconstrained) -> img_point_cov drops toward 150
    Eigen::Matrix3d corr_gram = Eigen::Vector3d(2.0, 500.0, 500.0).asDiagonal();
    for (int f = 0; f < 30; ++f) {
        adapter.updateFromNormals(corr_gram, 1002);
    }
    expect(adapter.state().img_point_cov < 200.0, "degenerate corridor tightens img_point_cov toward 150");

    // 6) Distance-scaled plane threshold & init voxel size selection
    expect(std::fabs(livo::SceneAdapter::selectInitVoxelSize(5.5) - 0.2) < 1e-9, "indoor r50 -> voxel 0.2");
    expect(std::fabs(livo::SceneAdapter::selectInitVoxelSize(14.0) - 0.5) < 1e-9, "urban r50 -> voxel 0.5");
    expect(std::fabs(livo::SceneAdapter::selectInitVoxelSize(28.0) - 1.0) < 1e-9, "open outdoor r50 -> voxel 1.0");
    expect(std::fabs(livo::SceneAdapter::adaptivePlaneThreshold(3.0) - 0.0025) < 1e-9, "near plane threshold 0.0025");
    expect(std::fabs(livo::SceneAdapter::adaptivePlaneThreshold(30.0) - 0.008) < 1e-9, "far plane threshold 0.008");
    std::printf("[ConfigAdaptTests] PASS SceneAdapter indoor/outdoor/overflow/degeneracy math\n");
}

} // namespace

int main() {
    test_layered_override_and_camera();
    test_133g_device_and_auto_preset();
    test_scene_adapter_math();
    if (g_failures > 0) {
        std::fprintf(stderr, "ConfigAdaptTests FAILED with %d failure(s).\n", g_failures);
        return 1;
    }
    std::printf("ALL ConfigAdaptTests PASSED!\n");
    return 0;
}
