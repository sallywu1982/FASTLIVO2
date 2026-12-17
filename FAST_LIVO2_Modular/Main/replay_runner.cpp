// [winport阶段2] 离线 runner —— 替代 lio_node 的ROS2壳(样板: livo_ros/src/lio_node.cpp)
// 数据流: 文件(.lid/_IMU.txt/图像) → 垫片消息 → LIVMapper回调 → run()线程
//        → 轨迹自动落 ROOT_DIR/Log/result/<seq_name>.txt, PCD分段落 ROOT_DIR/Log/pcd/
// 与在线版差异: 无墙钟/无话题 —— 三路按数据时间戳归并顺序喂入(=在线到达序),
// 喂完 ros::shutdown() → run()退出循环 → savePCD() 存尾段地图。
//
// [P改进 2026-10-08] 回放背压+精确退出:
//   旧版: 三路无节制全速喂入 → 算慢喂快时解码帧积压(img_buffer每张~4MB)内存爆涨;
//         收尾等消化用固定300s上限 → 重参数档消化>300s时尾段被静默截断。
//   新版: ① 喂入以消化进度(LidarMeasures.last_lio_update_time)为闸, 最多领先1s
//            (首帧更新前无进度可依, 用预滚窗口放行~45s覆盖预启动IMU, 卡住自动扩);
//         ② 墙钟≈纯解算时间 → 数据时长/墙钟 即最大解算倍速, 逐秒打印+跑完总结;
//         ③ 收尾等消化追平末帧雷达才退出, 超时上限=数据时长x3+120s, 触发时明确告警。
//
// 用法: replay_runner --ds <数据集根目录> [--params a.yaml] [--camera b.yaml]
//   --ds 目录约定: <ds>/Lidar/*.lid  <ds>/Pos/*_IMU.txt  <ds>/Image/M/
//   例(Linux):   ./replay_runner --ds /mnt/hgfs/nei_1
//   例(Windows): replay_runner.exe --ds D:\VM_Share\nei_1
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/opencv.hpp>

#include <livo/param_loader.hpp>
#include <LIVMapper.h>
#include "calib_stream_loader.h"
#include "data_loaders.h"

#include <fstream>

namespace {
void load_vec3_param(ros::NodeHandle& nh, const char* key, double out[3]) {
    std::vector<double> v;
    nh.param<std::vector<double>>(key, v, std::vector<double>());
    if (v.size() >= 3) {
        out[0] = v[0]; out[1] = v[1]; out[2] = v[2];
    }
}

cv::Mat imread_unicode(const std::string& path) {
    if (!livo::io::has_non_ascii(path)) {
        return cv::imread(path);
    }
    std::ifstream fin(livo::io::path_from_str(path), std::ios::binary | std::ios::ate);
    if (!fin) return {};
    const std::streamsize sz = fin.tellg();
    if (sz <= 0) return {};
    std::vector<uchar> buf(static_cast<size_t>(sz));
    fin.seekg(0, std::ios::beg);
    if (!fin.read(reinterpret_cast<char*>(buf.data()), sz)) return {};
    return cv::imdecode(buf, cv::IMREAD_COLOR);
}
} // namespace

int main(int argc, char** argv) {
    std::string ds, base_cfg, device_cfg, run_cfg, params, camera;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--ds") && i + 1 < argc) ds = argv[++i];
        else if (!std::strcmp(argv[i], "--base") && i + 1 < argc) base_cfg = argv[++i];
        else if (!std::strcmp(argv[i], "--device") && i + 1 < argc) device_cfg = argv[++i];
        else if (!std::strcmp(argv[i], "--run") && i + 1 < argc) run_cfg = argv[++i];
        else if (!std::strcmp(argv[i], "--params") && i + 1 < argc) params = argv[++i];
        else if (!std::strcmp(argv[i], "--camera") && i + 1 < argc) camera = argv[++i];
        else {
            std::printf("用法(推荐三层): %s --ds <数据集根> --device <设备.yaml> [--run Config/run.yaml] [--base Config/base_defaults.yaml]\n"
                        "用法(兼容旧版): %s --ds <数据集根> [--params a.yaml] [--camera b.yaml]\n",
                        argv[0], argv[0]);
            return 1;
        }
    }
    const bool use_layered = !base_cfg.empty() || !device_cfg.empty() || !run_cfg.empty();
    if (!use_layered) {
        if (params.empty()) params = "Config/lio_params.yaml";
        if (camera.empty()) camera = "Config/camera_pinhole.yaml";
    } else if (run_cfg.empty() && params.empty() && std::filesystem::exists("Config/run.yaml")) {
        run_cfg = "Config/run.yaml";
    }
    livo::io::DatasetPaths ds_paths;
    if (ds.empty() || !livo::io::discover_dataset_ex(ds, ds_paths)) {
        std::printf("[runner] 数据集目录不合规(需 Lidar/ + Pos/(*.dat|*.imu|*_IMU.txt)): %s\n", ds.c_str());
        return 1;
    }
    std::printf("[runner] 数据集: %s\n  雷达=%s (%s)\n  IMU=%s (%s)\n  图像=%s\n",
                ds.c_str(),
                ds_paths.lid_dir.c_str(), ds_paths.lid_is_raw ? "RAW .lid" : "TXT",
                ds_paths.imu_path.c_str(), ds_paths.imu_is_raw ? "RAW" : "TXT",
                ds_paths.img_dir.empty() ? "(无)" : ds_paths.img_dir.c_str());
    if (!ds_paths.mot_file.empty()) {
        std::printf("  电机=%s\n", ds_paths.mot_file.c_str());
    }

    // 0) 输出目录自建(离线环境可能没有Log/result; 算法侧ofstream不建目录会静默失败)
    std::filesystem::create_directories(std::string(ROOT_DIR) + "Log/result");
    std::filesystem::create_directories(std::string(ROOT_DIR) + "Log/pcd");

    // 1) 参数与算法(支持三层叠纸配置或旧版 --params/--camera)
    livo::LayeredConfigSpec cfg_spec;
    cfg_spec.base_path = base_cfg;
    cfg_spec.device_path = device_cfg;
    cfg_spec.run_path = run_cfg;
    cfg_spec.legacy_params_path = params;
    cfg_spec.legacy_camera_path = camera;
    livo::load_layered_params(cfg_spec, "laserMapping/");
    ros::NodeHandle nh;
    {
        std::string seq = "01";
        nh.param<std::string>("evo/seq_name", seq, seq);
        const std::string snap_path = std::string(ROOT_DIR) + "Log/result/" + seq + "_effective_params.yaml";
        if (livo::save_effective_params(snap_path, "laserMapping/")) {
            std::printf("[runner] 生效参数快照: %s\n", snap_path.c_str());
        }
    }
    LIVMapper mapper(nh);

    // 2) 三路加载(优先原始 .lid/.dat/.imu 直读，无原始文件时自动回退 .txt)
    livo::io::RawLidarConfig rcfg;
    nh.param<int>("preprocess/lidar_txt_format", rcfg.txt_format, 0);
    nh.param<int>("preprocess/lidar_frame_ms", rcfg.frame_ms, 96);
    nh.param<bool>("raw_calib/use_motor0", rcfg.use_motor0, true);
    nh.param<double>("raw_calib/min_dist", rcfg.min_dist, 0.05);
    nh.param<double>("raw_calib/max_dist", rcfg.max_dist, 1000.0);
    nh.param<int>("raw_calib/echo", rcfg.echo, 0);
    load_vec3_param(nh, "raw_calib/motor_mount_ang", rcfg.mount_ang);
    load_vec3_param(nh, "raw_calib/motor_res_ang", rcfg.res_ang);
    load_vec3_param(nh, "raw_calib/motor_mount_t", rcfg.mount_t);
    load_vec3_param(nh, "raw_calib/motor_to_body_ang", rcfg.m2b_ang);
    load_vec3_param(nh, "raw_calib/motor_to_body_err", rcfg.m2b_err);
    load_vec3_param(nh, "raw_calib/motor_to_body_t", rcfg.m2b_t);
    rcfg.mot_file = ds_paths.mot_file;

    livo::io::UnifiedLidarReader lid;
    lid.configure(rcfg);
    if (!lid.open(ds_paths.lid_dir)) { std::printf("[runner] Lidar目录无可读雷达文件\n"); return 1; }
    auto imu = livo::io::load_imu_auto(ds_paths.imu_path);
    auto imgs = livo::io::list_images_unicode(ds_paths.img_dir);
    std::printf("[runner] %zu个雷达%s | IMU %zu样本(%.1f~%.1f) | 图像 %zu张\n",
                lid.files().size(), lid.is_raw() ? ".lid" : ".txt", imu.size(),
                imu.empty() ? 0 : imu.front().t, imu.empty() ? 0 : imu.back().t, imgs.size());

    if ((mapper.imu_en && imu.empty()) || (mapper.img_en && imgs.empty())) {
        std::fprintf(stderr, "Required IMU or image stream is empty.\n");
        return 1;
    }
    std::thread run_thr([&] { mapper.run(); });

    // [P改进] 背压参数与统计量
    const double kHorizonSec = 1.0;      // 稳态前瞻: 喂入最多领先消化进度1s(积压≈11张图+1s点/IMU)
    double preroll_sec = 45.0;           // 预滚: 首帧更新前从数据首时刻放行量(覆盖预启动IMU~30s)
    const auto t_wall0 = std::chrono::steady_clock::now();
    double t_data0 = 1e18;               // 三路数据最早时刻(领先量的起算点)
    if (!imu.empty()) t_data0 = std::min(t_data0, imu.front().t);
    livo::io::LidarFrame frame;          // 首帧先探出供t_data0计算与喂入共用
    bool lid_ok = lid.next(frame);
    if (lid_ok) t_data0 = std::min(t_data0, double(frame.ts_ns) / 1e9);
    if (!imgs.empty()) t_data0 = std::min(t_data0, imgs.front().t);
    double t_first_upd = 0.0;            // 首次更新时刻(数据轴, 倍速起算基准)
    std::chrono::steady_clock::time_point wall_first_upd;
    double peak_lead = 0.0;              // 峰值领先(秒)
    size_t peak_img_buf = 0;             // 峰值图像积压(张)
    auto last_log_wall = t_wall0;

    // 3) 归并喂入(按数据时间戳 = 在线版的到达序; [P改进] 加背压闸门)
    size_t ii = 0, gi = 0;
    long n_imu = 0, n_lid = 0, n_img = 0;
    auto feed_imu = [&](const livo::io::ImuSample& s) {
        auto p = std::make_shared<sensor_msgs::Imu>();
        p->header.stamp.sec  = uint32_t(s.t);
        p->header.stamp.nsec = uint32_t((s.t - uint32_t(s.t)) * 1e9 + 0.5);
        p->angular_velocity    = {s.gx, s.gy, s.gz};
        p->linear_acceleration = {s.ax, s.ay, s.az};
        mapper.imu_cbk(p);
        ++n_imu;
    };
    auto feed_lidar = [&]() {
        auto p = std::make_shared<livox_ros_driver::CustomMsg>();
        p->header.stamp.sec  = uint32_t(frame.ts_ns / 1000000000ULL);
        p->header.stamp.nsec = uint32_t(frame.ts_ns % 1000000000ULL);
        const size_t n = frame.size();
        p->points.resize(n);
        for (size_t i = 0; i < n; ++i) {
            auto& pt = p->points[i];
            pt.x = frame.x[i]; pt.y = frame.y[i]; pt.z = frame.z[i];
            pt.offset_time = uint32_t(frame.t[i] * 1e9);
            pt.tag = 0x10; pt.line = 0;
            pt.reflectivity = frame.refl[i];
        }
        p->point_num = uint32_t(n);
        mapper.livox_pcl_cbk(p);
        ++n_lid;
    };
    auto feed_img = [&](const livo::io::ImageItem& it) {
        cv::Mat img = imread_unicode(it.path);      // BGR, 与回放器encoding=bgr8一致; 兼容中文路径
        if (img.empty()) return;
        auto p = std::make_shared<sensor_msgs::Image>();
        p->header.stamp.sec  = uint32_t(it.t);
        p->header.stamp.nsec = uint32_t((it.t - uint32_t(it.t)) * 1e9 + 0.5);
        p->height = uint32_t(img.rows);
        p->width  = uint32_t(img.cols);
        p->step   = uint32_t(img.step[0]);
        p->encoding = "bgr8";
        p->data.assign(img.data, img.data + img.total() * img.elemSize());
        mapper.img_cbk(p);
        ++n_img;
    };
    double last_lidar_t = 0;   // 末帧雷达时刻(消化进度判据)
    while (true) {
        const double t_imu = ii < imu.size() ? imu[ii].t : 1e18;
        const double t_lid  = lid_ok ? double(frame.ts_ns) / 1e9 : 1e18;
        const double t_img  = gi < imgs.size() ? imgs[gi].t : 1e18;
        if (t_imu >= 1e18 && t_lid >= 1e18 && t_img >= 1e18) break;
        const double t_next = std::min(t_imu, std::min(t_lid, t_img));
        // [P改进] 背压闸门: 下一消息超出领先上限 → 等消化推进再喂
        const double t_prog = mapper.progress();
        if (t_first_upd == 0.0 && t_prog > 0.0) {
            t_first_upd = t_prog;                 // 锁定倍速统计起点
            wall_first_upd = std::chrono::steady_clock::now();
        }
        const double lead_limit = (t_prog > 0.0) ? t_prog + kHorizonSec : t_data0 + preroll_sec;
        if (t_next > lead_limit) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            const auto now_wall = std::chrono::steady_clock::now();
            if (now_wall - last_log_wall >= std::chrono::seconds(5)) {
                last_log_wall = now_wall;
                const double lead = t_next - ((t_prog > 0.0) ? t_prog : t_data0);
                std::printf("[runner] 背压等待: 已喂 IMU=%ld 帧=%ld 图=%ld, 消化 %.1fs, 领先 %.1fs\n",
                            n_imu, n_lid, n_img, (t_prog > 0.0 ? t_prog - t_data0 : 0.0), lead);
                if (t_prog <= 0.0) {
                    preroll_sec += 15.0;          // 首帧更新迟迟不来(超长预启动段) → 预滚自动扩容
                    std::printf("[runner] 预滚扩容 → %.0fs\n", preroll_sec);
                }
            }
            continue;
        }
        // 峰值统计（队列快照）
        {
            const double lead = t_next - ((t_prog > 0.0) ? t_prog : t_data0);
            if (lead > peak_lead) peak_lead = lead;
            if (mapper.queueSizes().images > peak_img_buf) peak_img_buf = mapper.queueSizes().images;
        }
        // 同刻优先级: IMU → 雷达 → 图像(在线到达序: 密集流先发)
        if (t_imu <= t_lid && t_imu <= t_img) feed_imu(imu[ii++]);
        else if (t_lid <= t_img) { feed_lidar(); last_lidar_t = t_lid; lid_ok = lid.next(frame); }
        else feed_img(imgs[gi++]);
        if ((n_imu + n_lid) % 20000 == 0)
            std::printf("[runner] 已喂 IMU=%ld 雷达帧=%ld 图像=%ld\n", n_imu, n_lid, n_img);
    }
    const double feed_wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_wall0).count();
    std::printf("[runner] 喂完: IMU=%ld 雷达帧=%ld 图像=%ld (喂入墙钟%.0fs, 峰值领先%.1fs, 峰值图积压%zu张)\n",
                n_imu, n_lid, n_img, feed_wall, peak_lead, peak_img_buf);

    // 4) [P改进] 精确退出: 等消化追平末帧雷达; 超时上限=数据时长x3+120s(兜底), 触发即告警截断
    const double data_span = (last_lidar_t > 0 && t_data0 < 1e18) ? (last_lidar_t - t_data0) : 0.0;
    const double cap_sec = data_span * 3.0 + 120.0;
    auto t_fed_wall = std::chrono::steady_clock::now();
    bool caught = false;
    while (true) {
        const double prog = mapper.progress();
        if (last_lidar_t > 0 && prog >= last_lidar_t - 0.05) { caught = true; break; }
        if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t_fed_wall).count() > cap_sec) break;
        std::this_thread::sleep_for(std::chrono::seconds(1));
        const double digest_sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_first_upd).count();
        const double speed = (t_first_upd > 0.0 && digest_sec > 1.0)
                             ? (prog - t_first_upd) / digest_sec : 0.0;
        std::printf("[runner] 消化中... LIO已到 %.1fs / 末帧 %.1fs | 解算倍速 %.2fx\r",
                    (prog > 0.0 ? prog - t_data0 : 0.0), (last_lidar_t > 0 ? last_lidar_t - t_data0 : 0.0), speed);
    }
    if (!caught) std::printf("\n[runner] ★警告: 消化超时(>%.0fs), 尾段将被截断!\n", cap_sec);
    std::this_thread::sleep_for(std::chrono::seconds(3));
    ros::shutdown();
    run_thr.join();
    // [P改进] 总结: 墙钟/平均倍速/峰值积压(背压生效时墙钟≈纯解算时间)
    {
        const double total_wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_wall0).count();
        const double upd_end = mapper.progress();
        if (t_first_upd > 0.0 && upd_end > t_first_upd) {
            const double avg_speed = (upd_end - t_first_upd) / std::chrono::duration<double>(
                std::chrono::steady_clock::now() - wall_first_upd).count();
            std::printf("[runner] 总结: 数据 %.1fs | 总墙钟 %.1fs | 平均解算倍速 %.2fx | 峰值图积压 %zu张(约%.0fMB)\n",
                        data_span, total_wall, avg_speed, peak_img_buf, peak_img_buf * 4.15);
        } else {
            std::printf("[runner] 总结: 数据 %.1fs | 总墙钟 %.1fs | (无EKF更新, 倍速不适用)\n", data_span, total_wall);
        }
    }
    std::printf("[runner] 完成。轨迹: %sLog/result/  PCD: %sLog/pcd/\n",
                ROOT_DIR, ROOT_DIR);
    return 0;
}
