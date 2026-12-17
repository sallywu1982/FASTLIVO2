// realtime_runner.cpp —— [rt层] 实时解算运行器(可插拔数据源版)
// 数据流: ISensorSource(墙钟节流) → SinkSet适配 → LIVMapper三回调 → run()线程实时解算
//        → 轨迹/PCD落 ROOT_DIR/Log/, 跑完按mtime归档到 --out 目录
// 与 replay_runner 的分工:
//   replay_runner  = 离线不限速批处理(背压闸门以解算进度为据)
//   realtime_runner= 实时语义(墙钟节流喂入 + 有界积压丢帧策略 + 监控), 联调采集端用
// 用法:
//   realtime_runner --ds <数据集根> [--params a.yaml] [--camera b.yaml]
//                   [--speed 1.0] [--out 目录] [--cap-img 16] [--cap-lid 30]
//   (--source 目前仅 file; sdk/net 见 device_source_stub.h, 接口确定后加分支)
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>

#include <opencv2/opencv.hpp>

#include <livo/param_loader.hpp>
#include <LIVMapper.h>
#include "data_loaders.h"

#include "rt_source.h"
#include "file_replay_source.h"

static std::atomic<bool> g_stop{false};   // Ctrl+C/控制台事件 → 优雅停(排水后存档)

#ifdef _WIN32
#include <windows.h>
static BOOL WINAPI console_handler(DWORD type) { g_stop = true; return TRUE; }
#else
#include <csignal>
static void term_handler(int) { g_stop = true; }
#endif

namespace fs = std::filesystem;

// ───────── 输出归档: 拷贝 ROOT_DIR/Log 下本次运行新建/改动的文件 ─────────
// run_marker: 运行起点标记文件的file_time_type(与last_write_type同钟, 免去跨时钟换算; C++17无clock_cast)
static void archive_outputs(const std::string& out_dir, fs::file_time_type run_marker,
                            const std::string& meta_text) {
    std::error_code ec;
    fs::create_directories(out_dir, ec);
    const fs::path log_root = std::string(ROOT_DIR) + "Log";
    if (fs::exists(log_root)) {
        for (auto it = fs::recursive_directory_iterator(log_root, ec);
             it != fs::recursive_directory_iterator(); it.increment(ec)) {
            if (!it->is_regular_file(ec)) continue;
            if (it->last_write_time(ec) < run_marker) continue;   // 上一轮的产物不带走
            const auto rel = fs::relative(it->path(), log_root, ec);
            const auto dst = fs::path(out_dir) / "Log" / rel;
            fs::create_directories(dst.parent_path(), ec);
            fs::copy_file(it->path(), dst, fs::copy_options::overwrite_existing, ec);
        }
    }
    // 运行元信息(命令行/参数/统计)随档保存
    FILE* f = nullptr;
    const auto meta = fs::path(out_dir) / "run_meta.txt";
#ifdef _WIN32
    fopen_s(&f, meta.string().c_str(), "wb");
#else
    f = std::fopen(meta.string().c_str(), "wb");
#endif
    if (f) { std::fwrite(meta_text.data(), 1, meta_text.size(), f); std::fclose(f); }
    std::printf("[rt] 本次运行产物已归档: %s\n", out_dir.c_str());
}

int main(int argc, char** argv) {
    std::string ds, base_cfg, device_cfg, run_cfg, params, camera,
                source = "file", out;
    double speed = 1.0;
    long cap_img = 16, cap_lid = 30, img_decim = 1;
    for (int i = 1; i < argc; ++i) {
        auto next = [&](const char* name) -> const char* {
            if (!std::strcmp(argv[i], name) && i + 1 < argc) return argv[++i];
            return nullptr;
        };
        if (const char* v = next("--ds")) ds = v;
        else if (const char* v = next("--base")) base_cfg = v;
        else if (const char* v = next("--device")) device_cfg = v;
        else if (const char* v = next("--run")) run_cfg = v;
        else if (const char* v = next("--params")) params = v;
        else if (const char* v = next("--camera")) camera = v;
        else if (const char* v = next("--source")) source = v;
        else if (const char* v = next("--out")) out = v;
        else if (const char* v = next("--speed")) speed = std::atof(v);
        else if (const char* v = next("--cap-img")) cap_img = std::atol(v);
        else if (const char* v = next("--cap-lid")) cap_lid = std::atol(v);
        else if (const char* v = next("--img-decim")) img_decim = std::atol(v);
        else { std::printf("用法(推荐三层): %s --ds <数据集根> --device <设备.yaml> [--run Config/run.yaml] [--base Config/base_defaults.yaml]\n"
                           "用法(兼容旧版): %s --ds <数据集根> [--params a.yaml] [--camera b.yaml] [--source file]\n"
                           "          [--speed 1.0] [--out 目录] [--cap-img 16] [--cap-lid 30] [--img-decim 1]\n"
                           "  --img-decim N: 每N张图喂1张(VIO降频, 实时容量手段; 相机28.8Hz远超算法假设~10Hz,\n"
                           "                 本机实测全速VIO仅~0.96x, decim=3即VIO~10Hz可回到1x以上)\n", argv[0], argv[0]); return 1; }
    }
    const bool use_layered = !base_cfg.empty() || !device_cfg.empty() || !run_cfg.empty();
    if (!use_layered) {
        if (params.empty()) params = "Config/lio_params.yaml";
        if (camera.empty()) camera = "Config/camera_pinhole.yaml";
    } else if (run_cfg.empty() && params.empty() && fs::exists("Config/run.yaml")) {
        run_cfg = "Config/run.yaml";
    }
    if (ds.empty()) { std::printf("[rt] 缺 --ds\n"); return 1; }
    if (source != "file") {
        std::printf("[rt] ★--source=%s 尚未实现(采集端接口定案后接入, 见 rt/device_source_stub.h 契约)\n",
                    source.c_str());
        return 1;
    }

#ifdef _WIN32
    SetConsoleCtrlHandler(console_handler, TRUE);
#else
    std::signal(SIGINT, term_handler);
    std::signal(SIGTERM, term_handler);
#endif

    // 0) 参数与算法(与 replay_runner 完全一致); 运行起点标记(归档用, C++17无clock_cast改用文件钟)
    const auto run_start_file = (fs::temp_directory_path() / "livo_rt_run_marker").string();
    { FILE* fm = std::fopen(run_start_file.c_str(), "wb"); if (fm) std::fclose(fm); }
    std::error_code ec_marker;
    const auto run_marker = fs::last_write_time(run_start_file, ec_marker);
    livo::LayeredConfigSpec cfg_spec;
    cfg_spec.base_path = base_cfg;
    cfg_spec.device_path = device_cfg;
    cfg_spec.run_path = run_cfg;
    cfg_spec.legacy_params_path = params;
    cfg_spec.legacy_camera_path = camera;
    livo::load_layered_params(cfg_spec, "laserMapping/");
    ros::NodeHandle nh;
    fs::create_directories(std::string(ROOT_DIR) + "Log/result");
    fs::create_directories(std::string(ROOT_DIR) + "Log/pcd");
    {
        std::string seq = "seq";
        nh.param<std::string>("evo/seq_name", seq, seq);
        const std::string snap_path = std::string(ROOT_DIR) + "Log/result/" + seq + "_effective_params.yaml";
        livo::save_effective_params(snap_path, "laserMapping/");
    }
    LIVMapper mapper(nh);
    std::thread run_thr([&] { mapper.run(); });

    // 1) 数据源(file回放: fmt/frame_ms/raw_calib 从参数仓库透传, 与 replay_runner 同口径)
    livo_rt::FileReplaySource::Config fc;
    fc.ds_root = ds;
    fc.speed = speed;
    nh.param<int>("preprocess/lidar_txt_format", fc.lidar_txt_format, 0);
    nh.param<int>("preprocess/lidar_frame_ms", fc.lidar_frame_ms, 96);
    nh.param<bool>("raw_calib/use_motor0", fc.raw_lidar.use_motor0, true);
    nh.param<double>("raw_calib/min_dist", fc.raw_lidar.min_dist, 0.05);
    nh.param<double>("raw_calib/max_dist", fc.raw_lidar.max_dist, 1000.0);
    nh.param<int>("raw_calib/echo", fc.raw_lidar.echo, 0);
    auto load3 = [&](const char* key, double out[3]) {
        std::vector<double> v;
        nh.param<std::vector<double>>(key, v, std::vector<double>());
        if (v.size() >= 3) { out[0] = v[0]; out[1] = v[1]; out[2] = v[2]; }
    };
    load3("raw_calib/motor_mount_ang", fc.raw_lidar.mount_ang);
    load3("raw_calib/motor_res_ang", fc.raw_lidar.res_ang);
    load3("raw_calib/motor_mount_t", fc.raw_lidar.mount_t);
    load3("raw_calib/motor_to_body_ang", fc.raw_lidar.m2b_ang);
    load3("raw_calib/motor_to_body_err", fc.raw_lidar.m2b_err);
    load3("raw_calib/motor_to_body_t", fc.raw_lidar.m2b_t);
    livo_rt::FileReplaySource src(fc);

    // 2) Sink适配: 中性样本 → 垫片消息 → LIVMapper三回调
    //    丢帧策略(实时语义): IMU永不丢; 雷达/图像超积压上限丢"当前到达帧"(保序,
    //    LIO/VIO各跳一次更新, EKF由IMU维持) —— 上限只是保险丝, 正常应远触不到
    std::atomic<long> drop_lid{0}, drop_img{0}, decim_img{0};
    double last_lidar_fed_t = 0;
    livo_rt::SinkSet sinks;
    sinks.imu = [&](const livo_rt::ImuSample& s) {
        auto p = std::make_shared<sensor_msgs::Imu>();
        p->header.stamp.sec  = uint32_t(s.t);
        p->header.stamp.nsec = uint32_t((s.t - uint32_t(s.t)) * 1e9 + 0.5);
        p->angular_velocity    = {s.gx, s.gy, s.gz};
        p->linear_acceleration = {s.ax, s.ay, s.az};
        mapper.imu_cbk(p);
    };
    sinks.lidar = [&](const livo_rt::LidarFrameMsg& m) {
        if ((long)mapper.queueSizes().lidar >= cap_lid) {
            ++drop_lid;
            return;
        }
        auto p = std::make_shared<livox_ros_driver::CustomMsg>();
        p->header.stamp.sec  = uint32_t(m.ts_ns / 1000000000ULL);
        p->header.stamp.nsec = uint32_t(m.ts_ns % 1000000000ULL);
        const size_t n = m.pts.size();
        p->points.resize(n);
        for (size_t i = 0; i < n; ++i) {
            auto& pt = p->points[i];
            pt.x = m.pts[i].x; pt.y = m.pts[i].y; pt.z = m.pts[i].z;
            pt.offset_time = m.pts[i].offset_ns;
            pt.tag = 0x10; pt.line = 0;        // 与 replay_runner 逐字节一致
            pt.reflectivity = m.pts[i].refl;
        }
        p->point_num = uint32_t(n);
        mapper.livox_pcl_cbk(p);
        last_lidar_fed_t = double(m.ts_ns) / 1e9;
    };
    sinks.img = [&](const livo_rt::ImageMsg& im) {
        // 主动抽稀(容量手段, 保序均匀跳): 每img_decim张喂1张
        if (img_decim > 1 && (decim_img.fetch_add(1) % img_decim) != 0) return;
        if ((long)mapper.queueSizes().images >= cap_img) {
            ++drop_img;
            return;
        }
        auto p = std::make_shared<sensor_msgs::Image>();
        p->header.stamp.sec  = uint32_t(im.t);
        p->header.stamp.nsec = uint32_t((im.t - uint32_t(im.t)) * 1e9 + 0.5);
        p->height = uint32_t(im.bgr.rows);
        p->width  = uint32_t(im.bgr.cols);
        p->step   = uint32_t(im.bgr.step[0]);
        p->encoding = "bgr8";
        p->data.assign(im.bgr.data, im.bgr.data + im.bgr.total() * im.bgr.elemSize());
        mapper.img_cbk(p);
    };

    // 3) 监控线程: 积压/丢帧/解算进度/滞后(实时健康面: 正常应 丢帧=0, 滞后≈0)
    std::atomic<bool> monitor_stop{false};
    std::thread mon_thr([&] {
        auto t0 = std::chrono::steady_clock::now();
        auto last = t0;
        while (!monitor_stop.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            auto now = std::chrono::steady_clock::now();
            if (now - last < std::chrono::seconds(5)) continue;
            last = now;
            const auto& st = src.stats();
            const double prog = mapper.progress();
            const double dig_sec = std::chrono::duration<double>(now - t0).count();
            const double data_sec = st.t_data_start > 0 ? st.t_data_cur - st.t_data_start : 0;
            std::printf("[rt/mon %4.0fs] 已喂 I=%ld L=%ld C=%ld | buf I=%zu L=%zu C=%zu | 丢 L=%ld C=%ld | "
                        "解算至数据+%6.1fs | 滞后%5.1fs\n",
                        dig_sec, st.n_imu, st.n_lid, st.n_img,
                        mapper.queueSizes().imu, mapper.queueSizes().lidar, mapper.queueSizes().images,
                        drop_lid.load(), drop_img.load(),
                        prog > 0 && st.t_data_start > 0 ? prog - st.t_data_start : 0.0,
                        data_sec - dig_sec / speed);
        }
    });

    // 4) 泵数据(阻塞至耗尽或Ctrl+C) → 排水收尾 → 关停
    const int src_rc = src.run(sinks, [] { return g_stop.load(); });

    double last_lidar_t = last_lidar_fed_t;
    const double t_data0 = src.stats().t_data_start;
    const double data_span = last_lidar_t > 0 ? (last_lidar_t - t_data0) : 0.0;
    const double cap_sec = data_span * 3.0 + 120.0;
    bool caught = false, stalled = false;
    if (last_lidar_t > 0) {
        auto t_fed_wall = std::chrono::steady_clock::now();
        std::printf("[rt] 数据泵完(rc=%d), 排水收尾: 等解算追平末帧雷达(上限%.0fs)\n", src_rc, cap_sec);
        double prog_last = -1; int prog_stall_sec = 0;
        while (true) {
            if (g_stop.load()) break;   // 二次Ctrl+C: 立即放弃排水
            const double prog = mapper.progress();
            if (prog >= last_lidar_t - 0.05) { caught = true; break; }
            // 停滞退出: LIVO末端窗口无后续图像闭合时 last_lio_update_time 永远差最后一帧,
            // 若进度连续25s不动且三路缓冲近空 → 判定消化完毕(实测nei2: 解算至263.8s/263.9s卡此场景)
            if (prog == prog_last) {
                if (++prog_stall_sec >= 25 &&
                    mapper.queueSizes().lidar < 3 && mapper.queueSizes().images < 2) {
                    stalled = true; break;
                }
            } else { prog_last = prog; prog_stall_sec = 0; }
            if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t_fed_wall).count() > cap_sec) break;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
        if (!caught && !stalled) std::printf("[rt] ★排水超时, 尾段可能截断\n");
        if (stalled) std::printf("[rt] 排水: 进度停滞且缓冲已空, 判定消化完毕(末端窗口无闭合边界属正常)\n");
    }
    monitor_stop = true;
    mon_thr.join();
    std::this_thread::sleep_for(std::chrono::seconds(3));
    ros::shutdown();
    run_thr.join();

    // 5) 总结 + 归档
    const auto& st = src.stats();
    std::string seq = "seq";
    nh.param<std::string>("evo/seq_name", seq, seq);
    if (out.empty()) {
        char ts[32];
        auto t = std::time(nullptr); auto tm = *std::localtime(&t);
        std::strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", &tm);
        out = std::string(ROOT_DIR) + "../output/" + seq + "_" + ts;   // 默认 livo2_rt/output/
    }
    char summary[1024];
    std::snprintf(summary, sizeof(summary),
        "[rt] 总结: 源rc=%d | 数据%.1fs | 已喂 IMU=%ld 雷达=%ld 图像=%ld | 丢帧 雷达=%ld 图像=%ld | 抽稀跳过图像=%ld | 排水%s\n",
        src_rc, data_span, st.n_imu, st.n_lid, st.n_img, drop_lid.load(), drop_img.load(),
        img_decim > 1 ? (long)(st.n_img - st.n_img / img_decim) : 0L,
        caught ? "追平" : (stalled ? "停滞判定消化完毕" : "超时截断"));
    std::printf("%s", summary);
    std::string meta = std::string("realtime_runner 运行元信息\nsource=") + source +
        " ds=" + ds + "\ndevice=" + device_cfg + " run=" + run_cfg +
        " params=" + params + " camera=" + camera +
        "\nspeed=" + std::to_string(speed) + " cap_img=" + std::to_string(cap_img) +
        " cap_lid=" + std::to_string(cap_lid) + " img_decim=" + std::to_string(img_decim) + "\n" + summary;
    archive_outputs(out, run_marker, meta);
    std::printf("[rt] 完成。\n");
    return 0;
}
