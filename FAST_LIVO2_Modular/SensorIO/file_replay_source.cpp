// file_replay_source.cpp —— 墙钟节流回放实现(见同名.h设计说明)
#include "file_replay_source.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <thread>

#ifdef _WIN32
#define NOMINMAX   // 防windows.h的min/max宏污染std::min(本文件多处chrono duration取小)
#include <windows.h>
#pragma comment(lib, "winmm.lib")   // timeBeginPeriod(1): 1ms定时器精度
#endif

#include "calib_stream_loader.h"
#include "data_loaders.h"

#include <fstream>
#include <vector>

namespace livo_rt {

namespace {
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

int FileReplaySource::run(const SinkSet& sinks, const std::function<bool()>& should_stop) {
    if (cfg_.speed <= 0) {
        std::printf("[rt/file] ★speed必须>0(1.0=实时联调, >1=压力测试); 离线不限速请用 replay_runner\n");
        return -1;
    }
    livo::io::DatasetPaths ds_paths;
    if (!livo::io::discover_dataset_ex(cfg_.ds_root, ds_paths)) {
        std::printf("[rt/file] 数据集目录不合规(需 Lidar/ + Pos/(*.dat|*.imu|*_IMU.txt)): %s\n", cfg_.ds_root.c_str());
        return -2;
    }
    std::printf("[rt/file] 数据集: %s\n  雷达=%s(%s, fmt=%d, %dms)\n  IMU=%s(%s)\n  图像=%s (speed=%.2fx)\n",
                cfg_.ds_root.c_str(), ds_paths.lid_dir.c_str(), ds_paths.lid_is_raw ? "RAW .lid" : "TXT",
                cfg_.lidar_txt_format, cfg_.lidar_frame_ms,
                ds_paths.imu_path.c_str(), ds_paths.imu_is_raw ? "RAW" : "TXT",
                ds_paths.img_dir.empty() ? "(无)" : ds_paths.img_dir.c_str(), cfg_.speed);

    // 三路加载(雷达优先原始.lid流式直读、无.lid回退txt; IMU自动直读.dat/.imu/.txt; 图像懒加载)
    livo::io::RawLidarConfig rcfg = cfg_.raw_lidar;
    rcfg.txt_format = cfg_.lidar_txt_format;
    rcfg.frame_ms = cfg_.lidar_frame_ms;
    if (rcfg.mot_file.empty()) rcfg.mot_file = ds_paths.mot_file;
    livo::io::UnifiedLidarReader lid;
    lid.configure(rcfg);
    if (!lid.open(ds_paths.lid_dir)) { std::printf("[rt/file] Lidar目录无可读雷达文件\n"); return -3; }
    auto imu = livo::io::load_imu_auto(ds_paths.imu_path);
    auto imgs = livo::io::list_images_unicode(ds_paths.img_dir);

    livo::io::LidarFrame frame;
    bool lid_ok = lid.next(frame);
    size_t ii = 0, gi = 0;
    double t_data0 = 1e18;
    if (!imu.empty())  t_data0 = std::min(t_data0, (double)imu.front().t);
    if (lid_ok)        t_data0 = std::min(t_data0, double(frame.ts_ns) / 1e9);
    if (!imgs.empty()) t_data0 = std::min(t_data0, imgs.front().t);
    if (t_data0 >= 1e18) { std::printf("[rt/file] 三路数据全空\n"); return -4; }
    stats_.t_data_start = t_data0;

    std::printf("[rt/file] %zu个雷达%s | IMU %zu样本(%.1f~%.1f) | 图像 %zu张 | 数据首时刻 %.3f\n",
                lid.files().size(), lid.is_raw() ? ".lid" : ".txt", imu.size(),
                imu.empty() ? 0 : imu.front().t, imu.empty() ? 0 : imu.back().t, imgs.size(), t_data0);

    // 墙钟节流: 第t数据秒的消息应在 wall0 + (t-t_data0)/speed 喂入(绝对期限, 无累计漂移;
    // 喂入抖动不影响算法——算法只认数据时间戳)
    // 精度处理: Windows默认定时器15.6ms粒度 < IMU 5ms周期 → 必须 timeBeginPeriod(1)
    // + 最后2ms自旋等待, 否则喂入普遍超期(nei3首跑实测99.9%条目超期)
#ifdef _WIN32
    timeBeginPeriod(1);   // 进程级1ms定时器精度(源生命周期=进程主体, 进程退出自动恢复)
#endif
    const double inv_speed = 1.0 / cfg_.speed;
    auto wall0 = std::chrono::steady_clock::now();
    stats_.t_wall_start = 0;   // 相对秒在循环内维护即可
    auto wall_target = [&wall0, t_data0, inv_speed](double t_data) {
        return wall0 + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>((t_data - t_data0) * inv_speed));
    };
    auto wait_until_or_stop = [&](std::chrono::steady_clock::time_point tp) -> bool {
        // 粗睡到期限前2ms(分片查stop), 尾段2ms自旋; 返回false=被中止
        const auto spin_start = tp - std::chrono::milliseconds(2);
        while (std::chrono::steady_clock::now() < spin_start) {
            if (should_stop && should_stop()) return false;
            auto now = std::chrono::steady_clock::now();
            std::this_thread::sleep_for(std::min<std::chrono::steady_clock::duration>(
                spin_start - now, std::chrono::milliseconds(20)));
        }
        while (std::chrono::steady_clock::now() < tp)
            if (should_stop && should_stop()) return false;
        return true;
    };

    int rc = 0;
    long n_slow = 0;   // 实际喂入晚于期限>5ms的条数(机器卡顿/源解码慢的观测指标; ≤5ms属调度正常抖动不计)
    while (true) {
        const double t_imu = ii < imu.size() ? imu[ii].t : 1e18;
        const double t_lid = lid_ok ? double(frame.ts_ns) / 1e9 : 1e18;
        const double t_img = gi < imgs.size() ? imgs[gi].t : 1e18;
        if (t_imu >= 1e18 && t_lid >= 1e18 && t_img >= 1e18) { stats_.done = true; break; }
        const double t_next = std::min(t_imu, std::min(t_lid, t_img));
        if (!wait_until_or_stop(wall_target(t_next))) { rc = 1; break; }
        if (std::chrono::steady_clock::now() > wall_target(t_next) + std::chrono::milliseconds(5)) ++n_slow;
        stats_.t_data_cur = t_next;
        // 同刻优先级: IMU → 雷达 → 图像(replay_runner同款, 密集流先发)
        if (t_imu <= t_lid && t_imu <= t_img) {
            const auto& s0 = imu[ii];
            ImuSample s; s.t = s0.t; s.gx = s0.gx; s.gy = s0.gy; s.gz = s0.gz;
            s.ax = s0.ax; s.ay = s0.ay; s.az = s0.az;
            sinks.imu(s); ++ii; ++stats_.n_imu;
        } else if (t_lid <= t_img) {
            LidarFrameMsg m;
            m.ts_ns = frame.ts_ns;
            m.pts.reserve(frame.size());
            for (size_t k = 0; k < frame.size(); ++k)
                m.pts.push_back({frame.x[k], frame.y[k], frame.z[k], frame.refl[k],
                                 (uint32_t)(frame.t[k] * 1e9)});
            sinks.lidar(m);
            ++stats_.n_lid;
            lid_ok = lid.next(frame);
        } else {
            // 惰性解码(与image_player.py语义一致: 读完即喂不缓存; 兼容中文路径)
            cv::Mat img = imread_unicode(imgs[gi].path);
            ++gi;
            if (!img.empty()) {
                ImageMsg im; im.t = imgs[gi - 1].t; im.bgr = img;
                sinks.img(im); ++stats_.n_img;
            }
        }
    }
    stats_.done = true;
    std::printf("[rt/file] 泵结束 rc=%d: 已喂 IMU=%ld 雷达帧=%ld 图像=%ld, 超期限喂入=%ld条\n",
                rc, stats_.n_imu, stats_.n_lid, stats_.n_img, n_slow);
    return rc;
}

} // namespace livo_rt
