#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

#include "calib_stream_loader.h"

namespace fs = std::filesystem;

namespace {

int g_failures = 0;

void expect(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    }
}

void test_synthetic_fallback() {
    const fs::path synth = fs::path(__FILE__).parent_path() / "synthetic";
    livo::io::DatasetPaths ds;
    expect(livo::io::discover_dataset_ex(livo::io::path_to_utf8(synth), ds),
           "discover_dataset_ex on Tests/synthetic");
    expect(!ds.lid_is_raw, "synthetic lidar should use TXT fallback");
    expect(!ds.imu_is_raw, "synthetic imu should use TXT fallback");

    auto imu = livo::io::load_imu_auto(ds.imu_path);
    expect(!imu.empty(), "synthetic IMU samples loaded");

    livo::io::UnifiedLidarReader lid;
    livo::io::RawLidarConfig cfg;
    cfg.txt_format = 0;
    cfg.frame_ms = 96;
    lid.configure(cfg);
    expect(lid.open(ds.lid_dir), "synthetic lidar open");
    expect(!lid.is_raw(), "synthetic reader should not be in raw mode");
    livo::io::LidarFrame frm;
    int cnt = 0;
    while (lid.next(frm)) {
        expect(frm.size() > 0, "synthetic frame non-empty");
        ++cnt;
    }
    expect(cnt > 0, "synthetic reader produced frames");
    std::printf("[RawReaderTests] PASS synthetic fallback: %d lidar frames, %zu IMU samples\n",
                cnt, imu.size());
}

void test_raw_203g_mid360() {
    const std::string raw_ds = "D:/Data/HandData/203G_FASTLIVO2/Project_job546-09301040";
    if (!fs::exists(livo::io::path_from_str(raw_ds))) {
        std::printf("[RawReaderTests] SKIP 203G raw test (dataset not present)\n");
        return;
    }
    livo::io::DatasetPaths ds;
    expect(livo::io::discover_dataset_ex(raw_ds, ds), "discover 203G pure raw dataset");
    expect(ds.lid_is_raw, "203G lidar detected as raw .lid");
    expect(ds.imu_is_raw, "203G imu detected as raw .dat");
    expect(ds.mot_file.empty(), "203G has no motor file");

    auto imu = livo::io::load_imu_auto(ds.imu_path);
    expect(imu.size() == 52811, "203G raw .dat exact 52811 ICM40609 samples");

    auto imgs = livo::io::list_images_unicode(ds.img_dir);
    expect(!imgs.empty(), "203G raw dataset images discovered");

    livo::io::UnifiedLidarReader lid;
    livo::io::RawLidarConfig cfg;
    cfg.frame_ms = 96;
    lid.configure(cfg);
    expect(lid.open(ds.lid_dir), "open 203G raw .lid stream");
    expect(lid.is_raw(), "203G reader is raw mode");

    uint64_t prev_ts = 0;
    size_t total_pts = 0;
    int got_frames = 0;
    livo::io::LidarFrame frm;
    while (got_frames < 12 && lid.next(frm)) {
        expect(frm.size() > 1000, "203G raw frame has >1000 pts");
        expect(frm.ts_ns > prev_ts, "203G raw frame timestamps strictly increasing");
        expect(frm.t.front() >= 0.0f && frm.t.back() <= 0.25f, "203G point relative times sane");
        for (size_t i = 1; i < frm.t.size(); ++i) {
            expect(frm.t[i] >= frm.t[i - 1], "203G frame points sorted by timestamp");
            if (frm.t[i] < frm.t[i - 1]) break;
        }
        prev_ts = frm.ts_ns;
        total_pts += frm.size();
        ++got_frames;
    }
    lid.close();   // 验证提前关闭后台解码线程无死锁
    expect(got_frames == 12, "203G raw reader produced 12 frames before early close");
    std::printf("[RawReaderTests] PASS 203G Mid360 raw: %d frames (%zu pts), %zu IMU, %zu imgs\n",
                got_frames, total_pts, imu.size(), imgs.size());
}

void test_raw_123g_motor_chinese_path() {
    // 使用 UTF-8 字面量验证中文路径 + 旋转电机 .lid/.mot + .dat
    const std::string raw_ds = u8"D:/Data/HandData/123G标定测试数据/雷达imu";
    if (!fs::exists(livo::io::path_from_str(raw_ds))) {
        std::printf("[RawReaderTests] SKIP 123G Chinese-path motor test (dataset not present)\n");
        return;
    }
    livo::io::DatasetPaths ds;
    expect(livo::io::discover_dataset_ex(raw_ds, ds), "discover 123G Chinese-path dataset");
    expect(ds.lid_is_raw, "123G lidar detected as raw .lid");
    expect(ds.imu_is_raw, "123G imu detected as raw .dat");
    expect(!ds.mot_file.empty(), "123G Motor/*.mot auto-discovered");

    auto imu = livo::io::load_imu_auto(ds.imu_path);
    expect(imu.size() == 86190, "123G Chinese-path .dat exact 86190 NavTech samples");

    livo::io::UnifiedLidarReader lid;
    livo::io::RawLidarConfig cfg;
    cfg.frame_ms = 96;
    cfg.mot_file = ds.mot_file;
    cfg.use_motor0 = true;
    lid.configure(cfg);
    expect(lid.open(ds.lid_dir), "open 123G raw .lid + .mot stream");
    expect(lid.is_raw(), "123G reader is raw mode");

    livo::io::LidarFrame frm;
    int got_frames = 0;
    size_t total_pts = 0;
    while (got_frames < 8 && lid.next(frm)) {
        expect(frm.size() > 100, "123G motor0 frame non-empty");
        for (size_t i = 0; i < frm.size(); i += 100) {
            expect(std::isfinite(frm.x[i]) && std::isfinite(frm.y[i]) && std::isfinite(frm.z[i]),
                   "123G motor0 coordinates finite");
        }
        total_pts += frm.size();
        ++got_frames;
    }
    lid.close();
    expect(got_frames == 8, "123G motor0 reader produced 8 frames before early close");
    std::printf("[RawReaderTests] PASS 123G Chinese-path motor0: %d frames (%zu pts), %zu IMU\n",
                got_frames, total_pts, imu.size());
}

void test_imu_reconcile_dat_vs_txt() {
    const std::string dat_133 = "D:/Data/HandData/fastlivo2-test/nei2_133_449/Pos/20261022084100.dat";
    const std::string txt_133 = "D:/Data/HandData/fastlivo2-test/nei2_133_449/Pos/20261022084100_IMU.txt";
    if (!fs::exists(livo::io::path_from_str(dat_133)) || !fs::exists(livo::io::path_from_str(txt_133))) {
        std::printf("[RawReaderTests] SKIP nei2_133_449 reconciliation (dataset not present)\n");
        return;
    }
    auto a = livo::io::load_imu_auto(dat_133);
    auto b = livo::io::load_imu_auto(txt_133);
    expect(a.size() == b.size() + 2, "nei2_133_449 .dat has 2 warm-up packets + all txt rows");
    double max_dt = 0.0, max_dv = 0.0;
    for (size_t i = 0; i < b.size(); ++i) {
        const auto& sa = a[i + 2];
        const auto& sb = b[i];
        max_dt = std::fmax(max_dt, std::fabs(sa.t - sb.t));
        max_dv = std::fmax(max_dv, std::fabs(double(sa.gx) - double(sb.gx)));
        max_dv = std::fmax(max_dv, std::fabs(double(sa.gy) - double(sb.gy)));
        max_dv = std::fmax(max_dv, std::fabs(double(sa.gz) - double(sb.gz)));
        max_dv = std::fmax(max_dv, std::fabs(double(sa.ax) - double(sb.ax)));
        max_dv = std::fmax(max_dv, std::fabs(double(sa.ay) - double(sb.ay)));
        max_dv = std::fmax(max_dv, std::fabs(double(sa.az) - double(sb.az)));
    }
    expect(max_dt < 1e-6, "nei2_133_449 timestamp agrees <1us");
    expect(max_dv < 1e-6, "nei2_133_449 float32 values agree <1e-6");
    std::printf("[RawReaderTests] PASS nei2_133_449 .dat vs _IMU.txt: %zu samples, max_dt=%.2e max_dv=%.2e\n",
                b.size(), max_dt, max_dv);
}

} // namespace

int main() {
    test_synthetic_fallback();
    test_raw_203g_mid360();
    test_raw_123g_motor_chinese_path();
    test_imu_reconcile_dat_vs_txt();
    if (g_failures > 0) {
        std::fprintf(stderr, "RawReaderTests FAILED with %d failure(s).\n", g_failures);
        return 1;
    }
    std::printf("ALL RawReaderTests PASSED!\n");
    return 0;
}
