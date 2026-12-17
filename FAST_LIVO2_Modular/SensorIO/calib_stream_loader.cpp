#include "calib_stream_loader.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace livo {
namespace io {

namespace {

// ============================================================================
// CalibDecoder.dll 最小 C ABI 定义（与 SpatialCalibration/libs/CalibDecoder
// v1.11 头文件严格对齐，免编译期跨仓头文件依赖，运行期 LoadLibraryW 动态加载）
// ============================================================================
struct CD_SCERROR {
    int i4MajorType;
    int i4ErrorType;
};

struct CD_OPTIONS {
    int i4Size;
    const char* szType;
    int i4Echo;
    double f8MinDist;
    double f8MaxDist;
    int i4MinRef;
    int i4MaxRef;
    int bFilterRepeat;
    int bLasOut;
    int bTxtSimple;
    int i4Stride;
    int bNoCorr;
    int bMotor0;
    const char* szMotFile;
    double f8MountAng[3];
    double f8ResAng[3];
    double f8MountT[3];
    const char* szTxtTwin;
};

struct CD_POINT {
    double f8X;
    double f8Y;
    double f8Z;
    double f8GpsSec;
    short i2GpsWeek;
    unsigned short u2Intensity;
    unsigned char u1Ring;
    unsigned char u1ReturnNo;
    unsigned char u1NumReturns;
    unsigned char u1Reserved;
};
static_assert(sizeof(CD_POINT) == 40, "CD_POINT ABI size mismatch");

struct CD_MOTOR0_POINT {
    double f8X;
    double f8Y;
    double f8Z;
    double f8GpsSec;
    double f8MotorDeg;
    short i2GpsWeek;
    unsigned short u2Intensity;
    unsigned char u1Ring;
    unsigned char u1ReturnNo;
    unsigned char u1NumReturns;
    unsigned char u1Reserved;
};
static_assert(sizeof(CD_MOTOR0_POINT) == 48, "CD_MOTOR0_POINT ABI size mismatch");

struct CD_STREAM_OPT {
    int i4Size;
    double f8MinDist;
    double f8MaxDist;
    double f8TimeBegin;
    double f8TimeEnd;
    int i4Stride;
    int i4Echo;
    int bForceSdk;
};

struct CD_IMU_SAMPLE {
    double f8GpsSec;
    double f8Gx;
    double f8Gy;
    double f8Gz;
    double f8Ax;
    double f8Ay;
    double f8Az;
    short i2GpsWeek;
    short i2TempCenti;
    unsigned int u4Flags;
};
static_assert(sizeof(CD_IMU_SAMPLE) == 64, "CD_IMU_SAMPLE ABI size mismatch");

struct CD_IMU_STREAM_OPT {
    int i4Size;
    double f8TimeBegin;
    double f8TimeEnd;
    int i4LeapSec;
};

using PFN_CD_LOG = void (*)(void*, const char*);
using PFN_CD_PROGRESS = void (*)(void*, int);
using PFN_CD_POINTS = int (*)(void*, const CD_POINT*, int);
using PFN_CD_MOTOR0_POINTS = int (*)(void*, const CD_MOTOR0_POINT*, int);
using PFN_CD_IMU_SAMPLES = int (*)(void*, const CD_IMU_SAMPLE*, int);

using PFN_SetResourceDir = void (*)(const char*);
using PFN_GetErrorString = const char* (*)(int);
using PFN_ReadLidStream = CD_SCERROR (*)(const char*, const CD_STREAM_OPT*,
                                         PFN_CD_POINTS, PFN_CD_LOG, PFN_CD_PROGRESS,
                                         void*, long long*);
using PFN_ReadLidMotor0Stream = CD_SCERROR (*)(const char*, const CD_OPTIONS*,
                                               double, double,
                                               PFN_CD_MOTOR0_POINTS, PFN_CD_LOG, PFN_CD_PROGRESS,
                                               void*, long long*);
using PFN_ReadImuStream = CD_SCERROR (*)(const char*, const CD_IMU_STREAM_OPT*,
                                         PFN_CD_IMU_SAMPLES, PFN_CD_LOG, PFN_CD_PROGRESS,
                                         void*, long long*);

struct CalibDecoderApi {
    bool loaded = false;
    bool attempted = false;
    std::string dll_dir_utf8;
    PFN_SetResourceDir set_resource_dir = nullptr;
    PFN_GetErrorString get_error_string = nullptr;
    PFN_ReadLidStream read_lid_stream = nullptr;
    PFN_ReadLidMotor0Stream read_lid_motor0_stream = nullptr;
    PFN_ReadImuStream read_imu_stream = nullptr;
};

static std::string to_lower_ascii(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

static bool has_ext_ci(const fs::path& p, const char* ext_lower) {
    return to_lower_ascii(path_to_utf8(p.extension())) == ext_lower;
}

static bool ends_with_ci(const std::string& s, const char* suffix_lower) {
    const std::string low = to_lower_ascii(s);
    const std::string suf(suffix_lower);
    return low.size() >= suf.size() && low.compare(low.size() - suf.size(), suf.size(), suf) == 0;
}

#ifdef _WIN32
static HMODULE try_load_from_dir(const fs::path& dir, std::string& loaded_dir_utf8) {
    const fs::path dll_path = dir / L"CalibDecoder.dll";
    std::error_code ec;
    if (!fs::exists(dll_path, ec)) return nullptr;
    HMODULE h = LoadLibraryExW(dll_path.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
    if (h) {
        loaded_dir_utf8 = path_to_utf8(dir);
    }
    return h;
}
#endif

static const CalibDecoderApi& get_calib_decoder_api() {
    static std::mutex s_mtx;
    static CalibDecoderApi s_api;
    std::lock_guard<std::mutex> lk(s_mtx);
    if (s_api.attempted) return s_api;
    s_api.attempted = true;

#ifdef _WIN32
    HMODULE hMod = nullptr;
    std::vector<fs::path> search_dirs;

    // 1. 当前可执行文件同目录
    wchar_t exe_buf[MAX_PATH] = {};
    const DWORD exe_len = GetModuleFileNameW(nullptr, exe_buf, MAX_PATH);
    if (exe_len > 0 && exe_len < MAX_PATH) {
        search_dirs.push_back(fs::path(exe_buf).parent_path());
    }
    // 2. 环境变量 LIVO_CALIB_DECODER_DIR
    wchar_t* env_dir = nullptr;
    size_t env_len = 0;
    if (_wdupenv_s(&env_dir, &env_len, L"LIVO_CALIB_DECODER_DIR") == 0 && env_dir != nullptr) {
        if (env_dir[0] != L'\0') {
            search_dirs.push_back(fs::path(env_dir));
        }
        std::free(env_dir);
    }
    // 3. 本机默认联编目录
    search_dirs.push_back(fs::path(L"E:\\StoneRecord\\ws-Work\\05_1_SpaticalCalibration\\build\\bin"));

    // 4. 仓库随附副本 ThirdParty/calib_decoder（CMake 传入源码树路径）。排在联编目录之后：
    //    联编目录存在时仍用其最新构建，不被仓库副本遮住
    search_dirs.push_back(path_from_str(LIVO_BUNDLED_DECODER_DIR));

    for (const fs::path& dir : search_dirs) {
        hMod = try_load_from_dir(dir, s_api.dll_dir_utf8);
        if (hMod) break;
    }
    // 5. 系统 PATH 兜底
    if (!hMod) {
        hMod = LoadLibraryW(L"CalibDecoder.dll");
        if (hMod) {
            wchar_t mod_buf[MAX_PATH] = {};
            const DWORD n = GetModuleFileNameW(hMod, mod_buf, MAX_PATH);
            if (n > 0 && n < MAX_PATH) {
                s_api.dll_dir_utf8 = path_to_utf8(fs::path(mod_buf).parent_path());
            }
        }
    }
    if (!hMod) {
        std::fprintf(stderr,
            "[CalibStream] 未能加载 CalibDecoder.dll（可设置环境变量 LIVO_CALIB_DECODER_DIR 指向其目录）\n");
        return s_api;
    }

    s_api.set_resource_dir = reinterpret_cast<PFN_SetResourceDir>(GetProcAddress(hMod, "CD_SetResourceDir"));
    s_api.get_error_string = reinterpret_cast<PFN_GetErrorString>(GetProcAddress(hMod, "CD_GetErrorString"));
    s_api.read_lid_stream = reinterpret_cast<PFN_ReadLidStream>(GetProcAddress(hMod, "CD_ReadLidStream"));
    s_api.read_lid_motor0_stream = reinterpret_cast<PFN_ReadLidMotor0Stream>(
        GetProcAddress(hMod, "CD_ReadLidMotor0Stream"));
    s_api.read_imu_stream = reinterpret_cast<PFN_ReadImuStream>(GetProcAddress(hMod, "CD_ReadImuStream"));

    if (s_api.set_resource_dir && !s_api.dll_dir_utf8.empty()) {
        s_api.set_resource_dir(s_api.dll_dir_utf8.c_str());
    }
    s_api.loaded = (s_api.read_lid_stream != nullptr);
    if (s_api.loaded) {
        std::printf("[CalibStream] 已加载 CalibDecoder.dll: %s (IMU=%s)\n",
                    s_api.dll_dir_utf8.c_str(), s_api.read_imu_stream ? "OK" : "MISSING");
    }
#endif
    return s_api;
}

// BASE 库欧拉角转旋转矩阵（GetRFromEulerAngleZYX 口径：Rx(-ex)*Ry(-ey)*Rz(-ez)，单位度）
static void base_zyx_to_rot(const double deg[3], double R[3][3]) {
    const double kD2R = 3.14159265358979323846 / 180.0;
    const double ax = -deg[0] * kD2R;
    const double ay = -deg[1] * kD2R;
    const double az = -deg[2] * kD2R;
    const double cx = std::cos(ax), sx = std::sin(ax);
    const double cy = std::cos(ay), sy = std::sin(ay);
    const double cz = std::cos(az), sz = std::sin(az);
    // R = Rx(ax) * Ry(ay) * Rz(az)
    const double a00 = cy * cz, a01 = -cy * sz, a02 = sy;
    const double a10 = sz,      a11 = cz,       a12 = 0.0;
    const double a20 = -sy * cz, a21 = sy * sz, a22 = cy;
    R[0][0] = a00;                  R[0][1] = a01;                  R[0][2] = a02;
    R[1][0] = cx * a10 - sx * a20;  R[1][1] = cx * a11 - sx * a21;  R[1][2] = cx * a12 - sx * a22;
    R[2][0] = sx * a10 + cx * a20;  R[2][1] = sx * a11 + cx * a21;  R[2][2] = sx * a12 + cx * a22;
}

static void mat3_mul(const double A[3][3], const double B[3][3], double C[3][3]) {
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
        }
    }
}

static bool is_nonzero3(const double v[3]) {
    return std::fabs(v[0]) > 1e-12 || std::fabs(v[1]) > 1e-12 || std::fabs(v[2]) > 1e-12;
}

static int64_t gpst_to_epoch_ns(short week, double gps_sec) {
    const int64_t sec_i = static_cast<int64_t>(std::floor(gps_sec));
    const int64_t ns_frac = static_cast<int64_t>(std::llround((gps_sec - static_cast<double>(sec_i)) * 1.0e9));
    return TXT_GPS_NS + static_cast<int64_t>(week) * 604800000000000LL + sec_i * 1000000000LL + ns_frac;
}

struct PendingPt {
    int64_t ns;
    float x, y, z;
    uint8_t refl;
    uint8_t line;
};

} // namespace

// ─────────────────── UTF-8 / Windows 宽路径安全互转 ───────────────────
bool has_non_ascii(const std::string& str) {
    for (unsigned char c : str) {
        if (c >= 0x80U) return true;
    }
    return false;
}

std::filesystem::path path_from_str(const std::string& str) {
    if (str.empty()) return std::filesystem::path();
#ifdef _WIN32
    if (!has_non_ascii(str)) {
        return std::filesystem::path(str);
    }
    // 优先按 UTF-8 严格解码；失败时回退系统 ANSI（兼容 Windows 控制台 GBK argv）
    int n = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS,
                                str.data(), static_cast<int>(str.size()), nullptr, 0);
    UINT cp = CP_UTF8;
    DWORD flags = MB_ERR_INVALID_CHARS;
    if (n <= 0) {
        cp = CP_ACP;
        flags = 0;
        n = MultiByteToWideChar(cp, flags, str.data(), static_cast<int>(str.size()), nullptr, 0);
    }
    if (n <= 0) return std::filesystem::path();
    std::wstring w(static_cast<size_t>(n), L'\0');
    MultiByteToWideChar(cp, flags, str.data(), static_cast<int>(str.size()), &w[0], n);
    return std::filesystem::path(w);
#else
    return std::filesystem::path(str);
#endif
}

std::string path_to_utf8(const std::filesystem::path& p) {
    if (p.empty()) return std::string();
#ifdef _WIN32
    const std::wstring& w = p.native();
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()),
                                      nullptr, 0, nullptr, nullptr);
    if (n <= 0) return std::string();
    std::string out(static_cast<size_t>(n), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()),
                        &out[0], n, nullptr, nullptr);
    return out;
#else
    return p.string();
#endif
}

// ─────────────────── 数据集自动发现 ───────────────────
bool discover_dataset_ex(const std::string& ds_root, DatasetPaths& out) {
    out = DatasetPaths{};
    const fs::path root = path_from_str(ds_root);
    const fs::path lid_p = root / L"Lidar";
    const fs::path pos_p = root / L"Pos";
    std::error_code ec;
    if (!fs::exists(lid_p, ec) || !fs::is_directory(lid_p, ec)) return false;
    out.lid_dir = path_to_utf8(lid_p);

    // 1) 判断 Lidar/ 是否有原始 .lid
    for (const auto& e : fs::directory_iterator(lid_p, ec)) {
        if (e.is_regular_file(ec) && has_ext_ci(e.path(), ".lid")) {
            out.lid_is_raw = true;
            break;
        }
    }

    // 2) 可选 Image/M（不存在不报错，允许纯 LIO 运行）
    const fs::path img_p = root / L"Image" / L"M";
    if (fs::exists(img_p, ec) && fs::is_directory(img_p, ec)) {
        out.img_dir = path_to_utf8(img_p);
    }

    // 3) 可选 Motor/*.mot（旋转电机雷达自动检测）
    const fs::path mot_dir = root / L"Motor";
    if (fs::exists(mot_dir, ec) && fs::is_directory(mot_dir, ec)) {
        std::vector<std::string> mots;
        for (const auto& e : fs::directory_iterator(mot_dir, ec)) {
            if (e.is_regular_file(ec) && has_ext_ci(e.path(), ".mot")) {
                mots.push_back(path_to_utf8(e.path()));
            }
        }
        std::sort(mots.begin(), mots.end());
        if (!mots.empty()) {
            out.mot_file = mots.front();
        }
    }

    // 4) Pos/ 发现 IMU：优先 .dat > .imu > _IMU.txt
    if (!fs::exists(pos_p, ec) || !fs::is_directory(pos_p, ec)) return false;
    std::vector<std::string> dats, imus, txts;
    for (const auto& e : fs::directory_iterator(pos_p, ec)) {
        if (!e.is_regular_file(ec)) continue;
        const std::string name = path_to_utf8(e.path().filename());
        const std::string full = path_to_utf8(e.path());
        if (has_ext_ci(e.path(), ".dat")) {
            dats.push_back(full);
        } else if (has_ext_ci(e.path(), ".imu")) {
            imus.push_back(full);
        } else if (ends_with_ci(name, "_imu.txt")) {
            txts.push_back(full);
        }
    }
    std::sort(dats.begin(), dats.end());
    std::sort(imus.begin(), imus.end());
    std::sort(txts.begin(), txts.end());
    if (!dats.empty()) {
        out.imu_path = dats.front();
        out.imu_is_raw = true;
    } else if (!imus.empty()) {
        out.imu_path = imus.front();
        out.imu_is_raw = true;
    } else if (!txts.empty()) {
        out.imu_path = txts.front();
        out.imu_is_raw = false;
    }
    return !out.imu_path.empty();
}

// ─────────────────── IMU 自动直读（.dat / .imu / .txt） ───────────────────
std::vector<ImuSample> load_imu_auto(const std::string& path) {
    if (path.empty()) return {};
    const fs::path p = path_from_str(path);
    const bool is_raw = has_ext_ci(p, ".dat") || has_ext_ci(p, ".imu");
    if (!is_raw) {
        return load_imu_txt(path);
    }

    const CalibDecoderApi& api = get_calib_decoder_api();
    if (!api.loaded || !api.read_imu_stream) {
        std::fprintf(stderr, "[CalibStream] 无法直读原始 IMU（CalibDecoder.dll 缺失或版本不含 CD_ReadImuStream）: %s\n",
                     path.c_str());
        return {};
    }

    struct ImuCollectCtx {
        std::vector<ImuSample> samples;
    } ctx;
    ctx.samples.reserve(65536);

    auto on_samples = [](void* pCtx, const CD_IMU_SAMPLE* pstSamples, int i4Count) -> int {
        auto* c = static_cast<ImuCollectCtx*>(pCtx);
        for (int i = 0; i < i4Count; ++i) {
            const CD_IMU_SAMPLE& s = pstSamples[i];
            ImuSample dst;
            dst.t = GPS_UNIX + static_cast<double>(s.i2GpsWeek) * 604800.0 + s.f8GpsSec;
            dst.gx = static_cast<float>(s.f8Gx);
            dst.gy = static_cast<float>(s.f8Gy);
            dst.gz = static_cast<float>(s.f8Gz);
            dst.ax = static_cast<float>(s.f8Ax);
            dst.ay = static_cast<float>(s.f8Ay);
            dst.az = static_cast<float>(s.f8Az);
            c->samples.push_back(dst);
        }
        return 0;
    };
    auto on_log = [](void*, const char* msg) {
        if (msg) std::printf("[CalibStream] %s\n", msg);
    };

    const std::string utf8_path = path_to_utf8(p);
    long long total = 0;
    const CD_SCERROR err = api.read_imu_stream(
        utf8_path.c_str(), nullptr, on_samples, on_log, nullptr, &ctx, &total);
    if (err.i4MajorType != 0 || err.i4ErrorType != 0) {
        const char* es = api.get_error_string ? api.get_error_string(err.i4ErrorType) : "unknown";
        std::fprintf(stderr, "[CalibStream] CD_ReadImuStream 失败 (%d,%d: %s): %s\n",
                     err.i4MajorType, err.i4ErrorType, es ? es : "", utf8_path.c_str());
        return {};
    }
    return ctx.samples;
}

std::vector<ImageItem> list_images_unicode(const std::string& dir) {
    if (dir.empty()) return {};
    const fs::path root = path_from_str(dir);
    std::error_code ec;
    if (!fs::exists(root, ec) || !fs::is_directory(root, ec)) return {};
    std::vector<std::pair<std::string, std::string>> items;   // (filename_utf8, full_utf8)
    auto grab = [&](const fs::path& d) {
        if (!fs::exists(d, ec)) return;
        for (const auto& e : fs::directory_iterator(d, ec)) {
            if (!e.is_regular_file(ec)) continue;
            const std::string n = path_to_utf8(e.path().filename());
            if (n.size() > 8 && n.substr(n.size() - 6) == "-M.JPG") {
                items.emplace_back(n, path_to_utf8(e.path()));
            }
        }
    };
    grab(root);
    for (const auto& e : fs::directory_iterator(root, ec)) {
        if (e.is_directory(ec)) grab(e.path());
    }
    std::sort(items.begin(), items.end(),
              [](const auto& a, const auto& b) { return a.second < b.second; });
    std::vector<ImageItem> out;
    out.reserve(items.size());
    for (const auto& kv : items) {
        int w = 0, sec = 0, ms = 0;
        if (std::sscanf(kv.first.c_str(), "%d-%d-%d_", &w, &sec, &ms) != 3) continue;
        ImageItem it;
        it.t = GPS_UNIX + w * 604800.0 + sec + ms / 1000.0;
        it.path = kv.second;
        out.push_back(std::move(it));
    }
    return out;
}

// ─────────────────── UnifiedLidarReader（原始 .lid 流式 + .txt 回退） ───────────────────
struct UnifiedLidarReader::Impl {
    static constexpr size_t kMaxQueuedFrames = 8;

    RawLidarConfig cfg;
    bool raw_mode = false;
    std::vector<std::string> raw_files;
    TxtLidReader txt_reader;

    bool has_m2b = false;
    bool apply_m2b = false;   // 仅在旋转电机(use_motor0 && !mot_file.empty())模式下生效，固定雷达不触发
    double R_m2b[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    double t_m2b[3] = {0, 0, 0};

    int64_t frame_ns = 96000000LL;
    int64_t tail_min_ns = 48000000LL;

    std::thread producer;
    std::mutex mtx;
    std::condition_variable cv_not_empty;
    std::condition_variable cv_not_full;
    std::deque<LidarFrame> queue;
    std::atomic<bool> stop{false};
    bool producer_done = false;
    std::atomic<uint64_t> n_frames{0};
    std::atomic<uint64_t> n_points{0};

    // 仅由后台生产线程访问的组帧缓冲
    bool frame_open = false;
    int64_t frame_start_ns = 0;
    std::vector<PendingPt> pending;

    void setup_m2b() {
        has_m2b = is_nonzero3(cfg.m2b_ang) || is_nonzero3(cfg.m2b_err) || is_nonzero3(cfg.m2b_t);
        if (!has_m2b) return;
        double R_ang[3][3], R_err[3][3];
        base_zyx_to_rot(cfg.m2b_ang, R_ang);
        base_zyx_to_rot(cfg.m2b_err, R_err);
        mat3_mul(R_err, R_ang, R_m2b);
        t_m2b[0] = cfg.m2b_t[0];
        t_m2b[1] = cfg.m2b_t[1];
        t_m2b[2] = cfg.m2b_t[2];
    }

    bool push_frame(LidarFrame&& frm) {
        std::unique_lock<std::mutex> lk(mtx);
        cv_not_full.wait(lk, [&] { return stop.load() || queue.size() < kMaxQueuedFrames; });
        if (stop.load()) return false;
        n_frames.fetch_add(1, std::memory_order_relaxed);
        n_points.fetch_add(frm.size(), std::memory_order_relaxed);
        queue.push_back(std::move(frm));
        cv_not_empty.notify_one();
        return true;
    }

    bool flush_pending(bool is_file_end) {
        if (pending.empty()) {
            frame_open = false;
            return !stop.load();
        }
        std::stable_sort(pending.begin(), pending.end(),
                         [](const PendingPt& a, const PendingPt& b) { return a.ns < b.ns; });
        const int64_t t0 = pending.front().ns;
        const int64_t span = pending.back().ns - t0;
        if (is_file_end && span < tail_min_ns) {
            pending.clear();
            frame_open = false;
            return !stop.load();
        }
        LidarFrame out;
        out.ts_ns = static_cast<uint64_t>(t0);
        const size_t n = pending.size();
        out.x.resize(n);
        out.y.resize(n);
        out.z.resize(n);
        out.t.resize(n);
        out.refl.resize(n);
        out.line.resize(n);
        for (size_t i = 0; i < n; ++i) {
            const PendingPt& p = pending[i];
            out.x[i] = p.x;
            out.y[i] = p.y;
            out.z[i] = p.z;
            out.refl[i] = p.refl;
            out.line[i] = p.line;
            out.t[i] = static_cast<float>(static_cast<double>(p.ns - t0) * 1.0e-9);
        }
        pending.clear();
        frame_open = false;
        return push_frame(std::move(out));
    }

    int ingest_point(double x, double y, double z, short week, double gps_sec,
                     uint16_t intensity, uint8_t ring) {
        if (stop.load()) return 1;
        if (apply_m2b) {
            const double bx = R_m2b[0][0] * x + R_m2b[0][1] * y + R_m2b[0][2] * z + t_m2b[0];
            const double by = R_m2b[1][0] * x + R_m2b[1][1] * y + R_m2b[1][2] * z + t_m2b[1];
            const double bz = R_m2b[2][0] * x + R_m2b[2][1] * y + R_m2b[2][2] * z + t_m2b[2];
            x = bx; y = by; z = bz;
        }
        const int64_t pt_ns = gpst_to_epoch_ns(week, gps_sec);
        if (!frame_open) {
            frame_open = true;
            frame_start_ns = pt_ns;
        } else if ((pt_ns - frame_start_ns >= frame_ns)
                   || (frame_start_ns - pt_ns > 500000000LL)) {
            if (!flush_pending(false)) return 1;
            frame_open = true;
            frame_start_ns = pt_ns;
        }
        PendingPt p;
        p.ns = pt_ns;
        p.x = static_cast<float>(x);
        p.y = static_cast<float>(y);
        p.z = static_cast<float>(z);
        p.refl = static_cast<uint8_t>(intensity > 255U ? 255U : intensity);
        p.line = ring;
        pending.push_back(p);
        return 0;
    }

    void run_producer() {
        const CalibDecoderApi& api = get_calib_decoder_api();
        if (!api.loaded) {
            std::lock_guard<std::mutex> lk(mtx);
            producer_done = true;
            cv_not_empty.notify_all();
            return;
        }

        const bool use_motor0 = cfg.use_motor0 && !cfg.mot_file.empty() && (api.read_lid_motor0_stream != nullptr);
        apply_m2b = use_motor0 && has_m2b;
        const std::string mot_utf8 = use_motor0 ? path_to_utf8(path_from_str(cfg.mot_file)) : std::string();
        pending.reserve(32768);

        auto on_pts = [](void* pCtx, const CD_POINT* pts, int cnt) -> int {
            auto* self = static_cast<Impl*>(pCtx);
            for (int i = 0; i < cnt; ++i) {
                if (self->ingest_point(pts[i].f8X, pts[i].f8Y, pts[i].f8Z,
                                       pts[i].i2GpsWeek, pts[i].f8GpsSec,
                                       pts[i].u2Intensity, pts[i].u1Ring) != 0) {
                    return 1;
                }
            }
            return 0;
        };
        auto on_m0_pts = [](void* pCtx, const CD_MOTOR0_POINT* pts, int cnt) -> int {
            auto* self = static_cast<Impl*>(pCtx);
            for (int i = 0; i < cnt; ++i) {
                if (self->ingest_point(pts[i].f8X, pts[i].f8Y, pts[i].f8Z,
                                       pts[i].i2GpsWeek, pts[i].f8GpsSec,
                                       pts[i].u2Intensity, pts[i].u1Ring) != 0) {
                    return 1;
                }
            }
            return 0;
        };
        auto on_log = [](void*, const char* msg) {
            if (msg) std::printf("[CalibStream] %s\n", msg);
        };

        for (const std::string& lid_utf8 : raw_files) {
            if (stop.load()) break;
            frame_open = false;
            pending.clear();
            long long file_pts = 0;
            CD_SCERROR err = {0, 0};

            if (use_motor0) {
                CD_OPTIONS opt;
                std::memset(&opt, 0, sizeof(opt));
                opt.i4Size = static_cast<int>(sizeof(CD_OPTIONS));
                opt.szType = "auto";
                opt.i4Echo = cfg.echo;
                opt.f8MinDist = cfg.min_dist;
                opt.f8MaxDist = cfg.max_dist;
                opt.i4MinRef = 0;
                opt.i4MaxRef = 255;
                opt.bFilterRepeat = 1;
                opt.bMotor0 = 1;
                opt.szMotFile = mot_utf8.c_str();
                std::memcpy(opt.f8MountAng, cfg.mount_ang, sizeof(opt.f8MountAng));
                std::memcpy(opt.f8ResAng, cfg.res_ang, sizeof(opt.f8ResAng));
                std::memcpy(opt.f8MountT, cfg.mount_t, sizeof(opt.f8MountT));
                err = api.read_lid_motor0_stream(
                    lid_utf8.c_str(), &opt, 0.0, 0.0,
                    on_m0_pts, on_log, nullptr, this, &file_pts);
            } else {
                CD_STREAM_OPT opt;
                std::memset(&opt, 0, sizeof(opt));
                opt.i4Size = static_cast<int>(sizeof(CD_STREAM_OPT));
                opt.f8MinDist = cfg.min_dist;
                opt.f8MaxDist = cfg.max_dist;
                opt.i4Stride = 1;
                opt.i4Echo = cfg.echo;
                err = api.read_lid_stream(
                    lid_utf8.c_str(), &opt,
                    on_pts, on_log, nullptr, this, &file_pts);
            }

            if (!stop.load()) {
                flush_pending(true);
            }
            if ((err.i4MajorType != 0 || err.i4ErrorType != 0) && err.i4ErrorType != 18) {
                const char* es = api.get_error_string ? api.get_error_string(err.i4ErrorType) : "unknown";
                std::fprintf(stderr, "[CalibStream] 解码 %s 返回 (%d,%d: %s)\n",
                             lid_utf8.c_str(), err.i4MajorType, err.i4ErrorType, es ? es : "");
            }
        }

        std::lock_guard<std::mutex> lk(mtx);
        producer_done = true;
        cv_not_empty.notify_all();
    }

    void stop_producer() {
        stop.store(true);
        cv_not_full.notify_all();
        cv_not_empty.notify_all();
        if (producer.joinable()) {
            producer.join();
        }
        queue.clear();
        pending.clear();
        frame_open = false;
        producer_done = false;
    }
};

UnifiedLidarReader::UnifiedLidarReader() : impl_(std::make_unique<Impl>()) {}
UnifiedLidarReader::~UnifiedLidarReader() { close(); }

void UnifiedLidarReader::configure(const RawLidarConfig& cfg) {
    impl_->cfg = cfg;
    int ms = cfg.frame_ms;
    if (ms < 20 || ms > 2000) ms = 96;
    impl_->frame_ns = static_cast<int64_t>(ms) * 1000000LL;
    impl_->tail_min_ns = std::min<int64_t>(impl_->frame_ns / 2, 50000000LL);
    impl_->txt_reader.set_format(cfg.txt_format);
    impl_->txt_reader.set_frame_ms(ms);
    impl_->setup_m2b();
}

bool UnifiedLidarReader::open(const std::string& dir_or_file) {
    close();
    impl_->raw_files.clear();
    impl_->raw_mode = false;
    impl_->n_frames.store(0);
    impl_->n_points.store(0);

    const fs::path p = path_from_str(dir_or_file);
    std::error_code ec;
    if (fs::exists(p, ec) && fs::is_directory(p, ec)) {
        for (const auto& e : fs::directory_iterator(p, ec)) {
            if (e.is_regular_file(ec) && has_ext_ci(e.path(), ".lid")) {
                impl_->raw_files.push_back(path_to_utf8(e.path()));
            }
        }
        std::sort(impl_->raw_files.begin(), impl_->raw_files.end());
    } else if (fs::exists(p, ec) && has_ext_ci(p, ".lid")) {
        impl_->raw_files.push_back(path_to_utf8(p));
    }

    if (!impl_->raw_files.empty()) {
        const CalibDecoderApi& api = get_calib_decoder_api();
        if (!api.loaded) return false;
        impl_->raw_mode = true;
        impl_->stop.store(false);
        impl_->producer_done = false;
        impl_->producer = std::thread([this] { impl_->run_producer(); });
        return true;
    }

    return impl_->txt_reader.open(dir_or_file);
}

bool UnifiedLidarReader::next(LidarFrame& out) {
    if (!impl_->raw_mode) {
        return impl_->txt_reader.next(out);
    }
    std::unique_lock<std::mutex> lk(impl_->mtx);
    impl_->cv_not_empty.wait(lk, [&] {
        return !impl_->queue.empty() || impl_->producer_done || impl_->stop.load();
    });
    if (impl_->queue.empty()) return false;
    out = std::move(impl_->queue.front());
    impl_->queue.pop_front();
    impl_->cv_not_full.notify_one();
    return true;
}

void UnifiedLidarReader::close() {
    if (impl_) {
        impl_->stop_producer();
    }
}

bool UnifiedLidarReader::is_raw() const { return impl_->raw_mode; }

const std::vector<std::string>& UnifiedLidarReader::files() const {
    return impl_->raw_mode ? impl_->raw_files : impl_->txt_reader.files();
}

uint64_t UnifiedLidarReader::frames() const {
    return impl_->raw_mode ? impl_->n_frames.load() : impl_->txt_reader.frames();
}

uint64_t UnifiedLidarReader::points() const {
    return impl_->raw_mode ? impl_->n_points.load() : impl_->txt_reader.rows();
}

} // namespace io
} // namespace livo
