// result_viewer.cpp —— 结果浏览程序: 把一次解算的产物弹窗做三维浏览(不参与解算)
// 两种模式:
//   结果模式(默认): result/<seq>.txt(200Hz轨迹) + pcd/*.pcd(带色 或 带强度) 一次性载入, 整图浏览
//   采集回放(--ds): 解码原始雷达流(.lid), 按轨迹位姿把每帧点摆到世界系; 光标走到哪一帧, 点云就累积到哪一帧,
//                   当前帧品红高亮 —— 按采集过程一帧一帧重放(默认原速, 可调速/单步)
// 图像: --ds 自动发现数据集的图像目录(或 --img 手动指定) → 按光标时刻联动显示当时相机图像(右下角画中画; 文件名: GPS周-周内秒-毫秒_序号-M.JPG)
// 操作: 左键拖动=旋转  右键或Shift+左键拖动=平移  滚轮=缩放  滑条=移动光标
//       空格=播放/暂停  A/D=单步一帧雷达  Z/C=上一张/下一张图像  =/-=倍速×2/÷2  R=复位视角  Q/ESC=退出
//       (窗口已解除输入法关联, 中文输入法开启时按键同样有效)
// 用法: result_viewer --traj <Output/Log/result/<seq>.txt> [--ds <数据集根目录>] [--img <图像目录>]
//   pcd目录取轨迹所在 result/ 的同级 pcd/ (即 Output/Log/pcd); 采集回放用的雷达外参/切帧/解码配置取自
//   轨迹旁的 <seq>_effective_params.yaml(缺项用与 replay_runner 相同的默认值)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include "calib_stream_loader.h"

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>   // SetConsoleOutputCP: 源码字面量为UTF-8, 控制台默认GBK会乱码
#include <imm.h>       // ImmAssociateContext: 解除窗口的输入法关联
#pragma comment(lib, "imm32.lib")
#endif

namespace fs = std::filesystem;

namespace {

constexpr char kWin[] = "FAST-LIVO2 result viewer";   // 三维窗口
constexpr int kWidth = 1600, kHeight = 900;           // 三维窗口尺寸
constexpr int kCamHeight = 300;                       // 画中画相机图像高度(像素)
constexpr double kFovDeg = 50.0;                      // 垂直视场角
constexpr size_t kDrawBudget = 2000000;               // 每帧最多光栅化的点数(超出按步长抽稀)
constexpr int kMaxPull = 40;                          // 采集回放每轮界面循环最多解码的雷达帧数(防止拖滑条卡住界面)
const cv::Vec3b kCurColor(255, 0, 255);               // 采集回放当前帧的高亮色(BGR品红; 高度色带里没有这个颜色)

// 紧凑顶点: 坐标 + 颜色, 连续存放便于光栅化遍历
struct Vertex { float x, y, z; uint8_t b, g, r, a; };
struct Pose { double t; cv::Vec3d p, v; cv::Vec4d q; };   // q=(x,y,z,w) 机体→世界

// 四元数旋转: v' = v + 2w(u×v) + 2u×(u×v)
inline cv::Vec3d qrot(const cv::Vec4d& q, const cv::Vec3d& v) {
    const cv::Vec3d u(q[0], q[1], q[2]);
    const cv::Vec3d c = 2.0 * u.cross(v);
    return v + q[3] * c + u.cross(c);
}

// 兼容中文路径的图像解码(与 replay_runner 同款)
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

// 读取轨迹行: t px py pz qx qy qz qw vx vy vz (LIVMapper::WriteEvoPose 格式)
std::vector<Pose> load_traj(const fs::path& file) {
    std::vector<Pose> poses;
    std::ifstream fin(file);
    std::string line;
    while (std::getline(fin, line)) {
        std::istringstream ss(line);
        Pose ps;
        if (ss >> ps.t >> ps.p[0] >> ps.p[1] >> ps.p[2] >> ps.q[0] >> ps.q[1] >> ps.q[2] >> ps.q[3]
              >> ps.v[0] >> ps.v[1] >> ps.v[2]) {
            poses.push_back(ps);
        }
    }
    return poses;
}

// 读一个二进制pcd并追加到顶点数组。文件头是逐行"关键字 值..."直到 DATA 行, 之后紧跟点数据;
// 按字段名算偏移, 兼容 PointXYZRGB(x y z rgb) 与 PointXYZINormal(含 intensity) 两种存盘布局。
// 自行解析而不调 PCL 读文件函数: 后者只收窄字符串路径, 中文路径会失败
void load_pcd(const fs::path& file, std::vector<Vertex>& out) {
    std::ifstream fin(file, std::ios::binary);
    const auto skip = [&](const char* why) {
        std::printf("[viewer] 跳过%s的pcd: %s\n", why, livo::io::path_to_utf8(file.filename()).c_str());
    };
    const auto words = [](std::istringstream& ss) {
        std::vector<std::string> v;
        std::string w;
        while (ss >> w) v.push_back(w);
        return v;
    };
    std::vector<std::string> names, sizes, counts;
    size_t n = 0;
    std::string line, kind;
    while (fin && std::getline(fin, line)) {
        std::istringstream ss(line);
        std::string key;
        ss >> key;
        if (key == "FIELDS") names = words(ss);
        else if (key == "SIZE") sizes = words(ss);
        else if (key == "COUNT") counts = words(ss);
        else if (key == "POINTS") ss >> n;
        else if (key == "DATA") { ss >> kind; break; }
    }
    if (!fin || kind != "binary" || n == 0 || names.size() < 3 || names.size() != sizes.size() ||
        names[0] != "x" || names[1] != "y" || names[2] != "z" ||
        sizes[0] != "4" || sizes[1] != "4" || sizes[2] != "4") {
        skip("无法识别");
        return;
    }
    std::vector<int> off(names.size());      // 各字段在单点内的字节偏移
    size_t step = 0;
    for (size_t i = 0; i < names.size(); ++i) {
        off[i] = int(step);
        step += size_t(std::stoi(sizes[i])) * (i < counts.size() ? size_t(std::stoi(counts[i])) : 1);
    }
    const auto index = [&](const char* name) {
        for (size_t i = 0; i < names.size(); ++i) {
            if (names[i] == name) return int(i);
        }
        return -1;
    };
    const int ix = index("x"), irgb = index("rgb"), iint = index("intensity");
    std::vector<char> body(n * step);
    fin.read(body.data(), std::streamsize(body.size()));
    n = std::min(n, size_t(fin.gcount()) / step);
    for (size_t i = 0; i < n; ++i) {
        const char* base = body.data() + i * step;
        Vertex vt{};
        std::memcpy(&vt.x, base + off[ix], 12);             // x,y,z 相邻三个float
        uint32_t c = 0;
        float intensity = 0.0f;
        if (irgb >= 0) {                                     // PCL打包色: 0x00BBGGRR
            std::memcpy(&c, base + off[irgb], 4);
            vt.b = c >> 16; vt.g = c >> 8; vt.r = c;
        } else if (iint >= 0) {                              // 无颜色时用反射强度作灰度
            std::memcpy(&intensity, base + off[iint], 4);
            vt.b = vt.g = vt.r = uint8_t(std::clamp(intensity, 0.0f, 255.0f));
        } else {
            vt.b = vt.g = vt.r = 200;
        }
        out.push_back(vt);
    }
}

// 按文件名(=时间戳)顺序读取目录下全部pcd
std::vector<Vertex> load_cloud(const fs::path& dir) {
    std::vector<fs::path> files;
    if (fs::is_directory(dir)) {
        for (const auto& e : fs::directory_iterator(dir)) {
            if (e.path().extension() == ".pcd") files.push_back(e.path());
        }
    }
    std::sort(files.begin(), files.end());
    std::vector<Vertex> pts;
    for (const auto& f : files) {
        const size_t before = pts.size();
        load_pcd(f, pts);
        std::printf("[viewer] %s: %zu 点\n", livo::io::path_to_utf8(f.filename()).c_str(), pts.size() - before);
    }
    return pts;
}

// 采集回放: 逐帧解码原始雷达流, 按轨迹位姿摆到世界系后顺序累积(帧序=时间序, 光标回退只需少画, 不用重解)
class ScanPlayer {
public:
    // 雷达外参/盲区/切帧/解码配置取自轨迹旁的生效参数快照 <seq>_effective_params.yaml, 缺项沿用默认值
    bool open(const fs::path& traj_file, const livo::io::DatasetPaths& ds, const std::vector<Pose>& poses, std::string& why) {
        poses_ = &poses;
        double z_sum = 0.0;
        for (const Pose& ps : poses) z_sum += ps.p[2];
        z_mid_ = z_sum / double(poses.size());

        const fs::path snap = traj_file.parent_path() /
            livo::io::path_from_str(livo::io::path_to_utf8(traj_file.stem()) + "_effective_params.yaml");
        std::ifstream fin(snap);
        const bool has = fin.good();
        const YAML::Node cfg = has ? YAML::Load(fin) : YAML::Load("{}");   // 无快照 = 空映射(所有项走默认值)
        // 注意: 缺节/缺键一律返回"未定义节点"(cfg[key]对缺失项的返回值)。
        // 不能用默认构造的YAML::Node()兜底: 它在bool判断里为真, 而对它调as<T>()会抛InvalidNode
        const auto get = [&](const char* sec, const char* key) {
            const YAML::Node s = cfg[sec];
            return s ? s[key] : s;
        };
        const auto num = [&](const char* sec, const char* key, double def) {
            const YAML::Node n = get(sec, key);
            return n ? n.as<double>() : def;
        };
        const auto vec3 = [&](const char* key, double* out) {
            const YAML::Node n = get("raw_calib", key);
            if (n && n.size() >= 3) {
                for (int i = 0; i < 3; ++i) out[i] = n[i].as<double>();
            }
        };
        // 与 replay_runner 的 RawLidarConfig 取值逐项一致
        livo::io::RawLidarConfig rc;
        rc.txt_format = int(num("preprocess", "lidar_txt_format", rc.txt_format));
        rc.frame_ms = int(num("preprocess", "lidar_frame_ms", rc.frame_ms));
        const YAML::Node motor0 = get("raw_calib", "use_motor0");   // 布尔项, 不能走num
        if (motor0) rc.use_motor0 = motor0.as<bool>();
        rc.min_dist = num("raw_calib", "min_dist", rc.min_dist);
        rc.max_dist = num("raw_calib", "max_dist", rc.max_dist);
        rc.echo = int(num("raw_calib", "echo", rc.echo));
        vec3("motor_mount_ang", rc.mount_ang);
        vec3("motor_res_ang", rc.res_ang);
        vec3("motor_mount_t", rc.mount_t);
        vec3("motor_to_body_ang", rc.m2b_ang);
        vec3("motor_to_body_err", rc.m2b_err);
        vec3("motor_to_body_t", rc.m2b_t);
        rc.mot_file = ds.mot_file;
        blind_ = num("preprocess", "blind", 0.3);
        max_range_ = num("preprocess", "max_range", 0.0);
        const YAML::Node r = get("extrin_calib", "extrinsic_R"), tr = get("extrin_calib", "extrinsic_T");   // 雷达→IMU
        if (r && r.size() == 9) {
            for (int i = 0; i < 9; ++i) ext_r_.val[i] = r[i].as<double>();
        }
        if (tr && tr.size() == 3) {
            for (int i = 0; i < 3; ++i) ext_t_[i] = tr[i].as<double>();
        }
        std::printf("[viewer] 采集回放: 雷达 %s | 切帧 %dms | 盲区 %.2fm | 参数快照%s\n",
                    ds.lid_dir.c_str(), rc.frame_ms, blind_, has ? "(已读)" : "(无, 用默认值)");

        lid_.configure(rc);
        if (!lid_.open(ds.lid_dir)) {
            why = "Lidar目录无可读雷达文件: " + ds.lid_dir;
            return false;
        }
        return true;
    }

    // 解码并累积"结束时刻<=t"的全部帧; 返回true=已全部就绪(false=解码中, 下一轮继续)
    bool advance(double t) {
        for (int n = 0; !eof_ && last_end_ <= t && n < kMaxPull; ++n) pull();
        return eof_ || last_end_ > t;
    }
    // 保证时刻t之后还有已解码的帧, 返回其中第一帧的结束时刻(没有返回-1); 供"下一帧"步进
    double next_end(double t) {
        for (; !eof_ && (end_.empty() || end_.back() <= t);) pull();
        const auto it = std::upper_bound(end_.begin(), end_.end(), t);
        return it != end_.end() ? *it : -1.0;
    }
    // 时刻t之前最近的一个帧结束时刻(没有返回-1); 供"上一帧"步进
    double prev_end(double t) const {
        const auto it = std::lower_bound(end_.begin(), end_.end(), t);
        return it != end_.begin() ? *(it - 1) : -1.0;
    }

    size_t done(double t) const { return std::upper_bound(end_.begin(), end_.end(), t) - end_.begin(); }   // 结束时刻<=t的帧数
    size_t begin(size_t k) const { return k == 0 ? 0 : last_[k - 1]; }   // 第k帧首点下标
    size_t last(size_t k) const { return last_[k]; }                     // 第k帧末点下标(开区间)
    const std::vector<Vertex>& pts() const { return pts_; }
    bool eof() const { return eof_; }

private:
    // 解一帧并累积; 与轨迹时间无重叠的帧(首个位姿之前, 解算未用到)丢弃
    void pull() {
        livo::io::LidarFrame f;
        if (!lid_.next(f) || f.size() == 0) {
            eof_ = true;
            return;
        }
        const double t0 = double(f.ts_ns) * 1e-9;
        double t_end = t0;
        for (float t : f.t) t_end = std::max(t_end, t0 + t);
        last_end_ = t_end;
        if (t_end < poses_->front().t) return;
        if (pts_.size() + f.size() > pts_.capacity()) pts_.reserve(pts_.size() + 8000000);   // 分块扩容, 避免大数组反复翻倍
        for (size_t i = 0; i < f.size(); ++i) {
            const cv::Vec3d pl(f.x[i], f.y[i], f.z[i]);
            const double r2 = pl.dot(pl);
            if (r2 < blind_ * blind_ || (max_range_ > 0.0 && r2 > max_range_ * max_range_)) continue;   // 与解算同样的盲区/量程过滤
            cv::Vec3d p;
            cv::Vec4d q;
            pose_at(t0 + f.t[i], p, q);
            const cv::Vec3d w = qrot(q, ext_r_ * pl + ext_t_) + p;
            const cv::Vec3b c = color(w[2]);
            pts_.push_back({float(w[0]), float(w[1]), float(w[2]), c[0], c[1], c[2], 0});
        }
        end_.push_back(t_end);
        last_.push_back(pts_.size());
    }

    // 时刻t的位姿: 轨迹约5ms一行, 相邻两行间位置线性插值 + 姿态归一化线性插值; 两端取端值
    void pose_at(double t, cv::Vec3d& p, cv::Vec4d& q) const {
        const std::vector<Pose>& ps = *poses_;
        const size_t k = std::upper_bound(ps.begin(), ps.end(), t, [](double tt, const Pose& a) { return tt < a.t; }) - ps.begin();
        if (k == 0) { p = ps.front().p; q = ps.front().q; return; }
        if (k == ps.size()) { p = ps.back().p; q = ps.back().q; return; }
        const Pose &a = ps[k - 1], &b = ps[k];
        const double u = (t - a.t) / (b.t - a.t);
        p = a.p + (b.p - a.p) * u;
        q = a.q + (b.q * (a.q.dot(b.q) < 0.0 ? -1.0 : 1.0) - a.q) * u;   // 取同半球后线性插值
        q *= 1.0 / std::max(cv::norm(q), 1e-12);
    }

    // 高度着色(蓝低红高): 以设备平均高度为中心上下各3m
    cv::Vec3b color(double z) const {
        static const double stops[5][3] = {{255, 60, 0}, {255, 220, 0}, {0, 200, 0}, {0, 200, 255}, {0, 40, 255}};   // BGR
        const double u = std::clamp((z - z_mid_) / 6.0 + 0.5, 0.0, 1.0) * 4.0;
        const int k = std::min(int(u), 3);
        cv::Vec3b c;
        for (int i = 0; i < 3; ++i) c[i] = uint8_t(stops[k][i] + (stops[k + 1][i] - stops[k][i]) * (u - k));
        return c;
    }

    livo::io::UnifiedLidarReader lid_;
    const std::vector<Pose>* poses_ = nullptr;
    double z_mid_ = 0.0, blind_ = 0.3, max_range_ = 0.0, last_end_ = -1.0;
    cv::Vec3d ext_t_{0, 0, 0};
    cv::Matx33d ext_r_ = cv::Matx33d::eye();
    bool eof_ = false;
    std::vector<Vertex> pts_;     // 世界系点, 按帧序累积
    std::vector<double> end_;     // 各帧结束时刻
    std::vector<size_t> last_;    // 各帧末点下标
};

// 轨道相机的一帧投影参数: 眼点 / 视线f / 右r / 上u / 焦距(像素) / 近平面
struct View {
    cv::Vec3d eye, f, r, u;
    double fpx, nearz;
};

// 世界点 → 像素坐标与沿视线深度; 返回false = 在近平面之后
inline bool project(const View& v, const cv::Vec3d& p, double& sx, double& sy, double& depth) {
    const cv::Vec3d d = p - v.eye;
    depth = d.dot(v.f);
    if (depth < v.nearz) return false;
    sx = kWidth / 2 + v.fpx * d.dot(v.r) / depth;
    sy = kHeight / 2 - v.fpx * d.dot(v.u) / depth;
    return true;
}

enum Drag { kNone, kRotate, kPan };

// 浏览器: 持有点云/轨迹/相机与光标状态, 负责渲染与交互
class Viewer {
public:
    Viewer(ScanPlayer* player, std::vector<Vertex> pts, const std::vector<Pose>& poses,
           const std::vector<livo::io::ImageItem>* imgs)
        : player_(player), pts_(std::move(pts)), poses_(poses), imgs_(imgs), speed_(player ? 1.0 : 4.0),
          tcur_(poses.front().t), frame_(kHeight, kWidth, CV_8UC3), zbuf_(size_t(kWidth) * kHeight) {
        for (const Pose& ps : poses_) times_.push_back(ps.t);
    }

    // 事件循环: 仅在视角或光标变化时重绘; 返回进程退出码
    int run() {
        reset_camera();
        cv::namedWindow(kWin, cv::WINDOW_AUTOSIZE);
#ifdef _WIN32
        // 解除窗口的输入法关联: 中文输入法会截获字母键(waitKey收到的不是ASCII), 且把Shift当中英切换键
        ImmAssociateContext(FindWindowA("Main HighGUI class", kWin), nullptr);   // OpenCV非GL窗口的类名
#endif
        cv::moveWindow(kWin, 0, 0);   // 默认位置可能超出屏幕底部
        cv::setMouseCallback(kWin, on_mouse, this);
        cv::createTrackbar("cursor", kWin, nullptr, int(poses_.size()) - 1, on_track, this);   // 光标值只经回调写入idx_
        bool playing = false;
        auto t_prev = std::chrono::steady_clock::now();
        for (;;) {
            const int raw = cv::waitKey(15);
            const int key = raw >= 0 ? std::tolower(raw) : raw;
            const auto t_now = std::chrono::steady_clock::now();
            if (playing) {          // 播放: 按墙钟×倍速推进光标, 到末尾自动停
                set_time(tcur_ + speed_ * std::chrono::duration<double>(t_now - t_prev).count());
                playing = tcur_ < times_.back();
            }
            t_prev = t_now;
            if (key == 'q' || key == 27 || cv::getWindowProperty(kWin, cv::WND_PROP_VISIBLE) < 1.0) break;   // 键盘退出或点了窗口×
            else if (key == ' ') playing = !playing;
            else if (key == 'c' || key == 'z') step_image(key == 'c');   // 下一张/上一张图像
            else if (key == 'a' || key == 'd') step_frame(key == 'd');
            else if (key == '=' || key == '+') { speed_ = std::min(speed_ * 2.0, 64.0); dirty_ = true; }
            else if (key == '-') { speed_ = std::max(speed_ * 0.5, 0.125); dirty_ = true; }
            else if (key == 'r') { reset_camera(); dirty_ = true; }
            if (player_ && !player_->advance(tcur_)) dirty_ = true;   // 雷达流还没解码到光标处 → 下一轮继续
            if (dirty_) {
                render();
                dirty_ = false;
            }
        }
        cv::destroyAllWindows();
        return 0;
    }

private:
    // 复位视角: 目标点 = 包围盒中心(采集回放只有轨迹时按轨迹), 距离按包围半径适配视场
    void reset_camera() {
        cv::Vec3d lo(1e30, 1e30, 1e30), hi(-1e30, -1e30, -1e30);
        const auto grow = [&](const cv::Vec3d& p) {
            for (int c = 0; c < 3; ++c) {
                lo[c] = std::min(lo[c], p[c]);
                hi[c] = std::max(hi[c], p[c]);
            }
        };
        if (!pts_.empty()) {
            const size_t step = std::max<size_t>(1, pts_.size() / 200000);   // 抽样估包围盒即可
            for (size_t i = 0; i < pts_.size(); i += step) grow(cv::Vec3d(pts_[i].x, pts_[i].y, pts_[i].z));
        } else {
            for (const Pose& ps : poses_) grow(ps.p);
        }
        cam_.center = (lo + hi) * 0.5;
        cam_.dist = std::max(1.0, 0.5 * cv::norm(hi - lo)) / std::tan(kFovDeg * CV_PI / 360.0) * 1.15;
        cam_.yaw = 0.0;
        cam_.pitch = 0.9;
    }

    // 由相机状态生成投影参数(世界z轴朝上; pitch>0 = 从上方俯视)
    View make_view() const {
        const double cp = std::cos(cam_.pitch), sp = std::sin(cam_.pitch);
        const double cy = std::cos(cam_.yaw), sy = std::sin(cam_.yaw);
        View v;
        v.f = cv::Vec3d(cp * cy, cp * sy, -sp);
        v.r = cv::Vec3d(sy, -cy, 0);
        v.u = v.r.cross(v.f);
        v.eye = cam_.center - v.f * cam_.dist;
        v.fpx = 0.5 * kHeight / std::tan(kFovDeg * CV_PI / 360.0);
        v.nearz = 0.02 * cam_.dist;
        return v;
    }

    // 光标 = 时刻; idx_ = 时刻<=tcur_的最后一行轨迹(供滑条与位姿显示)
    void set_time(double t) {
        t = std::clamp(t, times_.front(), times_.back());
        if (t == tcur_) return;
        tcur_ = t;
        idx_ = int(std::upper_bound(times_.begin(), times_.end(), t) - times_.begin()) - 1;
        cv::setTrackbarPos("cursor", kWin, idx_);   // 同步滑条(由此触发的回调见on_track: 位置未变则不回写光标时刻)
        dirty_ = true;
    }

    // 单步一帧雷达(采集回放): 跳到光标之后/之前最近的一个帧结束时刻; 结果模式没有帧的概念, 步进0.1秒
    void step_frame(bool forward) {
        if (!player_) {
            set_time(tcur_ + (forward ? 0.1 : -0.1));
            return;
        }
        if (forward) {
            const double t = player_->next_end(tcur_);
            if (t >= 0.0) set_time(t);
        } else {
            set_time(std::max(player_->prev_end(tcur_), times_.front()));   // 第一帧之前回到起点(尚无点云)
        }
    }

    // 单步一张图像: 跳到光标时刻之后(或之前)最近的一张
    void step_image(bool forward) {
        const double t = tcur_ + (forward ? 1e-6 : -1e-6);
        const auto it = forward ? std::upper_bound(imgs_->begin(), imgs_->end(), t, [](double tt, const livo::io::ImageItem& a) { return tt < a.t; })
                                : std::lower_bound(imgs_->begin(), imgs_->end(), t, [](const livo::io::ImageItem& a, double tt) { return a.t < tt; });
        if (forward ? it != imgs_->end() : it != imgs_->begin()) set_time((forward ? it : it - 1)->t);
    }

    void rotate(int dx, int dy) {
        cam_.yaw += dx * 0.006;
        cam_.pitch = std::clamp(cam_.pitch + dy * 0.006, 0.02, 1.55);
    }

    void pan(int dx, int dy) {
        const View v = make_view();
        const double k = 2.0 * std::tan(kFovDeg * CV_PI / 360.0) * cam_.dist / kHeight;   // 目标深度处每像素的世界长度
        cam_.center += (-dx * v.r + dy * v.u) * k;
    }

    // 渲染一帧: 点云(逐点深度测试) → 轨迹与光标 → 状态文字
    void render() {
        frame_.setTo(cv::Scalar(24, 24, 24));
        std::fill(zbuf_.begin(), zbuf_.end(), std::numeric_limits<float>::max());
        const View v = make_view();
        cv::Vec3b* pix = frame_.ptr<cv::Vec3b>();
        const auto raster = [&](const Vertex* p, size_t n, size_t stride, const cv::Vec3b* color) {
            for (size_t i = 0; i < n; i += stride) {
                const Vertex& q = p[i];
                double sx, sy, depth;
                if (!project(v, cv::Vec3d(q.x, q.y, q.z), sx, sy, depth)) continue;
                if (sx < 0 || sy < 0 || sx >= kWidth || sy >= kHeight) continue;
                const int k = int(sy) * kWidth + int(sx);
                if (depth < zbuf_[k]) {
                    zbuf_[k] = float(depth);
                    pix[k] = color ? *color : cv::Vec3b(q.b, q.g, q.r);
                }
            }
        };
        size_t n = 0, stride = 1;
        if (player_) {   // 采集回放: 只画"已采集"的前缀, 当前帧整帧高亮
            const size_t done = player_->done(tcur_);
            n = done > 0 ? player_->last(done - 1) : 0;
            stride = std::max<size_t>(1, n / kDrawBudget);
            raster(player_->pts().data(), n, stride, nullptr);
            if (done > 0) {
                raster(player_->pts().data() + player_->begin(done - 1), player_->last(done - 1) - player_->begin(done - 1), 1, &kCurColor);
            }
        } else {
            n = pts_.size();
            stride = std::max<size_t>(1, n / kDrawBudget);
            raster(pts_.data(), n, stride, nullptr);
        }
        draw_path(v);
        draw_hud(n, stride);
        draw_camera();
        cv::imshow(kWin, frame_);
    }

    // 轨迹(每4点取样, 相机后方的点处断开折线)与当前位姿标记; 作为叠加层不参与深度测试
    void draw_path(const View& v) {
        const auto poly = [&](size_t i1, const cv::Scalar& c) {
            std::vector<cv::Point> seg;
            const auto flush = [&] {
                if (seg.size() > 1) cv::polylines(frame_, seg, false, c, 1, cv::LINE_AA);
                seg.clear();
            };
            for (size_t i = 0; i < i1; i += 4) {
                double sx, sy, depth;
                if (project(v, poses_[i].p, sx, sy, depth)) seg.emplace_back(int(sx), int(sy));
                else flush();
            }
            flush();
        };
        if (player_) poly(poses_.size(), cv::Scalar(90, 90, 90));   // 采集回放: 全程淡色, 已走过的高亮
        poly(player_ ? size_t(idx_) + 1 : poses_.size(), cv::Scalar(0, 220, 255));
        const Pose& ps = poses_[idx_];
        double sx, sy, depth;
        if (!project(v, ps.p, sx, sy, depth)) return;
        const cv::Point c{int(sx), int(sy)};
        cv::circle(frame_, c, 6, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
        cv::circle(frame_, c, 7, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
        if (!player_) return;
        const double len = cam_.dist * 0.04;   // 机体轴向(红x 绿y 蓝z), 屏幕上长度固定
        const double axes[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        for (int a = 0; a < 3; ++a) {
            double ex, ey, ed;
            if (project(v, ps.p + qrot(ps.q, cv::Vec3d(axes[a][0], axes[a][1], axes[a][2])) * len, ex, ey, ed)) {
                cv::line(frame_, c, cv::Point(int(ex), int(ey)), cv::Scalar(axes[a][2] * 255, axes[a][1] * 255, axes[a][0] * 255), 2, cv::LINE_AA);
            }
        }
    }

    // 状态文字(OpenCV字体仅支持ASCII, 故用英文)
    void draw_hud(size_t n, size_t stride) {
        const Pose& ps = poses_[idx_];
        char buf[4][190];
        if (player_) {
            const size_t done = player_->done(tcur_);
            if (player_->eof()) {
                std::snprintf(buf[0], sizeof(buf[0]), "ACQUISITION REPLAY   lidar frame %zu / %zu   scanned %zu pts (stride %zu)   color = height, magenta = current frame",
                              done, player_->done(1e30), n, stride);
            } else {
                std::snprintf(buf[0], sizeof(buf[0]), "ACQUISITION REPLAY   lidar frame %zu   scanned %zu pts (stride %zu)   color = height, magenta = current frame", done, n, stride);
            }
            std::snprintf(buf[1], sizeof(buf[1]), "t = %.3f s   (+%.3f s)   speed x%.3g", ps.t, ps.t - poses_.front().t, speed_);
            std::snprintf(buf[3], sizeof(buf[3]), "L-drag rotate | R-drag/Shift pan | wheel zoom | space play | A/D lidar frame | Z/C image | =/- speed | R reset | Q quit");
        } else {
            std::snprintf(buf[0], sizeof(buf[0]), "RESULT   points %zu (stride %zu)   poses %zu", n, stride, poses_.size());
            std::snprintf(buf[1], sizeof(buf[1]), "t = %.3f s   (+%.3f s)   cursor %d / %d   speed x%.3g", ps.t, ps.t - poses_.front().t, idx_, int(poses_.size()) - 1, speed_);
            std::snprintf(buf[3], sizeof(buf[3]), "L-drag rotate | R-drag/Shift pan | wheel zoom | space play | A/D step 0.1s | =/- speed | R reset | Q quit");
        }
        std::snprintf(buf[2], sizeof(buf[2]), "pos = (%.3f, %.3f, %.3f) m   |v| = %.3f m/s", ps.p[0], ps.p[1], ps.p[2], cv::norm(ps.v));
        for (int i = 0; i < 4; ++i) {
            cv::putText(frame_, buf[i], cv::Point(16, 28 + 22 * i), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(235, 235, 235), 1, cv::LINE_AA);
        }
    }

    // 图像联动(画中画): 取光标时刻最接近的一张贴在右下角; 换图且距上次解码>=33ms才重解码(限制播放时的解码帧率)
    void draw_camera() {
        if (imgs_->empty()) return;
        const double t = tcur_;
        const auto next = std::lower_bound(imgs_->begin(), imgs_->end(), t,
                                           [](const livo::io::ImageItem& a, double tt) { return a.t < tt; });
        size_t k = next == imgs_->end() ? imgs_->size() - 1 : size_t(next - imgs_->begin());
        if (k > 0 && t - (*imgs_)[k - 1].t < (*imgs_)[k].t - t) --k;
        const auto now = std::chrono::steady_clock::now();
        if (k != img_idx_ && now - last_decode_ >= std::chrono::milliseconds(33)) {
            const cv::Mat img = imread_unicode((*imgs_)[k].path);
            if (!img.empty()) {
                cv::resize(img, cam_img_, cv::Size(int(img.cols) * kCamHeight / img.rows, kCamHeight), 0, 0, cv::INTER_AREA);
            }
            img_idx_ = k;
            last_decode_ = now;
        }
        if (cam_img_.empty()) return;
        const cv::Rect box(kWidth - cam_img_.cols - 12, kHeight - cam_img_.rows - 12, cam_img_.cols, cam_img_.rows);
        cam_img_.copyTo(frame_(box));
        cv::rectangle(frame_, box, cv::Scalar(235, 235, 235), 2);
    }

    static void on_mouse(int event, int x, int y, int flags, void* userdata) {
        Viewer& self = *static_cast<Viewer*>(userdata);
        switch (event) {
        case cv::EVENT_LBUTTONDOWN:
            self.drag_ = (flags & cv::EVENT_FLAG_SHIFTKEY) ? kPan : kRotate;
            self.last_ = cv::Point(x, y);
            break;
        case cv::EVENT_RBUTTONDOWN:
            self.drag_ = kPan;
            self.last_ = cv::Point(x, y);
            break;
        case cv::EVENT_MOUSEMOVE:
            if (self.drag_ == kNone) break;
            if (self.drag_ == kRotate) self.rotate(x - self.last_.x, y - self.last_.y);
            else self.pan(x - self.last_.x, y - self.last_.y);
            self.last_ = cv::Point(x, y);
            self.dirty_ = true;
            break;
        case cv::EVENT_LBUTTONUP:
        case cv::EVENT_RBUTTONUP:
            self.drag_ = kNone;
            break;
        case cv::EVENT_MOUSEWHEEL:
            self.cam_.dist *= cv::getMouseWheelDelta(flags) > 0 ? 0.85 : 1.0 / 0.85;
            self.dirty_ = true;
            break;
        default:
            break;
        }
    }

    static void on_track(int pos, void* userdata) {
        Viewer& self = *static_cast<Viewer*>(userdata);
        // set_time同步滑条时OpenCV也会触发本回调: 位置没变就不是用户拖动, 不能用它改写光标时刻
        // (行时刻比帧结束时刻早, 否则单步会卡在同一帧)
        if (pos == self.idx_) return;
        self.idx_ = pos;
        self.tcur_ = self.times_[pos];
        self.dirty_ = true;
    }

    struct { cv::Vec3d center{0, 0, 0}; double dist = 10.0, yaw = 0.0, pitch = 0.9; } cam_;
    ScanPlayer* player_ = nullptr;          // 非空 = 采集回放模式(不载入pcd)
    std::vector<Vertex> pts_;               // 结果模式的pcd点云
    const std::vector<Pose>& poses_;
    std::vector<double> times_;             // 轨迹各行时刻
    const std::vector<livo::io::ImageItem>* imgs_;
    double speed_ = 1.0;                    // 播放倍速(1 = 采集原速)
    double tcur_ = 0.0;                     // 光标时刻
    cv::Mat frame_;
    std::vector<float> zbuf_;
    int idx_ = 0;
    Drag drag_ = kNone;
    cv::Point last_;
    bool dirty_ = true;
    size_t img_idx_ = size_t(-1);
    cv::Mat cam_img_;   // 画中画用的当前相机图像(已缩放)
    std::chrono::steady_clock::time_point last_decode_{};
};

int run(int argc, char** argv) {
    const auto usage = [&](const char* exe) {
        std::printf("用法: %s --traj <Output/Log/result/<seq>.txt> [--ds <数据集根目录>] [--img <图像目录>]\n"
                    "  --ds: 采集回放(原始雷达流按帧累积, 默认原速), 图像目录自动发现; 不加则为结果模式(载入 pcd/ 整图)\n"
                    "  --img: 手动指定图像目录(两种模式都可加)\n", exe);
    };
    std::string traj, ds, img_dir;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--traj") && i + 1 < argc) traj = argv[++i];
        else if (!std::strcmp(argv[i], "--ds") && i + 1 < argc) ds = argv[++i];
        else if (!std::strcmp(argv[i], "--img") && i + 1 < argc) img_dir = argv[++i];
        else { usage(argv[0]); return 1; }
    }
    if (traj.empty()) { usage(argv[0]); return 1; }
    const fs::path traj_path = livo::io::path_from_str(traj);
    const std::vector<Pose> poses = load_traj(traj_path);
    if (poses.empty()) {
        std::printf("[viewer] 轨迹为空或无法打开: %s\n", traj.c_str());
        return 1;
    }

    // --ds → 采集回放; 不可用(目录不合规/无原始雷达/解码库缺失)时退回结果模式
    ScanPlayer player;
    ScanPlayer* replay = nullptr;
    if (!ds.empty()) {
        livo::io::DatasetPaths dp;
        std::string why;
        if (!livo::io::discover_dataset_ex(ds, dp)) {
            why = "数据集目录不合规(需 Lidar/ + Pos/)";
        } else if (player.open(traj_path, dp, poses, why)) {
            replay = &player;
            if (img_dir.empty()) img_dir = dp.img_dir;
        }
        if (!replay) std::printf("[viewer] 采集回放不可用(%s), 改为结果模式\n", why.c_str());
    }
    fs::path pcd_dir = traj_path.parent_path().parent_path() / "pcd";   // Output/Log/result/x.txt → Output/Log/pcd
    if (!fs::is_directory(pcd_dir)) pcd_dir = traj_path.parent_path() / "pcd";
    std::vector<Vertex> pts = replay ? std::vector<Vertex>() : load_cloud(pcd_dir);
    const std::vector<livo::io::ImageItem> imgs = livo::io::list_images_unicode(img_dir);
    std::printf("[viewer] 轨迹 %zu 行 | %s | 图像 %zu 张\n", poses.size(),
                replay ? "采集回放模式" : ("点云 " + std::to_string(pts.size()) + " 点 (目录 " + livo::io::path_to_utf8(pcd_dir) + ")").c_str(),
                imgs.size());
    Viewer viewer(replay, std::move(pts), poses, &imgs);
    return viewer.run();
}

} // namespace

int main(int argc, char** argv) {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // 输出重定向到文件时也立即可见(异常退出前不丢日志)
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        std::printf("[viewer] 异常退出: %s\n", e.what());
        return 1;
    }
}
