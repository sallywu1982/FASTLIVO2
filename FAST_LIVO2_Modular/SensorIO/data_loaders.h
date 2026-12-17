// [winport阶段2] 数据加载器三件套 —— C++移植自Python规格书(已验证逻辑):
//   雷达  ← 公司导出txt        [2026-09-24替换.lid] 周内秒行流, TxtLidReader 重建
//                              等价分帧(对拍见 统计\实验_txt雷达); LidReader(.lid)
//                              保留备用, 用法见其注释
//   IMU   ← imutxt_parser.py   10列txt(前2行表头), SysWeek/SysSecond→epoch[2026-09-22b改用系统列], raw轴
//                              (公司原始时间=真轴, 2026-09-21翻案定案), 加计 m/s²
//   图像  ← image_player.py    子目录(0000..)+GPS文件名(周-周内秒-ms-序号-M.JPG),
//                              文件名排序=时间序, 懒加载(读完即喂不缓存)
// 全部使用 C++17 std::filesystem, MSVC/GCC 双端可用。
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace livo {
namespace io {

constexpr double GPS_UNIX = 315964800.0 - 18.0;   // GPS纪元 - 闰秒(与dat_parser一致)
constexpr int LID_PKT = 1380, LID_PKTS_PER_FRAME = 200, LID_HDR = 36;

// ─────────────────────────── .lid 雷达 ───────────────────────────
struct LidarFrame {
    uint64_t ts_ns = 0;                 // 帧首包硬件时间戳(epoch ns)
    std::vector<float> x, y, z, t;      // 米 / 相对帧首秒(去畸变用)
    std::vector<uint8_t> refl;
    std::vector<uint8_t> line;          // [改动#13] 线号(8列/10列txt第8字段, 与refl同下标; 空=来源无线号)
    size_t size() const { return x.size(); }
};

class LidReader {
public:
    // dirs_or_files: .lid 文件列表(已按名排序)或包含它们的目录
    bool open(const std::string& dir_or_file) {
        files_.clear();
        fs::path p(dir_or_file);
        if (is_dir(p)) {
            for (auto& e : fs::directory_iterator(p))
                if (e.path().extension() == ".lid") files_.push_back(e.path().string());
            std::sort(files_.begin(), files_.end());
        } else files_.push_back(dir_or_file);
        idx_ = 0;
        return !files_.empty();
    }
    const std::vector<std::string>& files() const { return files_; }

    // 逐帧读取(跨文件连播), 末尾返回false
    bool next(LidarFrame& f) {
        while (true) {
            if (!f_ && !open_next()) return false;
            if (read_frame(f)) return true;
            // 当前文件耗尽 → 关闭换下一个
            std::fclose(f_); f_ = nullptr;
            if (!open_next()) return false;
        }
    }
    ~LidReader() { if (f_) std::fclose(f_); }

private:
    std::vector<std::string> files_;
    size_t idx_ = 0;
    std::FILE* f_ = nullptr;
    std::vector<uint8_t> pkt_ = std::vector<uint8_t>(LID_PKT * LID_PKTS_PER_FRAME);

    bool is_dir(const fs::path& p) { return fs::exists(p) && fs::is_directory(p); }
    bool open_next() {
        while (idx_ < files_.size()) {
            f_ = std::fopen(files_[idx_++].c_str(), "rb");
            if (f_ && find_start()) return true;
            if (f_) { std::fclose(f_); f_ = nullptr; }
        }
        return false;
    }
    bool find_start() {   // 包起点: u16(off+1)==1380, 在1000..1200间(与Python一致)
        uint8_t head[1220];
        if (std::fread(head, 1, sizeof(head), f_) != sizeof(head)) return false;
        for (int off = 1000; off <= 1200 - 6; ++off) {
            uint16_t v; std::memcpy(&v, head + off + 1, 2);
            if (v == LID_PKT) {
                std::fseek(f_, off, SEEK_SET);
                return true;
            }
        }
        return false;
    }
    template <typename T> static T rd(const uint8_t* p) { T v; std::memcpy(&v, p, sizeof(T)); return v; }
    bool read_frame(LidarFrame& f) {
        uint8_t* buf = pkt_.data();
        if (std::fread(buf, 1, pkt_.size(), f_) != pkt_.size()) return false;
        f = LidarFrame{};
        f.ts_ns = rd<uint64_t>(buf + 28);          // 帧首包 ts
        const double t0 = double(f.ts_ns);
        for (int k = 0; k < LID_PKTS_PER_FRAME; ++k) {
            const uint8_t* o = buf + k * LID_PKT;
            const uint16_t ti  = rd<uint16_t>(o + 3);
            const uint16_t dot = rd<uint16_t>(o + 5);
            const uint64_t ts  = rd<uint64_t>(o + 28);
            if (dot == 0) continue;
            const double dt = dot > 1 ? ti * 1e-7 / (dot - 1) : 0.0;   // [修正2026-09-22] ti=首末点跨度(dot-1个间隔), 旧式/dot每点慢52ns; 公司txt 771点对拍最大偏差0.1ns     // time_interval(0.1µs)均摊每点
            const double pkt_off = (double(ts) - t0) / 1e9;   // 包偏移(秒)
            const uint8_t* pts = o + LID_HDR;
            for (uint16_t i = 0; i < dot; ++i) {
                const uint8_t* q = pts + i * 14;
                const int32_t xm = rd<int32_t>(q), ym = rd<int32_t>(q + 4), zm = rd<int32_t>(q + 8);
                if (xm == 0 && ym == 0 && zm == 0) continue;   // 零点过滤(与Python一致)
                f.x.push_back(xm / 1000.0f);
                f.y.push_back(ym / 1000.0f);
                f.z.push_back(zm / 1000.0f);
                f.refl.push_back(q[12]);
                f.t.push_back(float(pkt_off + i * dt));        // 包偏移+包内偏移
            }
        }
        return f.size() > 0;   // 空帧跳过(与Python continue 语义一致)
    }
};

// ─────────────────────────── 雷达 txt (公司导出行流) ───────────────────────────
// [2026-09-24 同步自 统计\实验_txt雷达(已全量对拍验证)] 行 = 一个 5µs 槽位:
//   "周 周内秒 x y z refl tag line"(后两列恒1不读); 周内秒 8 位小数(100ns 打印
//   栅格, 打印截断偏低 0~100ns); x/y/z 3 位小数 = 毫米(与 .lid 的 i32 毫米同精度);
//   零值行(xyz全0) = 无回波槽, 不进点集(与 .lid 解析及 FAST-LIVO2 盲区滤波一致)。
// .lid 的"帧"只是每 200 包(19200 槽)的打包计数, txt 无任何包界标记, 且导出工具
// 按槽 tag 过滤掉 ~2% 行 → 用"栅格相位跟踪 + 绝对格点"重建等价分帧:
//   est(行) = 行ns - comp(comp 全文件累积时基补偿):
//     5µs 倍数间隙(±200ns) = 丢行 → 不补(时间即槽数);
//     非倍数缝隙 = 包间时基拉伸(实测~17µs 缓漂; 混合缝按邻域 EMA 解出丢行数);
//     >2ms = 数据空洞(.lid 包仍连续) → est 按 1 槽穿过;
//   帧界 = 文件首行 est + n×96ms 绝对格点(不随实际行重锚, 丢头行只影响当帧);
//   文件尾残帧 <90ms 丢弃(对齐 .lid "不满200包丢尾帧"); 帧不跨文件。
// 对拍结论(1903帧/3300万点): 帧数与 .lid 完全一致, 每点绝对时间/坐标/反射率
// 0 不符; txt 比 .lid 少 ~2% 点(tag 过滤) → 轨迹不与 .lid 版逐位一致属预期;
// 帧戳有 µs~0.68ms 摆动(.lid 包计数信息已被导出销毁, 原理性极限, 对SLAM无影响)。
constexpr int64_t TXT_GPS_NS = 315964782000000000LL;  // GPS周内秒→epoch ns(含-18闰秒)
constexpr int64_t TXT_SLOT_NS = 5000;                  // 槽间隔 5µs
constexpr int64_t TXT_GRID_TOL = 200;                  // 5µs倍数判定容差(实测拉伸余数≥2200ns)
constexpr int64_t TXT_HOLE_TH = 2000000;               // 数据空洞阈值 2ms
constexpr int64_t TXT_JIT0 = 17000;                    // 拉伸量初值(~17µs, 随数据自校)
constexpr int64_t TXT_FRAME_NS = 96000000;             // 帧周期 96ms = 19200 槽
constexpr int64_t TXT_SPLIT_SLACK = 2500;              // 帧界slack(头槽est=格点, 尾槽est=格点-5µs, 居中)
constexpr int64_t TXT_TAIL_MIN = 90000000;             // 文件尾帧最短跨度 90ms

inline void txt_sp(const char*& p) { while (' ' == *p || '\t' == *p || '\r' == *p) ++p; }

inline bool txt_uint(const char*& p, int64_t& v) {
    if (*p < '0' || *p > '9') return false;
    int64_t x = 0;
    while (*p >= '0' && *p <= '9') { x = x * 10 + (*p - '0'); ++p; }
    v = x;
    return true;
}

// 定点数"±整数.小数" → 毫米整值(实测数据恒3位小数, 通用解析防格式微变)
inline bool txt_mm(const char*& p, int32_t& mm) {
    bool neg = false;
    if ('-' == *p) { neg = true; ++p; }
    else if ('+' == *p) ++p;
    int64_t ip = 0;
    if (!txt_uint(p, ip)) return false;
    int64_t fr = 0;
    int nd = 0;
    if ('.' == *p) {
        ++p;
        int64_t d = 0;
        while (*p >= '0' && *p <= '9' && nd < 9) { d = d * 10 + (*p - '0'); ++nd; ++p; }
        while (*p >= '0' && *p <= '9') ++p;   // 超9位忽略(不会出现)
        fr = d;
    }
    int64_t mag = ip;
    for (int k = 0; k < nd; ++k) mag *= 10;
    mag += fr;
    const int sc = 3 - nd;
    for (int k = 0; k < sc; ++k) mag *= 10;
    for (int k = 0; k < -sc; ++k) mag /= 10;
    mm = int32_t(neg ? -mag : mag);
    return true;
}

// 一行 → 行时间ns + 毫米坐标 + 反射率(手工整数解析, 避免双精度有效位损失)
inline bool txt_row(const char* line, int64_t& ns, int32_t& xm, int32_t& ym, int32_t& zm, uint8_t& refl) {
    const char* p = line;
    txt_sp(p);
    int64_t w = 0, s = 0, f = 0;
    if (!txt_uint(p, w)) return false;
    txt_sp(p);
    if (!txt_uint(p, s)) return false;
    int nd = 0;
    if ('.' == *p) {
        ++p;
        int64_t d = 0;
        while (*p >= '0' && *p <= '9' && nd < 9) { d = d * 10 + (*p - '0'); ++nd; ++p; }
        while (*p >= '0' && *p <= '9') ++p;
        f = d;
    }
    if (w < 1000 || w > 4000 || s < 0 || s >= 604800) return false;   // 防误吞日志等非数据文件
    for (int k = nd; k < 9; ++k) f *= 10;                             // 小数补齐到纳秒
    txt_sp(p);
    if (!txt_mm(p, xm)) return false;
    txt_sp(p);
    if (!txt_mm(p, ym)) return false;
    txt_sp(p);
    if (!txt_mm(p, zm)) return false;
    txt_sp(p);
    int64_t r = 0;
    if (!txt_uint(p, r) || r > 255) return false;
    refl = uint8_t(r);
    ns = TXT_GPS_NS + w * 604800000000000LL + s * 1000000000LL + f;
    return true;
}

class TxtLidReader {
public:
    // dir_or_file: 雷达 txt 文件(已按名排序)或包含它们的目录(Lidar\)
    bool open(const std::string& dir_or_file) {
        files_.clear();
        fs::path p(dir_or_file);
        if (fs::exists(p) && fs::is_directory(p)) {
            for (auto& e : fs::directory_iterator(p))
                if (e.path().extension() == ".txt") files_.push_back(e.path().string());
            std::sort(files_.begin(), files_.end());
        } else if (fs::exists(p)) {
            files_.push_back(dir_or_file);
        }
        idx_ = 0;
        return !files_.empty();
    }
    const std::vector<std::string>& files() const { return files_; }

    // [133G适配 2026-10-19] 数据格式: 0=203G(8列5µs量化, 默认, 行为逐字节不变)
    //   1=133G原始雷达系(10列10ns未量化, 双bank交错乱序, 第9列=内扫方位角)
    //   2=公司I系RawLidar原始8列(x y z refl 周内秒 线号 方位角 周, 10ns, [改动#16])
    void set_format(int f) { fmt_ = f; }

    // [改动#15 2026-10-22] 帧周期可配(原TXT_FRAME_NS=96ms硬编码): EKF吃雷达帧节奏,
    //   yaml preprocess/lidar_frame_ms; 合法域[20,2000]ms越界钳回96;
    //   关帧/尾帧最短跨度同步收紧为min(TXT_TAIL_MIN,帧周期), 防小帧周期时误丢合法短帧
    void set_frame_ms(int ms) {
        if (ms < 20 || ms > 2000) {
            std::printf("[TxtLid] ★lidar_frame_ms=%d 越界[20,2000], 钳回96\n", ms);
            ms = 96;
        }
        frame_ns_ = int64_t(ms) * 1000000LL;
        tail_min_ns_ = frame_ns_ < TXT_TAIL_MIN ? frame_ns_ : TXT_TAIL_MIN;
    }

    // 逐帧读取(跨文件连播), 末尾返回false; 帧不跨文件
    bool next(LidarFrame& f) {
        while (true) {
            if (!f_ && !open_next()) return false;
            if (step(f)) return true;
            std::fclose(f_); f_ = nullptr;   // 当前文件耗尽 → 换下一个
        }
    }
    ~TxtLidReader() { if (f_) std::fclose(f_); }

    // 诊断计数(对拍/排查用)
    uint64_t rows() const { return n_row_; }
    uint64_t rows_zero() const { return n_zero_; }
    uint64_t lines_bad() const { return n_bad_; }
    uint64_t frames() const { return n_frm_; }
    uint64_t tail_dropped() const { return n_tail_; }

private:
    std::vector<std::string> files_;
    size_t idx_ = 0;
    std::FILE* f_ = nullptr;
    char line_[512];
    bool open_ = false;              // 帧累积中
    uint64_t start_ = 0;             // 帧首行 ns
    int64_t bnd_ = 0;                // 下一帧界绝对格点(est 域)
    int64_t comp_ = 0;               // 时基补偿(全文件累积)
    int64_t jit_ = TXT_JIT0;         // 最近一次拉伸量
    int64_t prev_ = 0;               // 上一行 ns
    std::vector<float> x_, y_, z_, t_;
    std::vector<uint8_t> refl_;
    std::vector<uint8_t> lnbuf_;         // [改动#13] 线号累积(与refl_同下标)
    uint64_t n_row_ = 0, n_zero_ = 0, n_bad_ = 0, n_frm_ = 0, n_tail_ = 0;

    // ── [133G适配] fmt_==1 原始流状态 ──
    // 数据画像(leida_jing/nei1 全量实测): 每文件~40M行/63s, 32行一块(50.3µs),
    // 块内前16行(ch0-15)时间升, 第17行(ch16)回跳43.3µs再升——双bank交错,
    // 乱序跨度≤32行; 第9列=内扫方位角(°), 10Hz全周扫掠(与外部电机无关),
    // 降幅>50°=过零回卷(实测全部落在零值行上), 逐圈周期100ms±抖动。
    int fmt_ = 0;                       // 见 set_format
    int64_t frame_ns_ = TXT_FRAME_NS;   // [改动#15] 帧周期(默认96ms, set_frame_ms配置)
    int64_t tail_min_ns_ = TXT_TAIL_MIN; // [改动#15] 关帧/尾帧最短跨度(随帧周期收紧)
    struct RawRow { int64_t ns; int32_t x, y, z; uint8_t r, ln; double az; };
    RawRow rbuf_[64];                   // 排序窗口(乱序跨度32行, 64=2块富余)
    int rn_ = 0;                        // 窗内在册行数
    double prev_az_ = 0;                // 上一已定界行方位角(°)
    int64_t last_ns_ = 0;               // 帧内最后一行ns(尾帧跨度判据)
    uint64_t n_wrap_ = 0;               // 本文件方位角回卷数(诊断+末检)
    uint64_t n_tclose_ = 0;             // [改动#12] 本文件时间上限关帧数(诊断)
    int64_t raw_first_ns_ = 0;          // 本文件首行ns(末检期望圈数用)
    bool raw_first_ = false;


    bool open_next() {
        while (idx_ < files_.size()) {
            std::FILE* g = std::fopen(files_[idx_].c_str(), "r");
            idx_++;
            if (!g) continue;
            char probe[512];
            bool ok = false;         // 首行体检: 解析不出合法数据行则弃用(如 shuttle_log.txt)
            int ncols = 0;           // [133G适配] 首个合法行列数(格式防呆)
            while (std::fgets(probe, sizeof probe, g)) {
                int64_t ns = 0; int32_t a = 0, b = 0, c = 0; uint8_t r = 0;
                if ((fmt_ == 2 ? txt_row_i : txt_row)(probe, ns, a, b, c, r)) { ok = true; ncols = txt_cols(probe); break; }   // [改动#16] 探针按格式选解析器
            }
            std::fclose(g);
            if (!ok) continue;
            // [133G适配] 列数防呆(203G=8列, 133G原始=10列): 只告警不切换, 防拿错配置白跑
            if (fmt_ == 0 && ncols >= 10)
                std::printf("[TxtLid] ★告警: %s 疑似133G原始格式(%d列)但 lidar_txt_format=0(203G), "
                            "若确为133G数据请在yaml的preprocess段设 lidar_txt_format: 1\n",
                            files_[idx_ - 1].c_str(), ncols);
            if (fmt_ == 1 && ncols < 10)
                std::printf("[TxtLid] ★告警: %s 疑似203G格式(%d列)但 lidar_txt_format=1(133G), 请核对参数\n",
                            files_[idx_ - 1].c_str(), ncols);
            if (fmt_ == 2 && ncols != 8)                                                      // [改动#16]
                std::printf("[TxtLid] ★告警: %s 疑似非公司I系RawLidar 8列格式(%d列), 请核对 lidar_txt_format=2\n",
                            files_[idx_ - 1].c_str(), ncols);
            f_ = std::fopen(files_[idx_ - 1].c_str(), "r");
            if (!f_) continue;
            open_ = false;
            comp_ = 0;               // comp 必须按文件重置, 跨文件残留会平移后续文件全部帧界
            jit_ = TXT_JIT0;
            prev_ = 0;
            rn_ = 0;                 // [133G适配] 原始流状态同按文件复位
            n_wrap_ = 0;
            n_tclose_ = 0;           // [改动#12] 同按文件复位
            raw_first_ = false;
            x_.clear(); y_.clear(); z_.clear(); t_.clear(); refl_.clear(); lnbuf_.clear();
            return true;
        }
        return false;
    }

    // 分帧状态机: 喂一行, 关帧时把累积搬到 f 并返回 true
    bool feed(LidarFrame& f, int64_t ns, int32_t xm, int32_t ym, int32_t zm, uint8_t r, uint8_t ln) {
        bool closed = false;
        if (!open_) {
            open_ = true;
            start_ = uint64_t(ns);
            bnd_ = ns + frame_ns_;
        } else {
            const int64_t gap = ns - prev_;
            if (gap > TXT_HOLE_TH) {
                comp_ += gap - TXT_SLOT_NS;   // 空洞: est 按 1 槽穿过
            } else {
                const int64_t res = gap - TXT_SLOT_NS * ((gap + TXT_SLOT_NS / 2) / TXT_SLOT_NS);
                if (res > TXT_GRID_TOL || res < -TXT_GRID_TOL) {
                    // 拉伸缝: 用邻域 EMA 解出混合缝里的丢行数 d, comp 只补拉伸量
                    const int64_t d = (gap - TXT_SLOT_NS - jit_ + TXT_SLOT_NS / 2) / TXT_SLOT_NS;
                    const int64_t j = gap - TXT_SLOT_NS - (d > 0 ? d : 0) * TXT_SLOT_NS;
                    comp_ += j;
                    jit_ = j;
                }
            }
            if (ns - comp_ >= bnd_ - TXT_SPLIT_SLACK) {
                f = LidarFrame{};
                f.ts_ns = start_;
                f.x.swap(x_); f.y.swap(y_); f.z.swap(z_); f.t.swap(t_); f.refl.swap(refl_); f.line.swap(lnbuf_);
                x_.clear(); y_.clear(); z_.clear(); t_.clear(); refl_.clear(); lnbuf_.clear();   // swap换回旧帧数据须清空
                closed = true;
                n_frm_++;
                start_ = uint64_t(ns);
                bnd_ += frame_ns_;         // 绝对格点推进, 不随实际行重锚
            }
        }
        if (xm != 0 || ym != 0 || zm != 0) {
            x_.push_back(xm / 1000.0f);
            y_.push_back(ym / 1000.0f);
            z_.push_back(zm / 1000.0f);
            refl_.push_back(r);
            lnbuf_.push_back(ln);         // [改动#13] 线号随点累积
            t_.push_back(float((double)(ns - (int64_t)start_) * 1e-9));
        } else {
            n_zero_++;
        }
        prev_ = ns;
        return closed;
    }

    // 推进当前文件直到产出一帧或耗尽; EOF 尾帧按跨度取舍
    bool step(LidarFrame& f) {
        if (fmt_ >= 1) return raw_step(f);   // [133G适配] fmt=1/2 原始雷达系流式分支(2=公司I系RawLidar 8列, 改动#16)
        while (std::fgets(line_, sizeof line_, f_)) {
            int64_t ns = 0; int32_t xm = 0, ym = 0, zm = 0; uint8_t r = 0, ln = 0;
            n_row_++;
            if (!txt_row(line_, ns, xm, ym, zm, r) || !txt_line(line_, ln) || (open_ && ns < prev_)) {
                n_bad_++;                     // 解析失败或时间回退 = 非数据行混入
                continue;
            }
            if (feed(f, ns, xm, ym, zm, r, ln) && f.size() > 0) return true;   // 空帧跳过继续
        }
        if (open_ && !x_.empty()) {
            const int64_t span = prev_ - (int64_t)start_;
            if (span >= tail_min_ns_) {
                f = LidarFrame{};
                f.ts_ns = start_;
                f.x.swap(x_); f.y.swap(y_); f.z.swap(z_); f.t.swap(t_); f.refl.swap(refl_); f.line.swap(lnbuf_);
                x_.clear(); y_.clear(); z_.clear(); t_.clear(); refl_.clear(); lnbuf_.clear();
                n_frm_++;
                open_ = false;
                return true;
            }
            n_tail_++;
        }
        open_ = false;
        x_.clear(); y_.clear(); z_.clear(); t_.clear(); refl_.clear(); lnbuf_.clear();
        return false;
    }

    // ─────────────────── [133G适配] fmt_==1: 原始雷达系流式解析 ───────────────────

    // 行字段数(空白分隔); 用于首行格式防呆
    static int txt_cols(const char* line) {
        int c = 0;
        const char* p = line;
        while (*p && *p != '\n' && *p != '\r') {
            txt_sp(p);
            if (*p == '\0' || *p == '\n' || *p == '\r') break;
            ++c;
            while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') ++p;
        }
        return c;
    }

    // 第9列内扫方位角(°): 跳过前8字段后解析定点数; 失败=false(该行作废计入n_bad_)
    static bool txt_az(const char* line, double& az) {
        const char* p = line;
        for (int f = 0; f < 8; ++f) {             // 跳过 周 周内秒 x y z refl tag line
            txt_sp(p);
            if (*p == '\0' || *p == '\n' || *p == '\r') return false;
            while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') ++p;
        }
        txt_sp(p);
        bool neg = false;
        if ('-' == *p) { neg = true; ++p; }
        else if ('+' == *p) ++p;
        int64_t ip = 0;
        if (!txt_uint(p, ip)) return false;
        double v = double(ip);
        if ('.' == *p) {
            ++p;
            double sc = 0.1;
            while (*p >= '0' && *p <= '9') { v += (*p - '0') * sc; sc *= 0.1; ++p; }
        }
        az = neg ? -v : v;
        return true;
    }

    // [改动#13] 第8字段线号: 跳过前7字段后解析uint(8列/10列格式线号均在第8字段); 失败=false(行作废)
    static bool txt_line(const char* line, uint8_t& ln) {
        const char* p = line;
        for (int f = 0; f < 7; ++f) {             // 跳过 周 周内秒 x y z refl tag
            txt_sp(p);
            if (*p == '\0' || *p == '\n' || *p == '\r') return false;
            while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') ++p;
        }
        txt_sp(p);
        int64_t v = 0;
        if (!txt_uint(p, v) || v > 255) return false;
        ln = uint8_t(v);
        return true;
    }

    // ── [改动#16] fmt=2 公司I系RawLidar 8列直读: x y z refl 周内秒 线号 方位角 周 ──
    // 仅列序与fmt=0/1不同, 时间10ns保真; 分帧复用fmt=1全链, 勿喂E系(ECEF)或I目录9列文件
    static bool txt_row_i(const char* line, int64_t& ns, int32_t& xm, int32_t& ym, int32_t& zm, uint8_t& refl) {
        const char* p = line;
        txt_sp(p);
        if (!txt_mm(p, xm)) return false;                       // x
        txt_sp(p);
        if (!txt_mm(p, ym)) return false;                       // y
        txt_sp(p);
        if (!txt_mm(p, zm)) return false;                       // z
        txt_sp(p);
        int64_t r = 0;
        if (!txt_uint(p, r) || r > 255) return false;           // refl
        refl = uint8_t(r);
        txt_sp(p);
        int64_t s = 0;
        if (!txt_uint(p, s)) return false;                      // 周内秒
        int nd = 0;
        int64_t f = 0;
        if ('.' == *p) {
            ++p;
            int64_t d = 0;
            while (*p >= '0' && *p <= '9' && nd < 9) { d = d * 10 + (*p - '0'); ++nd; ++p; }
            while (*p >= '0' && *p <= '9') ++p;
            f = d;
        }
        txt_sp(p);
        int64_t skip = 0;
        if (!txt_uint(p, skip)) return false;                   // 线号(此处仅跳过)
        txt_sp(p);
        if ('-' == *p || '+' == *p) ++p;                        // 方位角(仅跳过)
        if (!txt_uint(p, skip)) return false;
        if ('.' == *p) { ++p; while (*p >= '0' && *p <= '9') ++p; }
        txt_sp(p);
        int64_t w = 0;
        if (!txt_uint(p, w)) return false;                      // 周
        if (w < 1000 || w > 4000 || s < 0 || s >= 604800) return false;
        for (int k = nd; k < 9; ++k) f *= 10;
        ns = TXT_GPS_NS + w * 604800000000000LL + s * 1000000000LL + f;
        return true;
    }
    static bool txt_line_i(const char* line, uint8_t& ln) {     // 第6字段=线号
        const char* p = line;
        for (int f = 0; f < 5; ++f) {                           // 跳过 x y z refl 周内秒
            txt_sp(p);
            if (*p == '\0' || *p == '\n' || *p == '\r') return false;
            while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') ++p;
        }
        txt_sp(p);
        int64_t v = 0;
        if (!txt_uint(p, v) || v > 255) return false;
        ln = uint8_t(v);
        return true;
    }
    static bool txt_az_i(const char* line, double& az) {        // 第7字段=方位角
        const char* p = line;
        for (int f = 0; f < 6; ++f) {                           // 跳过 x y z refl 周内秒 线号
            txt_sp(p);
            if (*p == '\0' || *p == '\n' || *p == '\r') return false;
            while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') ++p;
        }
        txt_sp(p);
        bool neg = false;
        if ('-' == *p) { neg = true; ++p; }
        else if ('+' == *p) ++p;
        int64_t ip = 0;
        if (!txt_uint(p, ip)) return false;
        double v = double(ip);
        if ('.' == *p) {
            ++p;
            double sc = 0.1;
            while (*p >= '0' && *p <= '9') { v += (*p - '0') * sc; sc *= 0.1; ++p; }
        }
        az = neg ? -v : v;
        return true;
    }

    // 定界+累积(喂入须为时间序): 方位角降幅>50°=内扫过零回卷→关帧, 回卷行归新帧;
    // 零值行不进点集但参与定界(实测回卷全部落在零值行上); 首/尾不完整圈<90ms丢弃
    // [改动#12 2026-10-22] 加时间上限关帧(≥TXT_FRAME_NS=96ms): nei1类电机慢转数据
    //   方位角回卷只落在文件边界, 原逻辑每文件仅1个~2s巨型帧→IMU/Lidar失步+背压卡死;
    //   回卷关帧优先保留(leida_jing 10Hz内扫行为不变); 96ms>TAIL_MIN(90ms)帧不会被丢
    bool raw_feed(LidarFrame& f, const RawRow& rr) {
        bool closed = false;
        if (!open_) {
            open_ = true;
            start_ = uint64_t(rr.ns);
        } else if (rr.az - prev_az_ < -50.0 || rr.ns - (int64_t)start_ >= frame_ns_) {
            if (rr.az - prev_az_ < -50.0) n_wrap_++; else n_tclose_++;   // [改动#12] 分开计数
            const int64_t span = rr.ns - (int64_t)start_;
            if (!x_.empty() && span >= tail_min_ns_) {
                f = LidarFrame{};
                f.ts_ns = start_;
                f.x.swap(x_); f.y.swap(y_); f.z.swap(z_); f.t.swap(t_); f.refl.swap(refl_); f.line.swap(lnbuf_);
                closed = true;
                n_frm_++;
            } else if (!x_.empty()) {
                n_tail_++;
            }
            x_.clear(); y_.clear(); z_.clear(); t_.clear(); refl_.clear(); lnbuf_.clear();
            start_ = uint64_t(rr.ns);
        }
        if (rr.x != 0 || rr.y != 0 || rr.z != 0) {
            x_.push_back(rr.x / 1000.0f);
            y_.push_back(rr.y / 1000.0f);
            z_.push_back(rr.z / 1000.0f);
            refl_.push_back(rr.r);
            lnbuf_.push_back(rr.ln);      // [改动#13] 线号随点累积
            t_.push_back(float((double)(rr.ns - (int64_t)start_) * 1e-9));   // 点时间保真10ns
        } else {
            n_zero_++;
        }
        prev_az_ = rr.az;
        last_ns_ = rr.ns;
        return closed;
    }

    // 排序发射: 稳定排序整个窗口后按时间序喂入前 emit_n 行(90ms帧≈2000行,
    // 32行发射窗内至多关一帧, 关帧不中断喂入), 余行前移留作下窗基座
    bool raw_drain(LidarFrame& f, int emit_n) {
        std::stable_sort(rbuf_, rbuf_ + rn_,
                         [](const RawRow& a, const RawRow& b) { return a.ns < b.ns; });
        bool closed = false;
        for (int i = 0; i < emit_n; ++i)
            if (raw_feed(f, rbuf_[i])) closed = true;
        const int rem = rn_ - emit_n;
        for (int i = 0; i < rem; ++i) rbuf_[i] = rbuf_[emit_n + i];
        rn_ = rem;
        return closed;
    }

    // 文件末校验: 回卷数 vs 时长×10Hz 偏离>5%告警(第9列语义/丢段防呆)
    void wrap_sanity() {
        if (n_wrap_ == 0 || !raw_first_) return;
        if (n_tclose_ >= n_wrap_) return;   // [改动#12] 时间分帧主导(慢转电机模式): 10Hz回卷假设不适用, 跳过校验
        const double span = double(last_ns_ - raw_first_ns_) * 1e-9;
        if (span <= 0.0) return;
        const double expect = span * 10.0;
        const double dev = std::fabs(double(n_wrap_) - expect) / expect;
        if (dev > 0.05)
            std::printf("[TxtLid][133G] ★告警: 方位角回卷 %llu 次, 期望 %.1f (%.1fs×10Hz), 偏离 %.0f%%\n",
                        (unsigned long long)n_wrap_, expect, span, dev * 100.0);
    }

    // fmt_==1 主路径: 读行→64行窗口排序(乱序跨度=32行块)→回卷定界→产帧; EOF冲尾
    bool raw_step(LidarFrame& f) {
        while (std::fgets(line_, sizeof line_, f_)) {
            n_row_++;
            RawRow rr;
            uint8_t r8 = 0;
            const bool pok = (fmt_ == 2)     // [改动#16] fmt=2按I系列序解析
                ? (txt_row_i(line_, rr.ns, rr.x, rr.y, rr.z, r8) && txt_az_i(line_, rr.az) && txt_line_i(line_, rr.ln))
                : (txt_row(line_, rr.ns, rr.x, rr.y, rr.z, r8) && txt_az(line_, rr.az) && txt_line(line_, rr.ln));
            if (!pok) {
                n_bad_++;
                continue;
            }
            rr.r = r8;
            if (!raw_first_) { raw_first_ = true; raw_first_ns_ = rr.ns; }
            rbuf_[rn_++] = rr;
            if (rn_ == 64 && raw_drain(f, 32)) return true;
        }
        if (rn_ > 0 && raw_drain(f, rn_)) return true;
        if (open_ && !x_.empty()) {                      // EOF 尾帧按跨度取舍
            const int64_t span = last_ns_ - (int64_t)start_;
            if (span >= tail_min_ns_) {
                f = LidarFrame{};
                f.ts_ns = start_;
                f.x.swap(x_); f.y.swap(y_); f.z.swap(z_); f.t.swap(t_); f.refl.swap(refl_); f.line.swap(lnbuf_);
                x_.clear(); y_.clear(); z_.clear(); t_.clear(); refl_.clear(); lnbuf_.clear();
                n_frm_++;
                open_ = false;
                wrap_sanity();
                return true;
            }
            n_tail_++;
        }
        open_ = false;
        x_.clear(); y_.clear(); z_.clear(); t_.clear(); refl_.clear(); lnbuf_.clear();
        wrap_sanity();
        return false;
    }
};

// ─────────────────────────── IMU txt ───────────────────────────
// 10列: SysWeek SysSecond GpsWeek GpsSecond GyroX Y Z(rad/s) AcceX Y Z(m/s^2)
struct ImuSample {
    double t = 0;                        // epoch秒(公司原始时间轴)
    float gx = 0, gy = 0, gz = 0;        // rad/s
    float ax = 0, ay = 0, az = 0;        // m/s² (垫片Imu即此单位, lio_node同)
};

inline std::vector<ImuSample> load_imu_txt(const std::string& path) {
    std::vector<ImuSample> v;
    std::ifstream fin(path);
    if (!fin) return v;
    std::string line;
    for (int ln = 0; std::getline(fin, line); ++ln) {
        if (ln < 2) continue;            // 2行表头
        std::istringstream ss(line);
        int sysw, gpsw; double syss, gpss;
        ImuSample s;
        if (!(ss >> sysw >> syss >> gpsw >> gpss
              >> s.gx >> s.gy >> s.gz >> s.ax >> s.ay >> s.az)) continue;
        s.t = GPS_UNIX + sysw * 604800.0 + syss;   // [修正2026-09-22b] 改用系统周/周秒: 与雷达ts/图像文件名同轴; GPS锁定时两列逐位相等(nei_1零影响), 无锁定时避免恒定同步偏差
        v.push_back(s);
    }
    return v;
}

// ─────────────────────────── 图像目录 ───────────────────────────
struct ImageItem { double t = 0; std::string path; };

inline std::vector<ImageItem> list_images(const std::string& dir) {
    // 文件名 2436-470751-854_00000-M.JPG → epoch秒; 兼容直接放根目录或子目录
    if (dir.empty()) return {};
    std::vector<std::string> names;
    fs::path root(dir);
    std::error_code ec;
    if (!fs::exists(root, ec) || !fs::is_directory(root, ec)) return {};
    auto grab = [&](const fs::path& d) {
        if (!fs::exists(d, ec)) return;
        for (auto& e : fs::directory_iterator(d, ec)) {
            const std::string n = e.path().filename().string();
            if (n.size() > 8 && n.substr(n.size() - 6) == "-M.JPG")
                names.push_back((d / n).string());
        }
    };
    grab(root);
    for (auto& e : fs::directory_iterator(root, ec))   // 子目录(0000..0009)
        if (e.is_directory(ec)) grab(e.path());
    std::sort(names.begin(), names.end());          // 文件名排序=时间序(Python同款)
    std::vector<ImageItem> out;
    out.reserve(names.size());
    for (auto& n : names) {
        // 2436-470751-854_00000-M.JPG
        const std::string base = fs::path(n).filename().string();
        int w, sec, ms;
        if (std::sscanf(base.c_str(), "%d-%d-%d_", &w, &sec, &ms) != 3) continue;
        ImageItem it;
        it.t = GPS_UNIX + w * 604800.0 + sec + ms / 1000.0;
        it.path = n;
        out.push_back(it);
    }
    return out;
}

// ─────────────────── 数据集根目录自动发现(一条命令跑任意数据集) ───────────────────
// 目录约定(与Linux回放链一致): <ds>/Lidar/*.lid  <ds>/Pos/*_IMU.txt  <ds>/Image/M/
inline bool discover_dataset(const std::string& ds_root,
                             std::string& lid_dir, std::string& imu_txt, std::string& img_dir) {
    fs::path root(ds_root);
    if (!fs::exists(root / "Lidar")) return false;
    lid_dir = (root / "Lidar").string();
    img_dir = (root / "Image" / "M").string();
    for (auto& e : fs::directory_iterator(root / "Pos")) {
        const std::string n = e.path().filename().string();
        if (n.size() > 8 && n.substr(n.size() - 8) == "_IMU.txt") {
            imu_txt = e.path().string();
            break;
        }
    }
    return !imu_txt.empty() && fs::exists(fs::path(img_dir));
}

} // namespace io
} // namespace livo
