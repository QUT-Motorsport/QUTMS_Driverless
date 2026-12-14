#include "vehicle_dynamics_sim/lidar/fairy.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <omp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

namespace vehicle_dynamics_sim::lidar {

namespace {

constexpr double CD = M_PI / 18000.0;  // 0.01 deg in rad
constexpr double DIST_RES = 0.005;     // m
constexpr double RXY = 0.021707;       // m, lens offset
constexpr double RZ = 0.045;           // m, lens height
constexpr double BLOCK_US_DRIVER = 69.462;

// us
constexpr double FIRING_US[4] = {0.0, 8.160, 31.008, 53.856};
int firing_group(int ch) { return ch < 32 ? 0 : ch < 48 ? 1 : ch < 64 ? 2 : 3; }

// byte offsets
constexpr size_t MSOP_PKT_CNT = 8, MSOP_DATA_TYPE = 16, MSOP_TS = 20, MSOP_LIDAR_MODE = 32, MSOP_TEMP = 38,
                 MSOP_BLOCKS = 42, BLOCK_LEN = 148;
constexpr size_t DIFOP_RPM = 8, DIFOP_FOV = 32, DIFOP_SN = 292, DIFOP_RETURN = 300, DIFOP_VERT = 468, DIFOP_HORIZ = 756,
                 DIFOP_QX = 1092, DIFOP_TAIL = 1246;

void put16(uint8_t* p, uint16_t v) { p[0] = v >> 8, p[1] = v & 0xFF; }
void put32(uint8_t* p, uint32_t v) { p[0] = v >> 24, p[1] = (v >> 16) & 0xFF, p[2] = (v >> 8) & 0xFF, p[3] = v & 0xFF; }
void put_float(uint8_t* p, float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    put32(p, u);
}
void put_stamp(uint8_t* p, int64_t ns) {
    uint64_t sec = static_cast<uint64_t>(ns / 1000000000), us = static_cast<uint64_t>((ns % 1000000000) / 1000);
    for (int i = 5; i >= 0; i--) p[i] = sec & 0xFF, sec >>= 8;
    for (int i = 3; i >= 0; i--) p[6 + i] = us & 0xFF, us >>= 8;
}

struct Rng {
    uint64_t s;
    uint64_t next() {
        uint64_t z = (s += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    double uniform() { return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0); }
    double normal() {
        double u = std::max(1e-12, uniform()), v = uniform();
        return std::sqrt(-2 * std::log(u)) * std::cos(2 * M_PI * v);
    }
};

struct Mat3 {
    double m[3][3];
    Vec3 operator*(Vec3 v) const {
        return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
    }
    Vec3 t(Vec3 v) const {
        return {m[0][0] * v.x + m[1][0] * v.y + m[2][0] * v.z, m[0][1] * v.x + m[1][1] * v.y + m[2][1] * v.z,
                m[0][2] * v.x + m[1][2] * v.y + m[2][2] * v.z};
    }
    Mat3 operator*(const Mat3& b) const {
        Mat3 r{};
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) r.m[i][j] = m[i][0] * b.m[0][j] + m[i][1] * b.m[1][j] + m[i][2] * b.m[2][j];
        return r;
    }
};

Mat3 rpy(double r, double p, double y) {
    double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
    return {{{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
             {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
             {-sp, cp * sr, cp * cr}}};
}

BodyPose lerp(const BodyPose& a, const BodyPose& b, int64_t t) {
    double f = b.stamp_ns > a.stamp_ns ? static_cast<double>(t - a.stamp_ns) / (b.stamp_ns - a.stamp_ns) : 0;
    f = std::clamp(f, 0.0, 1.0);
    auto mix = [f](double u, double v) { return u + f * (v - u); };
    double dyaw = std::remainder(b.yaw - a.yaw, 2 * M_PI);
    return {
        t, mix(a.x, b.x), mix(a.y, b.y), mix(a.z, b.z), mix(a.roll, b.roll), mix(a.pitch, b.pitch), a.yaw + f * dyaw};
}

BodyPose interp(const std::vector<BodyPose>& v, int64_t t) {
    auto it = std::lower_bound(v.begin(), v.end(), t, [](const BodyPose& p, int64_t s) { return p.stamp_ns < s; });
    if (it == v.begin()) return *it;
    if (it == v.end()) return v.back();
    return lerp(*(it - 1), *it, t);
}

}  // namespace

FairyLidar::FairyLidar(const Scene& scene, const FairyOptions& o) : scene_(scene), o_(o) {
    for (int ch = 0; ch < CHANNELS; ch++) {
        vert_cd_[ch] = static_cast<int32_t>(std::lround(-1600 + ch * 3200.0 / (CHANNELS - 1)));
        fire_us_[ch] = FIRING_US[firing_group(ch)];
        az_step_[ch] = static_cast<int32_t>(25.0f * static_cast<float>(fire_us_[ch] / BLOCK_US_DRIVER));
    }
    e50_ = 0.10 / (o.range_10pct * o.range_10pct);
    sock_ = socket(AF_INET, SOCK_DGRAM, 0);
    int buf = 4 << 20;
    setsockopt(sock_, SOL_SOCKET, SO_SNDBUF, &buf, sizeof(buf));
    worker_ = std::thread([this] { run(); });
}

FairyLidar::~FairyLidar() {
    stop_ = true;
    if (worker_.joinable()) worker_.join();
    if (sock_ >= 0) close(sock_);
}

void FairyLidar::push(const BodyPose& p) {
    std::lock_guard<std::mutex> lock(mu_);
    if (!poses_.empty() && p.stamp_ns <= poses_.back().stamp_ns) return;
    poses_.push_back(p);
    while (poses_.size() > 10000) poses_.pop_front();
}

FairyLidar::Stats FairyLidar::stats() const {
    std::lock_guard<std::mutex> lock(mu_);
    return stats_;
}

void FairyLidar::difop(uint8_t* p) const {
    std::memset(p, 0, PKT_LEN);
    const uint8_t id[8] = {0xA5, 0xFF, 0x00, 0x5A, 0x11, 0x11, 0x55, 0x55};
    std::memcpy(p, id, 8);
    put16(p + DIFOP_RPM, 600);
    put16(p + DIFOP_FOV, 0);
    put16(p + DIFOP_FOV + 2, 36000);
    const uint8_t sn[6] = {0x51, 0x55, 0x54, 0x4D, 0x53, 0x01};
    std::memcpy(p + DIFOP_SN, sn, 6);
    p[DIFOP_RETURN] = 0x01;  // strongest return
    for (int ch = 0; ch < CHANNELS; ch++) {
        uint8_t* v = p + DIFOP_VERT + 3 * ch;
        v[0] = vert_cd_[ch] < 0 ? 1 : 0;
        put16(v + 1, static_cast<uint16_t>(std::abs(vert_cd_[ch])));
        uint8_t* h = p + DIFOP_HORIZ + 3 * ch;
        h[0] = 0;
        put16(h + 1, 0);
    }
    put_float(p + DIFOP_QX + 12, 1.0f);
    p[DIFOP_TAIL] = 0x0F, p[DIFOP_TAIL + 1] = 0xF0;
}

bool FairyLidar::render(const std::vector<BodyPose>& poses, int64_t column, uint8_t* pkt, uint64_t& points) const {
    const int64_t col_in_rev = column % COLUMNS_PER_REV, frame = column / COLUMNS_PER_REV;
    if (o_.blind_gap && frame % 10 == 0) {
        int32_t az = static_cast<int32_t>(col_in_rev * 25),
                g0 = static_cast<int32_t>(std::lround(o_.gap_start_deg * 100));
        if ((az - g0 + 36000) % 36000 < 2140) return false;
    }
    std::memset(pkt, 0, PKT_LEN);
    const uint8_t id[4] = {0x55, 0xAA, 0x05, 0x5A};
    std::memcpy(pkt, id, 4);
    pkt[MSOP_DATA_TYPE] = 0x00;
    pkt[MSOP_DATA_TYPE + 1] = 0x01;  // strongest return
    pkt[MSOP_LIDAR_MODE] = 0x02;     // 96 channels
    const int64_t t0 = static_cast<int64_t>(std::llround(column * BLOCK_NS));
    put_stamp(pkt + MSOP_TS, t0);
    uint16_t temp = static_cast<uint16_t>(42.0 / 0.0625 * 8);  // 42 C
    std::memcpy(pkt + MSOP_TEMP, &temp, 2);

    Rng rng{o_.seed * 0x2545F4914F6CDD1Dull ^ static_cast<uint64_t>(column)};
    const Mat3 mount = rpy(o_.rpy[0], o_.rpy[1], o_.rpy[2]);
    const Vec3 mount_xyz{o_.xyz[0], o_.xyz[1], o_.xyz[2]};

    struct Cand {
        int idx;
        double az, az_half, el_lo, el_hi;
    };
    std::vector<Cand> cand;
    {
        BodyPose b = interp(poses, t0);
        Mat3 R = rpy(b.roll, b.pitch, b.yaw) * mount;
        Vec3 P = Vec3{b.x, b.y, b.z} + rpy(b.roll, b.pitch, b.yaw) * mount_xyz;
        double mid = (col_in_rev * 25 + 50) * CD;
        const double margin = 0.4 * M_PI / 180;
        const auto& cones = scene_.cones();
        for (size_t i = 0; i < cones.size(); i++) {
            const ConeShape& s = scene_.shape(cones[i].kind);
            double rb = s.base_half * M_SQRT2 + 0.02;
            Vec3 base = R.t(Vec3{cones[i].x, cones[i].y, cones[i].z} - P);
            Vec3 top = R.t(Vec3{cones[i].x, cones[i].y, cones[i].z + s.height} - P);
            double dh = std::hypot(base.x, base.y);
            if (dh > o_.max_range + 1) continue;
            double az = std::atan2(-base.y, base.x);
            double half = dh > rb ? std::asin(rb / dh) + margin : M_PI;
            if (std::abs(std::remainder(az - mid, 2 * M_PI)) > half + 0.6 * M_PI / 180) continue;
            double near = std::max(dh - rb, 0.05), far = dh + rb;
            double el_lo = std::min(std::atan2(base.z, near), std::atan2(base.z, far)) - margin;
            double el_hi = std::max(std::atan2(top.z, near), std::atan2(top.z, far)) + margin;
            cand.push_back({static_cast<int>(i), az, half, el_lo, el_hi});
        }
    }

    static constexpr double SUB[5][3] = {
        {0, 0, 0.4}, {0.35, 0, 0.15}, {-0.35, 0, 0.15}, {0, 0.35, 0.15}, {0, -0.35, 0.15}};
    for (int c = 0; c < COLUMNS_PER_PKT; c++) {
        const int64_t col = column + c;
        const int32_t az = static_cast<int32_t>((col % COLUMNS_PER_REV) * 25);
        const int64_t tc = static_cast<int64_t>(std::llround(col * BLOCK_NS));
        BodyPose b = interp(poses, tc + 27000);
        Mat3 Rb = rpy(b.roll, b.pitch, b.yaw);
        Mat3 R = Rb * mount;
        Vec3 P = Vec3{b.x, b.y, b.z} + Rb * mount_xyz;
        for (int half = 0; half < 2; half++) {
            uint8_t* blk = pkt + MSOP_BLOCKS + (2 * c + half) * BLOCK_LEN;
            blk[0] = 0xFF, blk[1] = 0xEE;
            put16(blk + 2, static_cast<uint16_t>(az));
            for (int k = 0; k < CHANNELS_PER_BLOCK; k++) {
                const int ch = half * CHANNELS_PER_BLOCK + k;
                const int32_t h0 = az + az_step_[ch];
                const double h = h0 * CD, v = vert_cd_[ch] * CD;
                const double ch_ = std::cos(h), sh = std::sin(h), cv = std::cos(v), sv = std::sin(v);
                const Vec3 o_l{RXY * ch_, -RXY * sh, RZ};
                const Vec3 d_l{cv * ch_, -cv * sh, sv};
                const Vec3 dh{-cv * sh, -cv * ch_, 0}, dv{-sv * ch_, sv * sh, cv};
                const Vec3 o = P + R * o_l;

                struct Part {
                    double t, e, w_rho_cos;
                };
                Part parts[5];
                int n = 0;
                int near_idx[16], nn = 0;
                for (const auto& cd : cand)
                    if (nn < 16 && v >= cd.el_lo && v <= cd.el_hi &&
                        std::abs(std::remainder(h - cd.az, 2 * M_PI)) <= cd.az_half)
                        near_idx[nn++] = cd.idx;
                Hit ground;
                bool on_ground = scene_.cast_ground(o, R * d_l, o_.max_range + 5, ground) && ground.t > 0.1;
                for (const auto& s : SUB) {
                    Vec3 d = R * normalised(d_l + (s[0] * o_.divergence_h) * dh + (s[1] * o_.divergence_v) * dv);
                    Hit hit;
                    double far = on_ground ? ground.t : o_.max_range + 5;
                    if (nn == 0 || !scene_.cast_cones(o, d, 0.1, far, near_idx, nn, hit)) {
                        if (!on_ground) continue;
                        hit = ground;
                    }
                    double wrc = s[2] * hit.rho * hit.cos_i;
                    parts[n++] = {hit.t, wrc / (hit.t * hit.t), wrc};
                }
                for (int i = 1; i < n; i++)
                    for (int j = i; j > 0 && parts[j].t < parts[j - 1].t; j--) std::swap(parts[j], parts[j - 1]);
                double best_e = 0, best_t = 0, best_refl = 0;
                for (int i = 0; i < n;) {
                    double e = 0, et = 0, refl = 0;
                    int j = i;
                    while (j < n && parts[j].t - parts[i].t < o_.pulse_merge)
                        e += parts[j].e, et += parts[j].e * parts[j].t, refl += parts[j].w_rho_cos, j++;
                    if (e > best_e) best_e = e, best_t = et / e, best_refl = refl;
                    i = j;
                }
                uint16_t raw = 0;
                uint8_t intensity = 0;
                if (best_e > 0) {
                    double p = 1 / (1 + std::exp(-std::log(best_e / e50_) / o_.detect_spread));
                    if (best_t <= o_.max_range && rng.uniform() < p) {
                        double sigma = o_.precision * (1 + 1.5 * std::sqrt(std::min(1.0, e50_ / best_e)));
                        double r = best_t + sigma * rng.normal();
                        long cnt = std::lround(r / DIST_RES);
                        if (cnt > 20 && cnt < 0x7FFF) {
                            raw = static_cast<uint16_t>(cnt);
                            double refl = 100 * best_refl + 1.5 * rng.normal();
                            intensity = static_cast<uint8_t>(std::clamp(std::lround(refl), 1L, 255L));
                        }
                    }
                }
                if (raw == 0 && rng.uniform() < o_.noise_rate) {
                    raw = static_cast<uint16_t>(std::lround((0.5 + 40 * rng.uniform()) / DIST_RES));
                    intensity = static_cast<uint8_t>(1 + rng.uniform() * 6);
                }
                if (raw) points++;
                uint8_t* cell = blk + 4 + 3 * k;
                put16(cell, raw);
                cell[2] = intensity;
            }
        }
    }
    return true;
}

void FairyLidar::run() {
    sockaddr_in msop{}, dif{};
    msop.sin_family = dif.sin_family = AF_INET;
    inet_pton(AF_INET, o_.host.c_str(), &msop.sin_addr);
    dif.sin_addr = msop.sin_addr;
    msop.sin_port = htons(static_cast<uint16_t>(o_.msop_port));
    dif.sin_port = htons(static_cast<uint16_t>(o_.difop_port));

    omp_set_num_threads(std::max(1, o_.threads));
    int64_t next = -1, last_difop_s = -1;
    std::vector<BodyPose> snap;
    std::vector<uint8_t> buf;
    std::vector<char> ok;
    std::vector<uint64_t> pts;
    double render_s = 0;
    int64_t window_start = -1;
    while (!stop_) {
        int64_t oldest, latest;
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (poses_.size() < 2) {
                oldest = latest = -1;
            } else {
                oldest = poses_.front().stamp_ns;
                latest = poses_.back().stamp_ns;
            }
        }
        if (latest < 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }
        auto col_at = [](int64_t ns) { return static_cast<int64_t>(std::ceil(ns / BLOCK_NS)); };
        if (next < 0 || next * BLOCK_NS < oldest || latest - next * BLOCK_NS > 0.25e9) {
            if (next >= 0) {
                std::lock_guard<std::mutex> lock(mu_);
                stats_.skipped++;
            }
            next = (col_at(std::max(oldest, latest - static_cast<int64_t>(0.02e9))) + 3) / 4 * 4;
        }
        int64_t ready = static_cast<int64_t>(std::floor((latest - 60000) / BLOCK_NS));
        int n = static_cast<int>(std::min<int64_t>((ready - next) / 4, 90));
        if (n <= 0) {
            std::this_thread::sleep_for(std::chrono::microseconds(500));
            continue;
        }
        int64_t t_a = static_cast<int64_t>(next * BLOCK_NS) - 3000000,
                t_b = static_cast<int64_t>((next + 4 * n) * BLOCK_NS) + 3000000;
        {
            std::lock_guard<std::mutex> lock(mu_);
            snap.clear();
            for (const auto& p : poses_)
                if (p.stamp_ns >= t_a && p.stamp_ns <= t_b) snap.push_back(p);
            while (poses_.size() > 2 && poses_.front().stamp_ns < t_a - 50000000) poses_.pop_front();
        }
        if (snap.empty()) {
            next += 4 * n;
            continue;
        }
        auto w0 = std::chrono::steady_clock::now();
        buf.resize(static_cast<size_t>(n) * PKT_LEN);
        ok.assign(n, 0);
        pts.assign(n, 0);
#pragma omp parallel for schedule(dynamic, 2)
        for (int i = 0; i < n; i++) ok[i] = render(snap, next + 4 * i, &buf[static_cast<size_t>(i) * PKT_LEN], pts[i]);
        render_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();

        int64_t sec = static_cast<int64_t>(next * BLOCK_NS / 1e9);
        if (sec != last_difop_s) {
            uint8_t d[PKT_LEN];
            difop(d);
            sendto(sock_, d, PKT_LEN, 0, reinterpret_cast<sockaddr*>(&dif), sizeof(dif));
            last_difop_s = sec;
        }
        uint64_t sent = 0, points = 0;
        for (int i = 0; i < n; i++) {
            if (!ok[i]) continue;
            uint8_t* p = &buf[static_cast<size_t>(i) * PKT_LEN];
            put32(p + MSOP_PKT_CNT, pkt_count_);
            put32(p + MSOP_PKT_CNT + 4, pkt_count_);
            pkt_count_++;
            sendto(sock_, p, PKT_LEN, 0, reinterpret_cast<sockaddr*>(&msop), sizeof(msop));
            sent++;
            points += pts[i];
        }
        next += 4 * n;
        if (window_start < 0) window_start = next;
        {
            std::lock_guard<std::mutex> lock(mu_);
            stats_.packets += sent;
            stats_.points += points;
            double span = (next - window_start) * BLOCK_NS / 1e9;
            if (span > 2) {
                stats_.render_ms_per_s = 1000 * render_s / span;
                render_s = 0;
                window_start = next;
            }
        }
    }
}

}  // namespace vehicle_dynamics_sim::lidar
