// RoboSense Fairy, simulated down to its UDP packets
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "vehicle_dynamics_sim/lidar/scene.hpp"

namespace vehicle_dynamics_sim::lidar {

struct BodyPose {
    int64_t stamp_ns = 0;
    double x = 0, y = 0, z = 0;
    double roll = 0, pitch = 0, yaw = 0;
};

struct FairyOptions {
    std::string host = "127.0.0.1";
    int msop_port = 6699, difop_port = 7788;
    std::array<double, 3> xyz{0, 0, 1.0}, rpy{0, 0, 0};  // m, rad
    double divergence_h = 0.0017, divergence_v = 0.0017;  // rad
    double precision = 0.01;                              // m
    double max_range = 150, range_10pct = 80;             // m
    double detect_spread = 0.25;
    double pulse_merge = 0.3;                             // m
    double noise_rate = 2e-5;                             // per firing
    bool blind_gap = true;
    double gap_start_deg = 180;                           // once a second gap
    unsigned seed = 1;
    int threads = 4;
};

class FairyLidar {
public:
    FairyLidar(const Scene& scene, const FairyOptions& o);
    ~FairyLidar();
    FairyLidar(const FairyLidar&) = delete;
    FairyLidar& operator=(const FairyLidar&) = delete;

    void push(const BodyPose& p);

    struct Stats {
        uint64_t packets = 0, points = 0, skipped = 0;
        double render_ms_per_s = 0;
    };
    Stats stats() const;

    static constexpr int CHANNELS = 96, BLOCKS = 8, CHANNELS_PER_BLOCK = 48, COLUMNS_PER_PKT = 4;
    static constexpr int COLUMNS_PER_REV = 1440, PKT_LEN = 1248;
    static constexpr double BLOCK_NS = 1e9 / (10.0 * COLUMNS_PER_REV);

private:
    void run();
    bool render(const std::vector<BodyPose>& poses, int64_t column, uint8_t* pkt, uint64_t& points) const;
    void difop(uint8_t* pkt) const;

    const Scene& scene_;
    FairyOptions o_;
    std::array<int32_t, CHANNELS> vert_cd_{};  // 0.01 deg
    std::array<double, CHANNELS> fire_us_{};   // us
    std::array<int32_t, CHANNELS> az_step_{};  // 0.01 deg
    double e50_ = 0;

    mutable std::mutex mu_;
    std::deque<BodyPose> poses_;
    std::atomic<bool> stop_{false};
    std::thread worker_;
    int sock_ = -1;
    uint32_t pkt_count_ = 0;
    Stats stats_;
};

}
