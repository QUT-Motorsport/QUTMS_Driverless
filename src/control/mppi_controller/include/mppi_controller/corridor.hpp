// track edges from the cone map, no colours needed
#pragma once

#include <array>
#include <vector>

#include "mppi_controller/path.hpp"

namespace mppi_controller {

using Cones = std::vector<std::array<double, 2>>;

struct CorridorOptions {
    double station = 0.5;         // m
    double window = 4.0;          // m
    double line_tol = 0.4;        // m
    int support = 2;              // cones per line
    double widen_rate = 0.1;      // m per m
    // m, between the edge lines
    double min_track = 2.5;
    double max_offset = 4.0;      // m
    double cone_radius = 0.1;     // m
    double min_width = 0.8;       // m
    double max_width = 4.0;
    double fallback_width = 1.5;  // m, no cones on that side
    int iterations = 8;
    int smooth = 2;
    double spacing = 0.25;        // m
    // standard deviations of cone position
    double edge_sigmas = 2.0;
};

// xx, xy, yy (m2)
using ConeCov = std::vector<std::array<double, 3>>;

struct Corridor {
    bool ok = false;
    Path path;
    Cones left, right;
    std::vector<int> inside;   // false cones on the track
    std::vector<int> outside;  // past the edge
};

Corridor build_corridor(const Path& centre, const Cones& cones, const CorridorOptions& o = {}, const ConeCov& cov = {});

struct TraceOptions {
    double step = 0.5;                       // m
    double look_min = 1.0, look_max = 6.0;   // m
    double max_lateral = 4.0;                // m
    double aim = 3.0;                        // m
    double min_gate = 1.8, max_gate = 7.0;   // m
    double gate_tol = 1.0;                   // m
    double max_turn = 0.45;                  // rad per m
    // m, rad
    double min_radius = 3.0, midpoint_wobble = 0.5;
    double max_length = 600;                 // m
    double close_distance = 2.0;             // m
    double min_loop = 30;                    // m
    double blind = 8;                        // m
};

Path trace_centre(const Cones& cones, double x, double y, double heading, const TraceOptions& o = {},
                  double spacing = 0.25);

}
