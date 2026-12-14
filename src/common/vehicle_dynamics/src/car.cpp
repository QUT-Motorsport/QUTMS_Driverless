#include "vehicle_dynamics/car.hpp"

#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <set>

namespace fs = std::filesystem;

namespace vehicle_dynamics {

namespace {

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
    s.erase(0, s.find_first_not_of(" \t"));
    s.erase(s.find_last_not_of(" \t") + 1);
    return s;
}

std::string joined(const std::vector<std::string>& v) {
    std::string s;
    for (const auto& x : v) s += (s.empty() ? "" : ", ") + x;
    return "[" + s + "]";
}

YAML::Node read(const fs::path& p) {
    YAML::Node n = YAML::LoadFile(p.string());
    if (n.IsNull()) return YAML::Node(YAML::NodeType::Map);
    if (!n.IsMap()) throw CarError(p.string() + " must hold a mapping");
    return n;
}

void merge(YAML::Node dst, const YAML::Node& src) {
    for (const auto& kv : src) {
        std::string k = kv.first.as<std::string>();
        const YAML::Node& v = kv.second;
        if (v.IsMap() && v.size() > 0 && dst[k].IsMap()) {
            merge(dst[k], v);
        } else {
            dst[k] = YAML::Clone(v);
        }
    }
}

void layers(const std::string& dir, const std::string& name, std::vector<std::string> seen, YAML::Node& out) {
    if (std::find(seen.begin(), seen.end(), name) != seen.end()) {
        std::string chain;
        for (const auto& s : seen) chain += s + " -> ";
        throw CarError("inherits loop: " + chain + name);
    }
    fs::path car = fs::path(dir) / name;
    if (!fs::exists(car / "setup.yaml"))
        throw CarError("unknown vehicle '" + name + "', one of " + joined(available(dir)));
    YAML::Node setup = read(car / "setup.yaml");
    if (setup["inherits"]) {
        std::string parent = lower(setup["inherits"].as<std::string>());
        setup.remove("inherits");
        seen.push_back(name);
        layers(dir, parent, seen, out);
    }
    if (fs::exists(car / "model.yaml")) merge(out, read(car / "model.yaml"));
    merge(out, setup);
    if (fs::is_directory(car / "calibration")) {
        std::vector<fs::path> files;
        for (const auto& f : fs::directory_iterator(car / "calibration"))
            if (f.path().extension() == ".yaml") files.push_back(f.path());
        std::sort(files.begin(), files.end());
        for (const auto& f : files) merge(out, read(f));
    }
}

YAML::Node find(const YAML::Node& n, const std::string& key) {
    auto dot = key.find('.');
    std::string head = key.substr(0, dot);
    if (!n.IsMap() || !n[head]) return YAML::Node(YAML::NodeType::Undefined);
    const YAML::Node next = n[head];
    return dot == std::string::npos ? next : find(next, key.substr(dot + 1));
}

}  // namespace

std::string vehicles_dir() {
    try {
        return ament_index_cpp::get_package_share_directory("vehicle_config") + "/vehicles";
    } catch (const std::exception&) {
        throw CarError("vehicle_config is not installed, source the workspace");
    }
}

std::vector<std::string> available(const std::string& dir) {
    fs::path d = dir.empty() ? vehicles_dir() : dir;
    std::vector<std::string> out;
    if (!fs::is_directory(d)) return out;
    for (const auto& e : fs::directory_iterator(d))
        if (e.is_directory() && fs::exists(e.path() / "setup.yaml")) out.push_back(e.path().filename().string());
    std::sort(out.begin(), out.end());
    return out;
}

YAML::Node load_car(const std::string& name_in, const std::string& dir_in) {
    std::string dir = dir_in.empty() ? vehicles_dir() : dir_in;
    const char* env = std::getenv("QUTMS_VEHICLE");
    std::string name = lower(!name_in.empty() ? name_in : env ? env : "");
    if (name.empty()) throw CarError("no vehicle picked, set QUTMS_VEHICLE, one of " + joined(available(dir)));
    YAML::Node car(YAML::NodeType::Map);
    layers(dir, name, {}, car);
    YAML::Node fl = find(car, "hardpoints.front_left.contact_patch"),
               fr = find(car, "hardpoints.front_right.contact_patch");
    YAML::Node rl = find(car, "hardpoints.rear_left.contact_patch"),
               rr = find(car, "hardpoints.rear_right.contact_patch");
    if (fl && fr && rl && rr) {
        auto c = [](const YAML::Node& p, int i) { return p[i].as<double>(); };
        double derived[3] = {0.5 * (c(fl, 0) + c(fr, 0)) - 0.5 * (c(rl, 0) + c(rr, 0)), c(fl, 1) - c(fr, 1),
                             c(rl, 1) - c(rr, 1)};
        const char* keys[3] = {"wheelbase", "track_front", "track_rear"};
        for (int i = 0; i < 3; i++)
            if (!find(car, std::string("geometry.") + keys[i])) car["geometry"][keys[i]] = derived[i];
    }
    car["_name"] = name;
    return car;
}

double num(const YAML::Node& n, const std::string& key, double def) {
    YAML::Node v = find(n, key);
    return v && v.IsScalar() ? v.as<double>() : def;
}

bool flag(const YAML::Node& n, const std::string& key, bool def) {
    YAML::Node v = find(n, key);
    return v && v.IsScalar() ? v.as<bool>() : def;
}

std::string text(const YAML::Node& n, const std::string& key, const std::string& def) {
    YAML::Node v = find(n, key);
    return v && v.IsScalar() ? v.as<std::string>() : def;
}

void table(const YAML::Node& n, const std::string& key, std::vector<double>& xs, std::vector<double>& ys) {
    xs.clear();
    ys.clear();
    YAML::Node v = find(n, key);
    if (!v || !v.IsSequence()) return;
    for (const auto& row : v) {
        xs.push_back(row[0].as<double>());
        ys.push_back(row[1].as<double>());
    }
}

}  // namespace vehicle_dynamics
