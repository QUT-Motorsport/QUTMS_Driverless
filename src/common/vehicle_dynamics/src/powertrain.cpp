#include "vehicle_dynamics/powertrain.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

#include "vehicle_dynamics/car.hpp"
#include "vehicle_dynamics/math.hpp"

namespace vehicle_dynamics {

namespace {

struct Chain {
    explicit Chain(const YAML::Node& car) {
        auto p = [&](const char* k, double d) { return num(car, std::string("powertrain.") + k, d); };
        nm = std::max(1.0, p("motors", 2));
        kt = p("motor_kt", 2.03252);  // A per N m
        double hot = 1 + p("winding_alpha", 0.00393) * (p("winding_temperature", 100) - 20);
        r_ph = p("winding_resistance", 0.126) * hot;
        poles = p("pole_pairs", 4);
        L = p("phase_inductance", 0.000393);
        psi = poles > 0 ? p("motor_kv", 0.296) * std::sqrt(2.0 / 3.0) / poles : 0.0;
        fw = poles > 0 && L > 0;
        mod = p("modulation_limit", 1.0);
        phases = p("phases", 3);
        inv_loss = p("inverter_loss", 0.02);
        drag_in_solve = flag(car, "powertrain.motor_drag", true);
        table(car, "powertrain.motor_rotation_loss", loss_rpm, loss_w);
        if (loss_rpm.empty()) loss_rpm = {0, 1}, loss_w = {0, 0};
        ns = p("pack.cells_series", 144);
        np = p("pack.cells_parallel", 2);
        cell_r = p("pack.cell_resistance", 0.01);
        table(car, "powertrain.pack.cell_voltage_soc", soc_x, soc_v);
        if (soc_x.empty()) soc_x = {0, 1}, soc_v = {3.6, 4.2};
        std::vector<size_t> order(soc_x.size());
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return soc_x[a] < soc_x[b]; });
        std::vector<double> sx, sv;
        for (size_t i : order) sx.push_back(soc_x[i]), sv.push_back(soc_v[i]);
        soc_x = sx;
        soc_v = sv;
        table(car, "powertrain.motor_torque", tq_rpm, tq_nm);
        rpm_limit = p("rpm_limit", tq_rpm.back());
        max_phase = p("max_phase_current", 0);
        max_power = p("max_motor_power", 0);
        max_dc = p("max_dc_current", 0);
    }

    double curve(double rpm) const { return rpm >= rpm_limit ? 0.0 : lin(rpm, tq_rpm, tq_nm); }

    void motor(double tm, double rpm, double vdc, double& iph, double& pshaft, double& pdc, bool& vlim) const {
        double w = std::abs(rpm) * 2 * PI / 60;
        double pfe = std::max(0.0, lin(std::abs(rpm), loss_rpm, loss_w));
        double R = r_ph, iq = std::sqrt(2) * kt * tm, id = 0;
        vlim = false;
        if (fw && w > 0) {
            double we = poles * w, a = R, b = we * L, wp = we * psi, vmax = mod * vdc / std::sqrt(3);
            double vd0 = -b * iq, vq0 = a * iq + wp;
            if (vd0 * vd0 + vq0 * vq0 > vmax * vmax) {
                double A = a * a + b * b, B = 2 * b * wp;
                double C = b * b * iq * iq + (a * iq + wp) * (a * iq + wp) - vmax * vmax, disc = B * B - 4 * A * C;
                if (disc >= 0) {
                    id = (-B + std::sqrt(disc)) / (2 * A);
                } else {
                    id = -B / (2 * A);
                    vlim = true;
                }
            }
        }
        iph = std::sqrt((id * id + iq * iq) / 2);
        double pcu = phases * iph * iph * R;
        pshaft = tm * w - pfe;
        double pin = tm * w + pcu + (drag_in_solve ? 0 : pfe);
        pdc = pin + inv_loss * std::abs(pin);
    }

    double pack(double p, double soc, bool& capped) const {
        double voc = lin(clamp(soc, 0, 1), soc_x, soc_v);
        double a = ns * np * cell_r, b = -ns * np * voc, pmax = b * b / (4 * a);
        capped = p > pmax;
        double c = std::min(p, pmax);
        double ic = 2 * c / (-b + std::sqrt(std::max(0.0, b * b - 4 * a * c)));
        return ns * (voc - cell_r * ic);
    }

    bool ok(double tm, double rpm, double soc) const {
        double v = ns * lin(soc, soc_x, soc_v), iph = 0, pshaft = 0, pdc = 0;
        bool vlim = false, capped = false;
        for (int it = 0; it < 6; it++) {
            motor(tm, rpm, v, iph, pshaft, pdc, vlim);
            double vt = pack(nm * pdc, soc, capped);
            bool done = std::abs(vt - v) < 0.01;
            v = vt;
            if (done) break;
        }
        if (fw && vlim) return false;
        if (max_phase > 0 && iph > max_phase) return false;
        if (max_power > 0 && pshaft > max_power) return false;
        if (max_dc > 0 && pdc / std::max(1.0, v) > max_dc) return false;
        return !capped;
    }

    double envelope(double rpm, double soc) const {
        double top = curve(rpm);
        if (top <= 0 || ok(top, rpm, soc)) return std::max(top, 0.0);
        double lo = 0, hi = top;
        for (int i = 0; i < 30; i++) {
            double mid = 0.5 * (lo + hi);
            (ok(mid, rpm, soc) ? lo : hi) = mid;
        }
        return lo;
    }

    double nm, kt, r_ph, poles, L, psi, mod, phases, inv_loss, ns, np, cell_r, rpm_limit, max_phase, max_power, max_dc;
    bool fw, drag_in_solve;
    std::vector<double> loss_rpm, loss_w, soc_x, soc_v, tq_rpm, tq_nm;
};

}  // namespace

void torque_envelope(const YAML::Node& car, std::vector<double>& rpm, std::vector<double>& torque, double soc, int n) {
    Chain ch(car);
    if (soc < 0) soc = num(car, "powertrain.envelope_soc", 0.98);
    double top = std::max(1000.0, ch.rpm_limit);
    rpm.resize(n);
    torque.resize(n);
    for (int i = 0; i < n; i++) {
        rpm[i] = top * i / (n - 1);
        torque[i] = ch.envelope(rpm[i], soc);
    }
}

}  // namespace vehicle_dynamics
