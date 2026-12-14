#include "vehicle_dynamics/tyre.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <regex>
#include <stdexcept>
#include <vector>

#include "vehicle_dynamics/math.hpp"

namespace vehicle_dynamics {

namespace {

double get(const TirFile& f, const char* k, double def) {
    auto it = f.find(k);
    return it == f.end() ? def : it->second;
}

double sin2atan(double z) { return 2 * z / (1 + z * z); }
double cosatan(double z) { return 1 / std::sqrt(1 + z * z); }

double left_share(double r, double n) {
    r = std::min(1.0, std::abs(r));
    return std::pow(std::max(0.0, 1 - std::pow(r, n)), 1 / n);
}

}  // namespace

TirFile read_tir(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot read tyre file " + path);
    static const std::regex line_re(R"(^\s*([A-Za-z_][A-Za-z_0-9]*)\s*=\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?))");
    TirFile out;
    std::string raw;
    while (std::getline(in, raw)) {
        auto start = raw.find_first_not_of(" \t\r");
        if (start == std::string::npos) continue;
        char c = raw[start];
        if (c == '!' || c == '$' || c == '[') continue;
        std::smatch m;
        if (std::regex_search(raw, m, line_re)) {
            std::string k = m[1];
            std::transform(k.begin(), k.end(), k.begin(), [](unsigned char ch) { return std::toupper(ch); });
            out[k] = std::stod(m[2]);
        }
    }
    return out;
}

CombinedSlip combined_slip(const std::string& name) {
    if (name == "magic_formula") return CombinedSlip::MagicFormula;
    if (name == "ellipse_slip") return CombinedSlip::EllipseSlip;
    if (name == "ellipse_force") return CombinedSlip::EllipseForce;
    if (name == "independent") return CombinedSlip::Independent;
    return CombinedSlip::Auto;
}

Tyre::Tyre(const TirFile& lat, const TirFile* lon_in, const TyreSettings& s) {
    const TirFile& x = lon_in ? *lon_in : lat;
#define VD_LOAD(k) k = get(lat, #k, 0.0);
    VD_TYRE_LAT(VD_LOAD)
#undef VD_LOAD
#define VD_LOAD(k) k = get(x, #k, 0.0);
    VD_TYRE_LON(VD_LOAD)
#undef VD_LOAD
    const TirFile& y = std::abs(get(lat, "RBY1", 0)) > 1e-9 || std::abs(get(x, "RBY1", 0)) < 1e-9 ? lat : x;
#define VD_LOAD(k) k = get(y, #k, 0.0);
    VD_TYRE_COMB_Y(VD_LOAD)
#undef VD_LOAD
#define VD_LOAD(k) k = get(lat, #k, 1.0);
    VD_TYRE_SCALE_Y(VD_LOAD)
#undef VD_LOAD
#define VD_LOAD(k) k = get(x, #k, 1.0);
    VD_TYRE_SCALE_X(VD_LOAD)
#undef VD_LOAD
    LFZO = get(lat, "LFZO", 1.0);
    LFZOX = get(x, "LFZO", 1.0);
    FNOMIN = get(lat, "FNOMIN", 650.0);
    FNOMINX = get(x, "FNOMIN", FNOMIN);
    R0 = get(lat, "UNLOADED_RADIUS", 0.2042);
    vertical_stiffness = get(lat, "VERTICAL_STIFFNESS", 90000.0);
    vertical_damping = get(lat, "VERTICAL_DAMPING", 100.0);
    double alp = std::max(std::abs(get(lat, "ALPMIN", -rad(15))), std::abs(get(lat, "ALPMAX", rad(15))));
    alpha_max = std::min(std::max(alp, rad(8)), rad(25));

    has_lon = std::abs(PDX1) > 0.2 && std::abs(PCX1) > 0.1 && std::abs(PKX1) > 1e-6;
    has_comb_x = has_lon && std::abs(RBX1) > 1e-9 && std::abs(RCX1) > 1e-9;
    has_comb_y = std::abs(RBY1) > 1e-9 && std::abs(RCY1) > 1e-9;
    method = s.method;
    if (method == CombinedSlip::Auto)
        method = has_lon && has_comb_x && has_comb_y ? CombinedSlip::MagicFormula : CombinedSlip::EllipseSlip;
    else if (method == CombinedSlip::MagicFormula && !has_comb_x && !has_comb_y)
        method = CombinedSlip::EllipseSlip;
    n = std::max(1.0, s.ellipse_n);
    grip = s.grip_scale;
    fb_mux = s.mu_x_over_mu_y;
    fb_peak = s.peak_slip_ratio;

    double h = 1e-3;
    sign_c = sgn(fy0(h, 0, FNOMIN) - fy0(-h, 0, FNOMIN));
    if (sign_c == 0) sign_c = 1;
    double thrust = fy0(0, rad(2), FNOMIN) - fy0(0, 0, FNOMIN);
    camber_t = sgn(thrust) == sign_c || thrust == 0 ? 1 : -1;
    if (has_lon) {
        sign_x = sgn(fx0(prepare(0, FNOMINX), 0.05) - fx0(prepare(0, FNOMINX), -0.05));
        if (sign_x == 0) sign_x = 1;
    }
    alpha_ref = find_alpha_ref();
    kappa_ref = find_kappa_ref();
    tan_alpha_ref = std::tan(alpha_ref);
    if (method == CombinedSlip::EllipseSlip) build_zero_slip_tables();
}

void Tyre::zero_slips(const Load& L, double& a0, double& k0) const {
    a0 = k0 = 0;
    double k = L.Kya;
    if (std::abs(k) >= 1e-6) {
        double a = -fy(L, 0) / k;
        a -= fy(L, a) / k;
        a0 = std::abs(a) < 0.2 ? a : 0.0;
    }
    double h = 1e-4;
    k = (fx(L, h) - fx(L, -h)) / (2 * h);
    if (std::abs(k) >= 1e-6) {
        double xk = -fx(L, 0) / k;
        xk -= fx(L, xk) / k;
        k0 = std::abs(xk) < 0.1 ? xk : 0.0;
    }
}

void Tyre::build_zero_slip_tables() {
    zero_fz_max_ = 4 * std::max(FNOMIN, has_lon ? FNOMINX : 0.0);
    a0_table_.assign(kZeroFz * kZeroGamma, 0.0);
    k0_table_.assign(kZeroFz * kZeroGamma, 0.0);
    for (int ig = 0; ig < kZeroGamma; ig++)
        for (int iz = 0; iz < kZeroFz; iz++) {
            double gamma = -kZeroGammaMax + 2 * kZeroGammaMax * ig / (kZeroGamma - 1);
            double fz = std::max(1.0, zero_fz_max_ * iz / (kZeroFz - 1));
            zero_slips(prepare(gamma, fz), a0_table_[ig * kZeroFz + iz], k0_table_[ig * kZeroFz + iz]);
        }
}

void Tyre::zero_slips(double gamma, double Fz, double& a0, double& k0) const {
    double fz = (Fz / zero_fz_max_) * (kZeroFz - 1),
           g = (gamma + kZeroGammaMax) / (2 * kZeroGammaMax) * (kZeroGamma - 1);
    if (a0_table_.empty() || fz < 0 || fz > kZeroFz - 1 || g < 0 || g > kZeroGamma - 1) {
        zero_slips(prepare(gamma, Fz), a0, k0);
        return;
    }
    int iz = std::min(static_cast<int>(fz), kZeroFz - 2), ig = std::min(static_cast<int>(g), kZeroGamma - 2);
    double tz = fz - iz, tg = g - ig;
    auto at = [&](const std::vector<double>& t) {
        const double* r0 = &t[ig * kZeroFz + iz];
        const double* r1 = r0 + kZeroFz;
        return (r0[0] * (1 - tz) + r0[1] * tz) * (1 - tg) + (r1[0] * (1 - tz) + r1[1] * tz) * tg;
    };
    a0 = at(a0_table_);
    k0 = at(k0_table_);
}

Tyre Tyre::from_files(const std::string& lat, const std::string& lon, const TyreSettings& s) {
    TirFile a = read_tir(lat);
    if (lon.empty()) return Tyre(a, nullptr, s);
    TirFile b = read_tir(lon);
    return Tyre(a, &b, s);
}

Tyre::Load Tyre::prepare(double gamma, double Fz) const {
    Load L{};
    L.Fz = Fz;
    double Fz0 = FNOMIN * LFZO;
    double dfz = (Fz - Fz0) / Fz0;
    L.dfz = dfz;
    L.Cy = PCY1 * LCY;
    L.muy = (PDY1 + PDY2 * dfz) * (1 - PDY3 * gamma * gamma) * LMUY;
    L.muy0 = (PDY1 + PDY2 * dfz) * LMUY;
    L.Dy = L.muy * Fz;
    L.ey1 = PEY1 + PEY2 * dfz;
    L.ey2 = PEY3 + PEY4 * gamma;
    L.Kya = PKY1 * Fz0 * sin2atan(Fz / (PKY2 * Fz0 + 1e-9)) * (1 - PKY3 * std::abs(gamma)) * LKY;
    L.By = L.Kya / (L.Cy * L.Dy + 1e-9);
    L.Shy = (PHY1 + PHY2 * dfz) * LHY + PHY3 * gamma * LKYG;
    L.Svy = Fz * ((PVY1 + PVY2 * dfz) * LVY + (PVY3 + PVY4 * dfz) * gamma * LGAY);
    L.SHt = QHZ1 + QHZ2 * dfz + (QHZ3 + QHZ4 * dfz) * gamma;
    L.Bt = (QBZ1 + QBZ2 * dfz + QBZ3 * dfz * dfz) * (1 + QBZ4 * gamma + QBZ5 * std::abs(gamma));
    L.Ct = QCZ1 * LTR;
    L.Dt = R0 * (Fz / Fz0) * (QDZ1 + QDZ2 * dfz) * (1 + (QDZ3 + QDZ4 * gamma) * gamma) * LTR;
    L.et1 = QEZ1 + QEZ2 * dfz + QEZ3 * dfz * dfz;
    L.et2 = QEZ4 + QEZ5 * gamma;
    L.Br = QBZ9 * LKY / LMUY + QBZ10 * L.By * L.Cy;
    L.Dr = Fz * R0 * ((QDZ6 + QDZ7 * dfz) + (QDZ8 + QDZ9 * dfz) * gamma) * LRES;
    if (has_lon) {
        double Fz0x = FNOMINX * LFZOX;
        double dfzx = (Fz - Fz0x) / Fz0x;
        L.Cx = PCX1 * LCX;
        L.mux = (PDX1 + PDX2 * dfzx) * (1 - PDX3 * gamma * gamma) * LMUX;
        L.Dx = L.mux * Fz;
        double Kx = Fz * (PKX1 + PKX2 * dfzx) * std::exp(PKX3 * dfzx) * LKX;
        L.Bx = Kx / (L.Cx * L.Dx + 1e-9);
        L.SHx = (PHX1 + PHX2 * dfzx) * LHX;
        L.SVx = Fz * (PVX1 + PVX2 * dfzx) * LVX * LMUX;
        L.ex1 = PEX1 + PEX2 * dfzx + PEX3 * dfzx * dfzx;
        L.Ex = 0.0;
    } else {
        L.mux = std::abs(L.muy0) * fb_mux * LMUX;
        L.Dx = L.mux * Fz;
        L.Cx = fb_cx * LCX;
        L.Ex = std::min(fb_ex * LEX, 1.0);
        L.Bx = std::tan(PI / (2 * fb_cx)) / std::max(1e-3, fb_peak) * LKX / LCX;
        L.SHx = L.SVx = L.ex1 = 0.0;
    }
    return L;
}

double Tyre::fy(const Load& L, double alpha) const {
    double Ey = std::min(1.0, L.ey1 * (1 - L.ey2 * sgn(alpha)) * LEY);
    double Ba = L.By * (alpha + L.Shy);
    return L.Dy * std::sin(L.Cy * std::atan(Ba - Ey * (Ba - std::atan(Ba)))) + L.Svy;
}

double Tyre::fx0(const Load& L, double kappa) const {
    if (has_lon) {
        double kx = kappa + L.SHx;
        double Ex = std::min(1.0, L.ex1 * (1 - PEX4 * sgn(kx)) * LEX);
        double b = L.Bx * kx;
        return L.Dx * std::sin(L.Cx * std::atan(b - Ex * (b - std::atan(b)))) + L.SVx;
    }
    double b = L.Bx * kappa;
    return L.Dx * std::sin(L.Cx * std::atan(b - L.Ex * (b - std::atan(b))));
}

double Tyre::fx(const Load& L, double kappa) const { return sign_x > 0 ? fx0(L, kappa) : -fx0(L, -kappa); }

double Tyre::mz(const Load& L, double alpha, double f) const {
    double at = alpha + L.SHt;
    double Et = std::min(1.0, L.et1 * (1 + L.et2 * (2 / PI) * std::atan(L.Bt * L.Ct * at)));
    double trail =
        L.Dt * std::cos(L.Ct * std::atan(L.Bt * at - Et * (L.Bt * at - std::atan(L.Bt * at)))) * std::cos(alpha);
    return -trail * f + L.Dr * cosatan(L.Br * (alpha + L.Shy));
}

double Tyre::mu_x(const Load& L) const { return has_lon ? std::abs(L.mux) : std::abs(L.muy0) * fb_mux * LMUX; }

double Tyre::find_alpha_ref() const {
    const int steps = 250;
    Load L = prepare(0, FNOMIN);
    std::vector<double> f(steps);
    for (int i = 1; i <= steps; i++) {
        double a = alpha_max * i / steps;
        f[i - 1] = 0.5 * (std::abs(fy(L, a)) + std::abs(fy(L, -a)));
    }
    double best = *std::max_element(f.begin(), f.end());
    for (int i = 1; i <= steps; i++)
        if (f[i - 1] >= 0.99 * best) return alpha_max * i / steps;
    return alpha_max;
}

double Tyre::find_kappa_ref() const {
    double fxn = has_lon ? FNOMINX : FNOMIN;
    Load Lx = prepare(0, fxn), Ly = prepare(0, FNOMIN);
    double h = 1e-4;
    double kx = std::abs((fx(Lx, h) - fx(Lx, -h)) / (2 * h));
    double ky = std::abs(Ly.Kya);
    double dx = mu_x(Lx) * fxn, dy = std::abs(Ly.muy) * FNOMIN;
    double k = kx > 1e-6 && ky > 1e-6 && dy > 1e-6 ? std::tan(alpha_ref) * (dx / kx) / (dy / ky) : 0.12;
    return clamp(k, 0.02, 0.5);
}

void Tyre::combined(double kappa, double alpha, double gamma, double Fz, double& Fx, double& Fy, double& Mz) const {
    Fx = Fy = Mz = 0.0;
    if (Fz <= 0) return;
    Load L = prepare(gamma, Fz);
    const double g = grip;
    if (method == CombinedSlip::Independent) {
        double f0 = fy(L, alpha);
        Fx = fx(L, kappa) * g;
        Fy = f0 * g;
        Mz = mz(L, alpha, f0) * g;
        return;
    }
    if (method == CombinedSlip::EllipseForce) {
        double fxp = fx(L, kappa), f0 = fy(L, alpha);
        double dx = std::max(1e-6, mu_x(L) * Fz), dy = std::max(1e-6, std::abs(L.muy) * Fz);
        double r = std::pow(std::pow(std::abs(fxp) / dx, n) + std::pow(std::abs(f0) / dy, n), 1 / n);
        double sc = r > 1 ? 1 / r : 1;
        Fx = fxp * sc * g;
        Fy = f0 * sc * g;
        Mz = mz(L, alpha, f0) * g * sc;
        return;
    }
    if (method == CombinedSlip::MagicFormula) {
        double fxp = fx(L, kappa), f0 = fy(L, alpha), fxc, fyc, mzf;
        double kf = sign_x * kappa;
        if (has_comb_x) {
            double dfzx = (Fz - FNOMINX * LFZOX) / (FNOMINX * LFZOX);
            double Bxa = RBX1 * cosatan(RBX2 * kf) * LXAL;
            double Cxa = RCX1, Exa = std::min(1.0, REX1 + REX2 * dfzx), SHxa = RHX1;
            double a = alpha + SHxa;
            double Gxa = std::cos(Cxa * std::atan(Bxa * a - Exa * (Bxa * a - std::atan(Bxa * a)))) /
                         std::cos(Cxa * std::atan(Bxa * SHxa - Exa * (Bxa * SHxa - std::atan(Bxa * SHxa))));
            fxc = std::max(0.0, Gxa) * fxp;
        } else {
            fxc = fxp * left_share(f0 / std::max(1e-6, std::abs(L.muy) * Fz), n);
        }
        if (has_comb_y) {
            double dfz = L.dfz;
            double Byk = RBY1 * cosatan(RBY2 * (alpha - RBY3)) * LYKA;
            double Cyk = RCY1, Eyk = std::min(1.0, REY1 + REY2 * dfz), SHyk = RHY1 + RHY2 * dfz;
            double ks = kf + SHyk;
            double Gyk = std::cos(Cyk * std::atan(Byk * ks - Eyk * (Byk * ks - std::atan(Byk * ks)))) /
                         std::cos(Cyk * std::atan(Byk * SHyk - Eyk * (Byk * SHyk - std::atan(Byk * SHyk))));
            double DVyk = L.muy * Fz * (RVY1 + RVY2 * dfz + RVY3 * gamma) * cosatan(RVY4 * alpha);
            double SVyk = DVyk * std::sin(RVY5 * std::atan(RVY6 * kf)) * LVYKA;
            fyc = std::max(0.0, Gyk) * f0 + SVyk;
            mzf = std::abs(Gyk);
        } else {
            double lf = left_share(fxc / std::max(1e-6, mu_x(L) * Fz), n);
            fyc = f0 * lf;
            mzf = lf;
        }
        Fx = fxc * g;
        Fy = fyc * g;
        Mz = mz(L, alpha, f0) * g * mzf;
        return;
    }
    double a0, k0;
    zero_slips(gamma, Fz, a0, k0);
    double kp = kappa_ref;
    double ks = kappa - k0, as = alpha - a0;
    double sx = std::abs(ks) / kp, sy = std::abs(std::tan(as)) / tan_alpha_ref;
    if (sx < 1e-12 || sy < 1e-12) {
        double f0 = fy(L, alpha);
        Fx = fx(L, kappa) * g;
        Fy = f0 * g;
        Mz = mz(L, alpha, f0) * g;
        return;
    }
    double rho = n == 2 ? std::sqrt(sx * sx + sy * sy) : std::pow(std::pow(sx, n) + std::pow(sy, n), 1 / n);
    double k_eq = k0 + sgn(ks) * rho * kp;
    double a_eq = a0 + sgn(as) * std::atan(rho * tan_alpha_ref);
    double wx = sx / rho, wy = sy / rho;
    double fy_eq = fy(L, a_eq);
    Fx = fx(L, k_eq) * wx * g;
    Fy = fy_eq * wy * g;
    Mz = mz(L, a_eq, fy_eq) * g * wy;
}

void Tyre::vehicle_forces(bool left, double kappa, double alpha, double camber, double Fz, double& Fx, double& Fy,
                          double& Mz) const {
    double a = left ? -alpha : alpha;
    combined(kappa, a, -camber_t * camber, Fz, Fx, Fy, Mz);
    Fy *= sign_c;
    Mz *= sign_c;
    if (left) {
        Fy = -Fy;
        Mz = -Mz;
    }
}

}  // namespace vehicle_dynamics
