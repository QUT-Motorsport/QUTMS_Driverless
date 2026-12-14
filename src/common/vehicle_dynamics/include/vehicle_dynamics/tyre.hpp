// PAC2002 tyre
#pragma once

#include <map>
#include <string>
#include <vector>

namespace vehicle_dynamics {

using TirFile = std::map<std::string, double>;

TirFile read_tir(const std::string& path);

enum class CombinedSlip { Auto, MagicFormula, EllipseSlip, EllipseForce, Independent };
CombinedSlip combined_slip(const std::string& name);

struct TyreSettings {
    double grip_scale = 1.0;
    CombinedSlip method = CombinedSlip::Auto;
    double ellipse_n = 2.0;
    double mu_x_over_mu_y = 0.95, peak_slip_ratio = 0.12;
};

// clang-format off
#define VD_TYRE_LAT(X) \
    X(PCY1) X(PDY1) X(PDY2) X(PDY3) X(PEY1) X(PEY2) X(PEY3) X(PEY4) X(PKY1) X(PKY2) X(PKY3) X(PHY1) X(PHY2) X(PHY3) \
    X(PVY1) X(PVY2) X(PVY3) X(PVY4) X(QBZ1) X(QBZ2) X(QBZ3) X(QBZ4) X(QBZ5) X(QBZ9) X(QBZ10) X(QCZ1) X(QDZ1) X(QDZ2) \
    X(QDZ3) X(QDZ4) X(QDZ6) X(QDZ7) X(QDZ8) X(QDZ9) X(QEZ1) X(QEZ2) X(QEZ3) X(QEZ4) X(QEZ5) \
    X(QHZ1) X(QHZ2) X(QHZ3) X(QHZ4)
#define VD_TYRE_LON(X) \
    X(PCX1) X(PDX1) X(PDX2) X(PDX3) X(PEX1) X(PEX2) X(PEX3) X(PEX4) X(PKX1) X(PKX2) X(PKX3) X(PHX1) X(PHX2) X(PVX1) \
    X(PVX2) X(RBX1) X(RBX2) X(RCX1) X(REX1) X(REX2) X(RHX1)
#define VD_TYRE_COMB_Y(X) \
    X(RBY1) X(RBY2) X(RBY3) X(RCY1) X(REY1) X(REY2) X(RHY1) X(RHY2) X(RVY1) X(RVY2) X(RVY3) X(RVY4) X(RVY5) X(RVY6)
#define VD_TYRE_SCALE_Y(X) X(LCY) X(LMUY) X(LEY) X(LKY) X(LHY) X(LVY) X(LGAY) X(LKYG) X(LTR) X(LRES) X(LYKA) X(LVYKA)
#define VD_TYRE_SCALE_X(X) X(LCX) X(LMUX) X(LEX) X(LKX) X(LHX) X(LVX) X(LXAL)
// clang-format on

class Tyre {
   public:
    Tyre(const TirFile& lat, const TirFile* lon = nullptr, const TyreSettings& s = {});
    static Tyre from_files(const std::string& lat, const std::string& lon = "", const TyreSettings& s = {});

    struct Load {
        double Fz, dfz, Cy, muy, muy0, Dy, ey1, ey2, Kya, By, Shy, Svy;
        double SHt, Bt, Ct, Dt, et1, et2, Br, Dr;
        double Cx, mux, Dx, Bx, SHx, SVx, ex1, Ex;
    };
    Load prepare(double gamma, double Fz) const;
    double fy(const Load& L, double alpha) const;
    double fx(const Load& L, double kappa) const;
    double mz(const Load& L, double alpha, double fy0) const;
    double mu_x(const Load& L) const;

    void combined(double kappa, double alpha, double gamma, double Fz, double& Fx, double& Fy, double& Mz) const;
    void vehicle_forces(bool left, double kappa, double alpha, double camber, double Fz, double& Fx, double& Fy,
                        double& Mz) const;

    double R0, FNOMIN, FNOMINX, vertical_stiffness, vertical_damping;
    double alpha_ref, kappa_ref;
    CombinedSlip method;
    bool has_lon, has_comb_x, has_comb_y;
    int sign_x = 1, sign_c = 1, camber_t = 1;

   private:
    // clang-format off
#define VD_FIELD(k) double k;
    VD_TYRE_LAT(VD_FIELD)
    VD_TYRE_LON(VD_FIELD)
    VD_TYRE_COMB_Y(VD_FIELD)
    VD_TYRE_SCALE_Y(VD_FIELD)
    VD_TYRE_SCALE_X(VD_FIELD)
#undef VD_FIELD
    // clang-format on
    double LFZO, LFZOX, alpha_max, n, grip, fb_mux, fb_peak, fb_cx = 1.6, fb_ex = 0.0, tan_alpha_ref;

    double fx0(const Load& L, double kappa) const;
    double fy0(double alpha, double gamma, double Fz) const { return fy(prepare(gamma, Fz), alpha); }
    void zero_slips(const Load& L, double& a0, double& k0) const;
    void zero_slips(double gamma, double Fz, double& a0, double& k0) const;
    void build_zero_slip_tables();
    static constexpr int kZeroFz = 48, kZeroGamma = 25;
    static constexpr double kZeroGammaMax = 0.2;  // rad
    std::vector<double> a0_table_, k0_table_;
    double zero_fz_max_ = 0;
    double find_alpha_ref() const;
    double find_kappa_ref() const;
};

}  // namespace vehicle_dynamics
