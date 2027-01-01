// Port of tank_drivetrain_sound/dtsound (chain.py, sequence.py, gears.py,
// friction.py, events.py, modal.py, render.sources). See drivetrain.hpp.
#include "tanksnd/drivetrain.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace tanksnd {
namespace dt {

static const char* REC_NAMES[NREC] = {
    "w0", "w1", "w2", "w3", "w4", "w5", "w6", "vx", "wpsi",
    "th0", "th2", "th3", "th4", "th5", "th6",
    "T_eng", "T_mc", "slip_mc", "N_mc", "T_dog", "dog_phi",
    "T_hL", "T_hR", "T_bL", "T_bR", "N_bL", "N_bR",
    "T_st0", "T_st1", "T_st2", "T_st3", "N_st0", "N_st1", "N_st2", "N_st3",
    "slip_st0", "slip_st1", "slip_st2", "slip_st3",
    "T_sync", "ratchet", "engage", "x", "psi", "F_L", "F_R", "a2", "dog_on", "ratio",
    "T_ps", "hgapL", "hgapR"};
const char* recName(int r) { return (r >= 0 && r < NREC) ? REC_NAMES[r] : "?"; }

static const char* EV_NAMES[int(Ev::COUNT)] = {
    "lever_start", "reverse_lever_start", "lever_detent", "lever_end", "valve_open", "valve_close",
    "clutch_released", "clutch_bite", "dog_out", "synchro_start", "synchro_end", "ratchet", "steer_valve",
    "sleeve_slide", "dog_engage"};
const char* evName(Ev e) { return EV_NAMES[int(e)]; }

// ============================================================== parameters
void DrivetrainParams::load(const Json& j) {
    root = j;
    const Json& ch = j["chain"];
    auto pa = ch["params"].numArray();
    if (pa.size() != NPAR) throw std::runtime_error("drivetrain.json: params size");
    // check that the enum order is the Python order
    for (auto& kv : ch["param_index"].items()) {
        static const char* names[NPAR] = {
            "K_JE", "K_J1", "K_J2", "K_J3", "K_J4", "K_JS", "K_KPS", "K_CPS", "K_KH", "K_CH", "K_IBS", "K_IFD", "K_IB", "K_IC",
            "K_RS", "K_KT", "K_CT", "K_M", "K_IZ", "K_BH", "K_LC", "K_MURR", "K_MUT",
            "K_MC_R", "K_MC_N", "K_MC_MUK", "K_MC_MUS", "K_MC_VS", "K_MC_SL", "K_MC_NMAX", "K_SIG0",
            "K_ST_MUK", "K_ST_MUS", "K_ST_VS", "K_ST_SL", "K_ST_CAP", "K_ST_DRUM", "K_ST_R", "K_DDRAG",
            "K_BR_MUK", "K_BR_MUS", "K_BR_VS", "K_BR_SL", "K_BR_R", "K_BR_N", "K_BR_NMAX", "K_BR_SE",
            "K_DOGK", "K_DOGC", "K_DOGB", "K_DOGSLIP", "K_DOGN", "K_SYNC_CAP", "K_SYNC_ACC",
            "K_EFRIC", "K_EFRIC_RPM", "K_P6", "K_P6F", "K_P12", "K_CYLV", "K_IDLE", "K_GOV", "K_CHURN",
            "K_CARDAN", "K_HBL", "K_HGAP_C", "K_AUX_FAN", "K_AUX_GEN_P", "K_AUX_GEN_CUT", "K_AUX_GEN_NL"};
        int idx = int(kv.second.num());
        if (idx < 0 || idx >= NPAR || kv.first != names[idx])
            throw std::runtime_error("drivetrain.json: parameter order differs from chain.py: " + kv.first);
    }
    for (int i = 0; i < NPAR; ++i) pBase[i] = pa[i];
    for (int a = -4; a <= 8; ++a) if (a != 0) J2[at(a)] = ch["J2"][std::to_string(a)].num();
    J2[at(0)] = J2[at(1)];                   // no arrangement 0
    if (ch.has("aux_fan_k_by_stage")) {
        auto kf = ch["aux_fan_k_by_stage"].numArray();
        if (kf.size() != 2) throw std::runtime_error("drivetrain.json: aux_fan_k_by_stage size");
        auxFanK[0] = kf[0]; auxFanK[1] = kf[1];
        auxFanStageDefault = ch.has("aux_fan_stage_default") && int(ch["aux_fan_stage_default"].num()) == 2 ? 2 : 1;
    } else {                                 // older bake: only the default stage is known
        auxFanStageDefault = 1;
        auxFanK[0] = pBase[K_AUX_FAN]; auxFanK[1] = pBase[K_AUX_FAN] * 3.375;   // (1.5 / 1)^3, fan power ~ n^3
    }
    const Json& fc = ch["aux_fan_clutch"];
    auxFans.init(fc["j_side"].num(), fc["capacity"].num(), fc["ramp"].num(), fc["k_aero"].num(), fc["coast_torque"].num(), fc["w_full"].num());
    auto fr = fc["ratio_by_stage"].numArray();
    if (fr.size() != 2) throw std::runtime_error("drivetrain.json: aux_fan_clutch");
    auxFanRatio[0] = fr[0]; auxFanRatio[1] = fr[1];
    auxFanEfficiency = fc["efficiency"].num();
    tqRpm = ch["torque_curve_rpm"].numArray();
    tqNm = ch["torque_curve_nm"].numArray();
    auto rc = ch["rng_cyl"].numArray();
    for (int i = 0; i < 12; ++i) rngCyl[i] = rc[i];
    const Json& gs = j["gearsets"];
    for (int g = -4; g <= 8; ++g) ratio[at(g)] = gs["ratio"][std::to_string(g)].num();
    const Json& sh = j["shift"];
    leverTime = sh["lever_time"].num(); valveDelay = sh["valve_delay"].num();
    releaseTime = sh["clutch_release_time"].num(); dogOutTime = sh["dog_out_time"].num();
    syncTimeout = sh["synchro_timeout"].num(); dogInTime = sh["dog_in_time"].num();
    biteTime = sh["clutch_bite_time"].num(); engageTime = sh["clutch_engage_time"].num();
    biteFraction = sh["bite_fraction"].num();
    feederOpening = sh["gas_feeder_opening"].num(); feederTime = sh["gas_feeder_time"].num();
    reverseLeverTime = sh["reverse_lever_time"].num(); steerFill = sh["steer_fill_time"].num();
    v1Rpm.clear(); v1LoadGrid.clear(); v1Nm.clear();
    if (j.has("v1_torque")) {
        const Json& v = j["v1_torque"];
        v1Rpm = v["rpm"].numArray();
        v1LoadGrid = v["load"].numArray();
        for (size_t i = 0; i < v["nm"].size(); ++i) v1Nm.push_back(v["nm"][i].numArray());
        if (v1Rpm.size() < 2 || v1LoadGrid.size() < 2 || v1Nm.size() != v1Rpm.size())
            throw std::runtime_error("drivetrain.json: v1_torque table");
    }
}

// v1entry.engine._curves: torque-vs-load row at rpm (blend of the two neighbouring rows)
static inline void v1Row(const DrivetrainParams& P, double rpm, int& i, double& a) {
    const double r0 = P.v1Rpm.front(), dr = P.v1Rpm[1] - P.v1Rpm[0];
    rpm = std::min(std::max(rpm, r0), P.v1Rpm.back());
    double fi = (rpm - r0) / dr;
    i = std::min(int(fi), int(P.v1Rpm.size()) - 2);
    a = fi - i;
}

double DrivetrainParams::v1TorqueAt(double rpm, double load) const {
    if (!hasV1()) return 0.0;
    int i; double a; v1Row(*this, rpm, i, a);
    const int nl = int(v1LoadGrid.size());
    double x = std::min(std::max(load, 0.0), 1.0) * (nl - 1);
    int jj = std::min(int(x), nl - 2);
    double f = x - jj;
    double c0 = (1 - a) * v1Nm[size_t(i)][size_t(jj)] + a * v1Nm[size_t(i) + 1][size_t(jj)];
    double c1 = (1 - a) * v1Nm[size_t(i)][size_t(jj) + 1] + a * v1Nm[size_t(i) + 1][size_t(jj) + 1];
    return (1 - f) * c0 + f * c1;
}

double DrivetrainParams::v1LoadFromTorque(double rpm, double T) const {
    if (!hasV1()) return 0.0;
    int i; double a; v1Row(*this, rpm, i, a);
    const int nl = int(v1LoadGrid.size());
    const auto& r0 = v1Nm[size_t(i)]; const auto& r1 = v1Nm[size_t(i) + 1];
    auto c = [&](int q) { return (1 - a) * r0[size_t(q)] + a * r1[size_t(q)]; };
    int k = 0;
    for (int q = 0; q < nl; ++q) if (c(q) < T) ++k;          // first grid load with torque >= T
    k = std::min(std::max(k, 1), nl - 1);
    double t0 = c(k - 1), t1 = c(k);
    double f = std::min(std::max((T - t0) / std::max(t1 - t0, 1e-9), 0.0), 1.0);
    double out = v1LoadGrid[size_t(k) - 1] + f * (v1LoadGrid[size_t(k)] - v1LoadGrid[size_t(k) - 1]);
    return std::min(std::max(out, 0.0), 1.0);
}

// ============================================================== chain
static inline double interpTq(double x, const std::vector<double>& xp, const std::vector<double>& fp) {
    if (x <= xp[0]) return x > 0 ? fp[0] * x / xp[0] : 0.0;
    for (size_t i = 1; i < xp.size(); ++i)
        if (x <= xp[i]) {
            double t = (x - xp[i - 1]) / (xp[i] - xp[i - 1]);
            return fp[i - 1] + t * (fp[i] - fp[i - 1]);
        }
    return fp.back();
}

// Exact exponential update of the LuGre bristle (chain._lugre).
static inline double lugre(double& z, double v, double g, double sig0, double dt) {
    if (g < 1e-3) { z = 0.0; return 0.0; }
    double zss = v >= 0 ? g / sig0 : -g / sig0;
    double rate = sig0 * std::fabs(v) / g;
    double zn = zss + (z - zss) * std::exp(-rate * dt);
    double zmax = g / sig0;
    if (zn > zmax) zn = zmax;
    else if (zn < -zmax) zn = -zmax;
    double dz = (zn - z) / dt;
    double q = v / 0.5;
    double sig1 = 2.0 * std::sqrt(sig0 * 0.3) * std::exp(-(q * q));
    z = zn;
    return sig0 * zn + sig1 * dz;
}

static inline double deadzone(double phi, double dphi, double b, double k, double c, double cgap) {
    if (phi > b) return k * (phi - b) + c * dphi;
    if (phi < -b) return k * (phi + b) + c * dphi;
    return cgap * dphi;
}

static inline double muCurve(double vsurf, double muk, double mus, double vs, double slope) {
    double a = std::fabs(vsurf), q = a / vs;
    return muk + (mus - muk) * std::exp(-(q * q)) + slope * a;
}

void DrivetrainChain::init(const DrivetrainParams& P, double rpm0, int arr) {
    P_ = &P;
    arr_ = arr;
    p = P.pBase;
    p[K_J2] = P.J2[DrivetrainParams::at(arr)];
    follow_ = false;
    fanStage_ = P.auxFanStageDefault;
    fansIn_ = true;
    fans_ = P.auxFans;
    std::fill(st, st + NSTATE, 0.0);
    st[S_OM + 0] = rpm0 * 2 * PI / 60;
    st[S_OM + 1] = st[S_OM + 0];
    st[S_OM + 2] = st[S_OM + 0];
}

void DrivetrainChain::setArrangement(int arr) {
    if (arr == arr_) return;
    p[K_J2] = P_->J2[DrivetrainParams::at(arr)];      // only the inertia changes (as chain.Chain.set_arrangement)
    arr_ = arr;
}

void DrivetrainChain::setFanStage(int stage) {
    stage = stage == 2 ? 2 : 1;
    p[K_AUX_FAN] = P_->auxFanK[stage - 1];
    fanStage_ = stage;
}

double DrivetrainChain::fanLoad() const {
    const double w = st[S_OM];
    if (w <= 1.0) return 0.0;
    return fans_.taken ? p[K_AUX_FAN] * w * w : 2.0 * fans_.torque * P_->auxFanRatio[fanStage_ - 1] / P_->auxFanEfficiency;
}

void DrivetrainChain::follow(double crank, double left, double right, bool atOnce, bool clutchIn) {
    const double rs = p[K_RS], bh = p[K_BH];
    fTo_[0] = crank;
    fTo_[1] = rs * (left + right) / 2;
    fTo_[2] = rs * (right - left) / (2 * bh);
    double* om = st + S_OM;
    if (atOnce) {
        const double wasIn = om[2], ifd = p[K_IFD], side = (left + right) / 2 * ifd;
        om[0] = om[1] = crank;
        om[3] = side * p[K_IBS];
        om[4] = (left - right) / 2 * ifd;
        om[5] = left; om[6] = right; om[7] = fTo_[1]; om[8] = fTo_[2];
        om[2] = st[S_DOGON] > 0.5 ? om[3] * st[S_DOGRATIO] : clutchIn ? crank : wasIn;      // in neutral the clutch turns the input shaft
        for (int z = S_ZMC; z <= S_ZBR; ++z) st[z] = 0.0;
        st[S_IDLEI] = 0.0;
        // no wind-up left in the shafts and tracks: it would let go with a bang
        double* th = st + S_TH;
        th[1] = th[0] - p[K_CARDAN] * std::sin(2.0 * th[0]);
        th[5] = (th[3] / p[K_IBS] + th[4]) / ifd;
        th[6] = (th[3] / p[K_IBS] - th[4]) / ifd;
        th[7] = rs * (th[5] + th[6]) / 2;
        th[8] = rs * (th[6] - th[5]) / (2 * bh);
    }
    if (atOnce || !follow_) { fNow_[0] = om[0]; fNow_[1] = om[7]; fNow_[2] = om[8]; }
    follow_ = true;
}

void DrivetrainChain::mirror() {
    // output shaft, difference shaft, sprockets, hull: angles (they hold the wind-up) and speeds
    for (int d = 3; d < 9; ++d) { st[S_TH + d] = -st[S_TH + d]; st[S_OM + d] = -st[S_OM + d]; }
    for (int z = S_ZST; z <= S_ZBR; ++z) st[z] = -st[z];
}

static const double WIND_TIME = 0.1;      // s, how fast the shafts take over the load from the pull on the crank (follow)

void DrivetrainChain::run(const double* c0, const double* c1, int n, ChainRecord& rec) {
    const double dt = 1.0 / 48000.0;
    const double TWO_PI = 2 * PI;
    double* th = st + S_TH;
    double* om = st + S_OM;
    const double ibs = p[K_IBS], ifd = p[K_IFD], rs = p[K_RS], bh = p[K_BH];
    double J[9] = {p[K_JE], p[K_J1], p[K_J2], p[K_J3], p[K_J4], p[K_JS], p[K_JS], p[K_M], p[K_IZ]};
    double T[9];
    const double sig0 = p[K_SIG0];
    const auto& rc = P_->rngCyl;
    const double fanRatio = P_->auxFanRatio[fanStage_ - 1], fansIn = fansIn_ ? 1.0 : 0.0;
    rec.n = n;
    for (int k = 0; k < n; ++k) {
        double f = (k + 0.5) / n;
        double thr = c0[C_THR] + f * (c1[C_THR] - c0[C_THR]);
        double mcf = c0[C_MC] + f * (c1[C_MC] - c0[C_MC]);
        for (int d = 0; d < 9; ++d) T[d] = 0.0;
        // ---- engine stand-in (replace by v1's crank torque)
        double rpm = om[0] * 60.0 / TWO_PI;
        double err = (p[K_IDLE] - rpm) / p[K_IDLE];
        st[S_IDLEI] += err * dt * 3.0;
        if (st[S_IDLEI] < 0) st[S_IDLEI] = 0.0;
        if (st[S_IDLEI] > 0.5) st[S_IDLEI] = 0.5;
        double idle_thr = 1.2 * err + st[S_IDLEI];
        if (idle_thr < 0) idle_thr = 0.0;
        double thr_eff = thr > idle_thr ? thr : idle_thr;
        double gov = 1.0 - (rpm - p[K_GOV]) / 200.0;
        if (gov < 0) gov = 0.0;
        if (gov < thr_eff) thr_eff = gov;
        if (follow_) { thr_eff = thr; st[S_IDLEI] = 0.0; }        // the host's engine has its own
        double T_full = interpTq(rpm, P_->tqRpm, P_->tqNm);
        double fric = (p[K_EFRIC] + p[K_EFRIC_RPM] * std::fabs(rpm)) * std::tanh(om[0] / 2.0);
        double T_ind = thr_eff * (T_full + p[K_EFRIC] + p[K_EFRIC_RPM] * rpm);
        if (rpm < 80) T_ind = thr_eff < 0.01 ? 0.0 : T_ind;
        double a6 = p[K_P6] * T_ind + p[K_P6F] * std::min(1.0, rpm / 300.0);
        double a12 = p[K_P12] * (p[K_P6] * T_ind + p[K_P6F]);
        double ph = th[0];
        double cyl = 0.0;
        for (int h = 1; h < 6; ++h) cyl += rc[h] * std::cos(0.5 * h * ph + rc[h + 6]);
        double T_eng = T_ind * (1.0 + p[K_CYLV] * cyl) + a6 * std::cos(6 * ph) + a12 * std::cos(12 * ph + 0.7) - fric;
        // ---- auxiliary load (2026-12-18, 本拠レビュー v3; chain.py, tank_aux_sound/auxsound/load.py):
        // cooling fans Kf w|w| (stage 1) and the generator P/w with the regulator relay
        // (cut-in rpm, opens below 0.9 x cut-in; no-load torque while open). T_eng stays the
        // engine's own net torque, so the v1 load seen through T_eng includes the auxiliaries.
        if (st[S_GENON] < 0.5) { if (rpm > p[K_AUX_GEN_CUT]) st[S_GENON] = 1.0; }
        else if (rpm < 0.9 * p[K_AUX_GEN_CUT]) st[S_GENON] = 0.0;
        double T_aux = 0.0;
        if (om[0] > 1.0) {
            T_aux = fanLoad();
            T_aux += st[S_GENON] > 0.5 ? p[K_AUX_GEN_P] / om[0] : p[K_AUX_GEN_NL];
        }
        T[0] += T_eng - T_aux;
        // ---- drawn to the host's crank speed (15 ms with the clutch open)
        double ahead = 0.0;
        if (follow_) {
            ahead = om[0] - (fNow_[0] + (k + 1.0) / n * (fTo_[0] - fNow_[0]));
            T[0] -= J[0] / 0.015 * ahead;
        }
        // ---- propeller shaft (engine -> gearbox input, 2 universal joints, 2026-12-17)
        // residual 2nd-order Cardan error: the rear end lags by eps = A sin(2 th0)
        double eps = p[K_CARDAN] * std::sin(2.0 * th[0]);
        double deps = p[K_CARDAN] * 2.0 * std::cos(2.0 * th[0]) * om[0];
        double T_ps = p[K_KPS] * (th[0] - eps - th[1]) + p[K_CPS] * (om[0] - deps - om[1]);
        T[0] -= T_ps;
        T[1] += T_ps;
        // ---- main clutch at the OLVAR input (D 656/21 p.45)
        double v = om[1] - om[2];
        double N_mc = mcf * p[K_MC_NMAX];
        double g = N_mc * p[K_MC_R] * p[K_MC_N] * muCurve(v * p[K_MC_R], p[K_MC_MUK], p[K_MC_MUS], p[K_MC_VS], p[K_MC_SL]);
        double T_mc = lugre(st[S_ZMC], v, g, sig0, dt);
        T[1] -= T_mc;
        T[2] += T_mc;
        T[2] -= p[K_CHURN] * om[2] * std::sqrt(std::fabs(om[2]));
        // bearings and loose gears hold the free shafts when the engine is off (API 9; 4 gears x loose_gear_drag);
        // the oil alone would let them run on for half a minute
        if (follow_) T[2] -= 12.0 * std::tanh(om[2]);
        // ---- central synchro
        double sync = c1[C_SYNC];
        double T_sync = 0.0;
        if (sync < -0.5) {
            T_sync = -p[K_SYNC_CAP] * std::tanh(om[2] / 1.0);
        } else if (sync > 0.5) {
            double vs_ = om[1] * p[K_SYNC_ACC] - om[2];   // accelerator driven from DOF 1 (p.46)
            T_sync = p[K_SYNC_CAP] * std::tanh(vs_ / 1.0);
            T[1] -= T_sync * p[K_SYNC_ACC];
        }
        T[2] += T_sync;
        // ---- dog clutch
        double ratchet = 0.0, engage = 0.0, T_dog = 0.0, phi = 0.0;
        double req = c1[C_DOGREQ];
        if (st[S_DOGON] > 0.5) {
            double r = st[S_DOGRATIO];
            phi = th[2] / r - th[3] - st[S_DOGPHI0];
            double dphi = om[2] / r - om[3];
            double b = p[K_DOGB];
            // the claws push, they do not pull
            if (phi > b) T_dog = std::max(p[K_DOGK] * (phi - b) + p[K_DOGC] * dphi, 0.0);
            else if (phi < -b) T_dog = std::min(p[K_DOGK] * (phi + b) + p[K_DOGC] * dphi, 0.0);
            if (c1[C_DOGREL] > 0.5 && std::fabs(T_dog) < 400.0) st[S_DOGON] = 0.0;
            T[3] += T_dog;
            T[2] -= T_dog / r;
        } else if (req != 0.0) {
            double r = req;
            double dw = om[2] / r - om[3];
            if (std::fabs(dw) < p[K_DOGSLIP]) {
                st[S_DOGON] = 1.0;
                st[S_DOGRATIO] = r;
                double sgn = dw >= 0 ? 1.0 : -1.0;
                st[S_DOGPHI0] = th[2] / r - th[3] - sgn * p[K_DOGB];
                engage = std::fabs(dw) + 0.05;
                st[S_RATCH] = 0.0;
            } else {
                st[S_RATCH] += std::fabs(dw) * dt * p[K_DOGN] / TWO_PI;
                if (st[S_RATCH] >= 1.0) {
                    st[S_RATCH] -= 1.0;
                    ratchet = std::fabs(dw);
                }
            }
        }
        // ---- steering clutches
        double T_st[4], N_st[4], slip_st[4];
        for (int jj = 0; jj < 4; ++jj) {
            double fr = c0[C_ST0 + jj] + f * (c1[C_ST0 + jj] - c0[C_ST0 + jj]);
            double i_x = jj < 2 ? p[K_IB] : p[K_IC];
            double sgn = (jj % 2) == 0 ? 1.0 : -1.0;
            double vj = sgn * om[1] / i_x - om[4];      // driven by the engine side of the main clutch
            slip_st[jj] = vj;
            N_st[jj] = fr;
            double gj = fr * p[K_ST_CAP] * muCurve(vj * p[K_ST_DRUM] * p[K_ST_R], p[K_ST_MUK], p[K_ST_MUS], p[K_ST_VS], p[K_ST_SL]) / p[K_ST_MUK];
            T_st[jj] = lugre(st[S_ZST + jj], vj, gj, sig0 * 20, dt);
            T[4] += T_st[jj];
            T[1] -= sgn * T_st[jj] / i_x;
        }
        T[4] -= p[K_DDRAG] * om[4];
        // ---- half shafts / final drive compliance
        double phL = th[3] / ibs + th[4] - th[5] * ifd;
        double phR = th[3] / ibs - th[4] - th[6] * ifd;
        // barrel gear couplings (p.112): backlash dead zone, grease drag inside it
        double dpL = om[3] / ibs + om[4] - om[5] * ifd;
        double dpR = om[3] / ibs - om[4] - om[6] * ifd;
        double T_hL = deadzone(phL, dpL, p[K_HBL], p[K_KH], p[K_CH], p[K_HGAP_C]);
        double T_hR = deadzone(phR, dpR, p[K_HBL], p[K_KH], p[K_CH], p[K_HGAP_C]);
        T[3] -= (T_hL + T_hR) / ibs;
        T[4] -= T_hL - T_hR;
        T[5] += T_hL * ifd;
        T[6] += T_hR * ifd;
        // ---- brakes
        double brl = c0[C_BRL] + f * (c1[C_BRL] - c0[C_BRL]);
        double brr = c0[C_BRR] + f * (c1[C_BRR] - c0[C_BRR]);
        double vL = om[5] * ifd, vR = om[6] * ifd;
        double gL = brl * p[K_BR_NMAX] * p[K_BR_SE] * p[K_BR_R] * p[K_BR_N] * muCurve(vL * p[K_BR_R], p[K_BR_MUK], p[K_BR_MUS], p[K_BR_VS], p[K_BR_SL]);
        double gR = brr * p[K_BR_NMAX] * p[K_BR_SE] * p[K_BR_R] * p[K_BR_N] * muCurve(vR * p[K_BR_R], p[K_BR_MUK], p[K_BR_MUS], p[K_BR_VS], p[K_BR_SL]);
        double T_bL = lugre(st[S_ZBL], vL, gL, sig0 * 10, dt);
        double T_bR = lugre(st[S_ZBR], vR, gR, sig0 * 10, dt);
        T[5] -= T_bL * ifd;
        T[6] -= T_bR * ifd;
        // ---- tracks and hull
        double sL = rs * th[5] - (th[7] - bh * th[8]);
        double sR = rs * th[6] - (th[7] + bh * th[8]);
        double F_L = p[K_KT] * sL + p[K_CT] * (rs * om[5] - (om[7] - bh * om[8]));
        double F_R = p[K_KT] * sR + p[K_CT] * (rs * om[6] - (om[7] + bh * om[8]));
        T[5] -= F_L * rs;
        T[6] -= F_R * rs;
        T[7] += F_L + F_R;
        T[8] += bh * (F_R - F_L);
        T[7] -= p[K_MURR] * p[K_M] * 9.81 * std::tanh(om[7] / 0.05);
        T[8] -= p[K_MUT] * p[K_M] * 9.81 * p[K_LC] / 4 * std::tanh(om[8] / 0.01);
        // ---- integrate (semi-implicit Euler)
        double a2 = T[2] / J[2];
        for (int d = 0; d < 9; ++d) {
            om[d] += dt * T[d] / J[d];
            if (follow_ && d >= 7) om[d] = fNow_[d - 6] + (k + 1.0) / n * (fTo_[d - 6] - fNow_[d - 6]);
            th[d] += dt * om[d];
        }
        fans_.step(om[0] * fanRatio, fansIn);
        // ---- the host's shafts are rigid and carry the load at once. Here it has to wind them up, and that pull on
        // the crank would carry it meanwhile (over a second in the low gears): the track end gives way instead
        if (follow_ && st[S_DOGON] > 0.5 && std::fabs(v) < 1.0) {
            const double all = std::fabs(st[S_DOGRATIO]) * ibs * ifd;                  // engine over sprockets
            const double soft = 1 / (p[K_KH] * ifd * ifd) + 1 / (p[K_KT] * rs * rs) + 2 / (p[K_DOGK] * ibs * ibs * ifd * ifd);  // one side, at the sprocket
            const double wind = J[0] / 0.015 * ahead * all * soft / 2;                 // rad at the sprockets
            th[7] -= dt / WIND_TIME * rs * wind * (st[S_DOGRATIO] > 0 ? 1 : -1);
        }
        // ---- record
        auto& R = rec.v;
        for (int d = 0; d < 9; ++d) R[R_W0 + d][k] = om[d];
        R[R_TH0][k] = th[0]; R[R_TH2][k] = th[2]; R[R_TH3][k] = th[3]; R[R_TH4][k] = th[4];
        R[R_TH5][k] = th[5]; R[R_TH6][k] = th[6];
        R[R_T_ENG][k] = T_eng; R[R_T_MC][k] = T_mc; R[R_SLIP_MC][k] = v; R[R_N_MC][k] = N_mc;
        R[R_T_DOG][k] = T_dog; R[R_DOG_PHI][k] = phi;
        R[R_T_HL][k] = T_hL; R[R_T_HR][k] = T_hR; R[R_T_BL][k] = T_bL; R[R_T_BR][k] = T_bR;
        R[R_N_BL][k] = brl * p[K_BR_NMAX] * p[K_BR_SE]; R[R_N_BR][k] = brr * p[K_BR_NMAX] * p[K_BR_SE];
        for (int jj = 0; jj < 4; ++jj) {
            R[R_T_ST0 + jj][k] = T_st[jj]; R[R_N_ST0 + jj][k] = N_st[jj]; R[R_SLIP_ST0 + jj][k] = slip_st[jj];
        }
        R[R_T_SYNC][k] = T_sync; R[R_RATCHET][k] = ratchet; R[R_ENGAGE][k] = engage;
        R[R_X][k] = th[7]; R[R_PSI][k] = th[8]; R[R_F_L][k] = F_L; R[R_F_R][k] = F_R; R[R_A2][k] = a2;
        R[R_DOG_ON][k] = st[S_DOGON]; R[R_RATIO][k] = st[S_DOGON] > 0.5 ? st[S_DOGRATIO] : 0.0;
        R[R_T_PS][k] = T_ps;
        R[R_HGAPL][k] = std::fabs(phL) < p[K_HBL] ? 1.0 : 0.0;
        R[R_HGAPR][k] = std::fabs(phR) < p[K_HBL] ? 1.0 : 0.0;
    }
    for (int i = 0; i < 3; ++i) fNow_[i] = fTo_[i];
}

// ============================================================== sequencer
void DrivetrainSim::init(const DrivetrainParams& P, int gear0, double rpm0) {
    P_ = &P;
    ch_.init(P, rpm0, gear0 != 0 ? gear0 : 1);
    state_ = St::Idle; tState_ = 0; hyd_ = 1; sync_ = 0; dogReq_ = 0; dogRel_ = 0;
    gear_ = gear0; target_ = gear0;
    reverseLever_ = detent_ = slide_ = false;
    qn_ = 0;
    for (double& f : frac_) f = 0;
    feeder_ = 0;
    pendingFan_.store(0); pendingFansIn_.store(-1);
    for (auto& f : v1Lp_) { f.set(10.0); f.y = 0; }
    v1LpFirst_ = true;
    steerCmd_ = Steer::None;
    first_ = true;
    b_ = 0;
    following_ = mirrored_ = false;
    if (gear0 != 0) engageNow(gear0);
}

void DrivetrainSim::engageNow(int gear) {
    gear_ = target_ = gear;
    ch_.st[S_DOGON] = gear != 0 ? 1.0 : 0.0;
    if (gear != 0) {
        ch_.setArrangement(gear);
        double r = P_->gearRatio(gear);
        ch_.st[S_DOGRATIO] = r;
        ch_.st[S_DOGPHI0] = ch_.st[S_TH + 2] / r - ch_.st[S_TH + 3];
    }
}

void DrivetrainSim::requestGear(int gear) {
    if (qn_ < 16) queue_[qn_++] = gear;
}

const char* DrivetrainSim::stateName() const {
    static const char* n[] = {"IDLE", "LEVER", "VALVE", "RELEASE", "DOG_OUT", "SYNC", "DOG_IN", "BITE", "ENGAGE"};
    return n[int(state_)];
}

void DrivetrainSim::emit(DrivetrainBlock& o, int sample, Ev e, double v) {
    if (o.nEv < DrivetrainBlock::MAX_EV) o.ev[o.nEv++] = Event{sample, e, v};
}

// input side minus the speed at which the wanted gear's claws meet
double DrivetrainSim::syncOff() const { return ch_.w(2) - P_->gearRatio(target_) * ch_.w(3); }

double DrivetrainSim::syncWindow() const {
    const double slip = ch_.p[K_DOGSLIP] * std::fabs(P_->gearRatio(target_));
    return std::max(0.4 * slip, std::min(0.6 * ch_.p[K_SYNC_CAP] / ch_.p[K_J2] * BLOCK / FS, 0.9 * slip));
}

void DrivetrainSim::olvarUpdate(double t, DrivetrainBlock& o) {
    const DrivetrainParams& P = *P_;
    auto go = [&](St s) { state_ = s; tState_ = t; };
    if (state_ == St::Idle) {
        dogRel_ = 0.0;
        if (qn_ > 0) {
            target_ = queue_[0];
            for (int i = 1; i < qn_; ++i) queue_[i - 1] = queue_[i];
            --qn_;
            if (target_ == gear_) return;
            reverseLever_ = (target_ < 0) != (gear_ < 0);          // between two reverse gears the claws shift as forward
            emit(o, 0, reverseLever_ ? Ev::ReverseLeverStart : Ev::LeverStart, 1.0);
            go(St::Lever);
        }
        return;
    }
    double el = t - tState_;
    double lever_t = reverseLever_ ? P.reverseLeverTime : P.leverTime;
    switch (state_) {
    case St::Lever:
        if (el >= 0.45 * lever_t && !detent_) { emit(o, 0, Ev::LeverDetent, 1.0); detent_ = true; }
        if (el >= lever_t) {
            detent_ = false;
            emit(o, 0, Ev::LeverEnd, reverseLever_ ? 1.5 : 1.0);
            go(St::Valve);
        }
        break;
    case St::Valve:
        if (el >= P.valveDelay) { emit(o, 0, Ev::ValveOpen, 1.0); go(St::Release); }
        break;
    case St::Release:
        hyd_ = std::max(0.0, 1.0 - el / P.releaseTime);
        if (hyd_ <= 0.0) { emit(o, 0, Ev::ClutchReleased, 1.0); go(St::DogOut); }
        break;
    case St::DogOut:
        if (gear_ == 0 || !ch_.dogOn()) {
            if (el >= P.dogOutTime) {
                dogRel_ = 0.0;
                if (gear_ != 0) emit(o, 0, Ev::DogOut, 1.0);
                if (target_ != 0) {
                    ch_.setArrangement(target_);                   // the claw rings of the new gear
                    if (following_ && (target_ < 0) != mirrored_) { ch_.mirror(); mirrored_ = !mirrored_; }
                }
                gear_ = 0;
                if (target_ == 0) go(St::Bite);
                else { go(St::Sync); emit(o, 0, Ev::SynchroStart, 1.0); }
            }
        } else {
            dogRel_ = 1.0;
        }
        break;
    case St::Sync: {
        const double off = syncOff(), w2 = ch_.w(2), w_t = w2 - off;
        double tol = 0.4 * ch_.p[K_DOGSLIP] * std::fabs(P.gearRatio(target_));
        // the ring's full torque for one block is more than that window in the high gears: where the
        // speed to meet keeps falling (host braking), it would swing about it until the timeout
        if (following_) tol = syncWindow();
        if (std::fabs(w2 - w_t) < tol || el > P.syncTimeout) {
            sync_ = 0.0;
            emit(o, 0, Ev::SynchroEnd, std::fabs(w2 - w_t));
            go(St::DogIn);
        } else {
            sync_ = w2 > w_t ? -1.0 : 1.0;
        }
        break;
    }
    case St::DogIn:
        // behind a host that brakes hard the speeds part again before the claws are in: the ring stays at work
        if (following_) sync_ = ch_.dogOn() || std::fabs(syncOff()) < syncWindow() ? 0.0 : syncOff() > 0 ? -1.0 : 1.0;
        if (el >= P.dogInTime) {
            dogReq_ = P.gearRatio(target_);
            if (el == 0 || !slide_) { emit(o, 0, Ev::SleeveSlide, 1.0); slide_ = true; }
            if (ch_.dogOn()) {
                gear_ = target_;
                dogReq_ = 0.0;
                slide_ = false;
                go(St::Bite);
            } else if (el > P.dogInTime + 1.0) {
                slide_ = false;
                dogReq_ = 0.0;
                go(St::Sync);
            }
        }
        break;
    case St::Bite:
        if (reverseLever_) {
            hyd_ = 1.0;
            emit(o, 0, Ev::ValveClose, 1.0);
            go(St::Idle);
            return;
        }
        hyd_ = P.biteFraction * std::min(1.0, el / P.biteTime);
        if (el >= P.biteTime) { emit(o, 0, Ev::ClutchBite, 1.0); go(St::Engage); }
        break;
    case St::Engage: {
        double b = P.biteFraction;
        double x = std::min(1.0, el / P.engageTime);
        hyd_ = b + (1 - b) * x * x;
        if (x >= 1.0) { emit(o, 0, Ev::ValveClose, 1.0); go(St::Idle); }
        break;
    }
    default: break;
    }
}

void DrivetrainSim::processBlock(const DriverInput& in, DrivetrainBlock& o, const Motion* m) {
    ScopedNoDenormals ftz_;
    const DrivetrainParams& P = *P_;
    const double dt = BLOCK / 48000.0;
    const double t = b_ * dt;
    o.nEv = 0;
    o.jump = m && m->jump;
    if (const int fs = pendingFan_.exchange(0)) ch_.setFanStage(fs);   // fan stage at the block boundary
    if (const int put = pendingFansIn_.exchange(-1); put >= 0) ch_.setFans(put == 1);
    const bool begins = m && (!following_ || m->jump);
    if (begins) {
        if (m->jump) {                       // in the gear at once, no shift runs on
            const int g = std::min(std::max(m->gear, -4), 8);
            state_ = St::Idle; hyd_ = 1; sync_ = dogReq_ = dogRel_ = 0; detent_ = slide_ = false;
            if ((g < 0) != mirrored_) { ch_.mirror(); mirrored_ = g < 0; }
            engageNow(g);
        } else if ((ch_.arrangement() < 0) != mirrored_) mirrored_ = !mirrored_;
    }
    if (m) {
        qn_ = 0;
        const int g = std::min(std::max(m->gear, -4), 8);
        if (state_ == St::Idle && g != gear_) requestGear(g);
    }
    following_ = m != nullptr;
    olvarUpdate(t, o);
    if (m) {
        const double way = mirrored_ ? -1.0 : 1.0;
        ch_.follow(m->crank, way * m->sprocket[0], way * m->sprocket[1], begins, std::min(hyd_, 1.0 - in.pedal) > 0.5);
    } else {
        ch_.followEnd();
        mirrored_ = false;
    }
    // steering clutch fill (sequence.Steer)
    Steer steer = in.steer;
    if (mirrored_) {                         // left and right change places with the direction of travel
        static const Steer other[5] = {Steer::None, Steer::LB, Steer::RB, Steer::LC, Steer::RC};
        steer = other[int(steer)];
    }
    if (steer != steerCmd_) {
        emit(o, 0, Ev::SteerValve, steer != Steer::None ? 1.0 : 0.6);
        steerCmd_ = steer;
    }
    {
        static const Steer order[4] = {Steer::RB, Steer::LB, Steer::RC, Steer::LC};
        double step = dt / P.steerFill;
        for (int j = 0; j < 4; ++j) {
            double goal = steerCmd_ == order[j] ? 1.0 : 0.0;
            double d = goal - frac_[j];
            d = std::min(std::max(d, -step * 1.5), step);
            frac_[j] += d;
        }
    }
    // gas feeder (D 656/21 p.45, 2026-12-17): opens the throttle by itself
    // while the shift oil pressure is on; throttle = max(driver, feeder).
    // Replaces the old cap at driver_throttle_in_shift.
    double thr = in.throttle;
    const bool shifting = (state_ == St::Valve || state_ == St::Release || state_ == St::DogOut ||
                           state_ == St::Sync || state_ == St::DogIn || state_ == St::Bite ||
                           state_ == St::Engage) && !reverseLever_;
    if (shifting && in.liftInShift && state_ != St::Engage) thr = 0.0;
    if (!m) {                                // the host's engine has its own way through the shift
        double goal = shifting ? P.feederOpening : 0.0;
        double step = dt / P.feederTime * P.feederOpening;
        feeder_ += std::min(std::max(goal - feeder_, -step), step);
        if (feeder_ > thr) thr = feeder_;
    }
    double c[NCMD];
    c[C_THR] = thr;
    // the host's clutch has its own way through the shift: the oil pressure here only keeps it open until the claws are in
    c[C_MC] = m ? std::min(hyd_, 1.0 - in.pedal) : hyd_ * (1.0 - in.pedal);
    for (int j = 0; j < 4; ++j) c[C_ST0 + j] = frac_[j];
    c[C_BRL] = in.brakeL;
    c[C_BRR] = in.brakeR;
    c[C_SYNC] = sync_;
    c[C_DOGREQ] = dogReq_;
    c[C_DOGREL] = dogRel_;
    if (first_ || (begins && m->jump)) { std::memcpy(cPrev_, c, sizeof c); first_ = false; }
    ch_.run(cPrev_, c, BLOCK, o.rec);
    std::memcpy(cPrev_, c, sizeof c);
    if (mirrored_)
        for (int k = 0; k < BLOCK; ++k) { o.rec.v[R_VX][k] = -o.rec.v[R_VX][k]; o.rec.v[R_WPSI][k] = -o.rec.v[R_WPSI][k]; }
    o.hyd = hyd_;
    o.gear = ch_.dogOn() ? gear_ : 0;
    o.arr = ch_.arrangement();
    for (int j = 0; j < 4; ++j) o.steerFrac[j] = frac_[j];
    // engine sound v1 load (v1entry.engine.load_from_torque, 2026-12-18): T_eng through four
    // 10 Hz one-poles (v1's _smooth runs them forward and back, zero phase; here causal, so the
    // load lags by about 4 / (2 pi 10 Hz) = 64 ms; mean and ripple match, tools/check_v1_load.py),
    // state started at the first sample (lfilter zi = a * x[0])
    for (int k = 0; k < BLOCK; ++k) {
        double T = o.rec.v[R_T_ENG][k];
        if (v1LpFirst_) { for (auto& f : v1Lp_) f.y = T; v1LpFirst_ = false; }
        for (auto& f : v1Lp_) T = f.tick(T);
        double rpm = std::max(o.rec.v[R_W0][k] * 60.0 / (2 * PI), 0.0);
        o.v1Load[k] = P.hasV1() ? P.v1LoadFromTorque(rpm, T) : 0.0;
    }
    for (int k = 0; k < BLOCK; ++k) {
        if (o.rec.v[R_RATCHET][k] != 0.0) emit(o, k, Ev::Ratchet, o.rec.v[R_RATCHET][k]);
        if (o.rec.v[R_ENGAGE][k] != 0.0) emit(o, k, Ev::DogEngage, o.rec.v[R_ENGAGE][k]);
    }
    ++b_;
}

// ============================================================== gears
void MeshTE::load(const Json& j) {
    z1 = int(j["z1"].num()); z2 = int(j["z2"].num());
    auto prof = j["prof"].numArray(), ph = j["ph"].numArray();
    profC.resize(prof.size()); profS.resize(prof.size());
    for (size_t h = 0; h < prof.size(); ++h) { profC[h] = prof[h] * std::cos(ph[h]); profS[h] = prof[h] * std::sin(ph[h]); }
    p1 = j["p1"].numArray(); p2 = j["p2"].numArray();
    auto e_ = j["e"].numArray(), ep = j["eph"].numArray();
    e[0] = e_[0]; e[1] = e_[1]; eph[0] = ep[0]; eph[1] = ep[1];
    var = j["var"].num();
}

// contact_shape coefficients: -(2/(h pi)) sin(h pi d) exp(-0.15 h^2), d = 0.5
static double CS[7];
static bool csInit = [] {
    for (int h = 1; h <= 6; ++h) CS[h] = -(2.0 / (h * PI)) * std::sin(h * PI * 0.5) * std::exp(-0.15 * h * h);
    return true;
}();

static inline double smoothTable(double u, const std::vector<double>& tab) {
    const long long z = (long long)tab.size();
    double fl = std::floor(u);
    long long i = (long long)fl;
    double f = u - fl;
    double s = f * f * (3 - 2 * f);
    long long i0 = ((i % z) + z) % z, i1 = (((i + 1) % z) + z) % z;
    return tab[size_t(i0)] * (1 - s) + tab[size_t(i1)] * s;
}

double MeshTE::te(double u, double c1, double s1, double loadTerm) const {
    // cos(h th), sin(h th) by recurrence (th = 2 pi u)
    double ch[7], sh[7];
    ch[0] = 1; sh[0] = 0; ch[1] = c1; sh[1] = s1;
    for (int h = 2; h <= 6; ++h) { ch[h] = 2 * c1 * ch[h - 1] - ch[h - 2]; sh[h] = 2 * c1 * sh[h - 1] - sh[h - 2]; }
    double x = 0;
    for (size_t h = 0; h < profC.size() && h < 6; ++h) x += profC[h] * ch[h + 1] - profS[h] * sh[h + 1];
    x += smoothTable(u, p1) + smoothTable(u, p2);
    x += e[0] * std::sin(2 * PI * u / z1 + eph[0]);
    x += e[1] * std::sin(2 * PI * u / z2 + eph[1]);
    if (loadTerm != 0.0) {
        double cs = 0;
        for (int h = 1; h <= 6; ++h) cs += CS[h] * ch[h];
        x += loadTerm * cs;
    }
    return x;
}

static Biquad pairFilter(double fn, double zeta) {
    double wn = 2 * PI * fn, K = 2 * FS;
    double a0 = K * K + 2 * zeta * wn * K + wn * wn;
    Biquad b;
    b.b0 = K * K / a0; b.b1 = -2 * K * K / a0; b.b2 = K * K / a0;
    b.a1 = (2 * wn * wn - 2 * K * K) / a0;
    b.a2 = (K * K - 2 * zeta * wn * K + wn * wn) / a0;
    return b;
}

static double BT = 0.6;

double RunningExtreme::push(double x) {
    const long long n = cap - 1;
    while (len > 0) {
        int b = (head + len - 1) % cap;
        if (isMax ? v[size_t(b)] <= x : v[size_t(b)] >= x) --len; else break;
    }
    int b = (head + len) % cap;
    v[size_t(b)] = x; i[size_t(b)] = t; ++len;
    while (i[size_t(head)] <= t - n) { head = (head + 1) % cap; --len; }
    ++t;
    return v[size_t(head)];
}

void LoadedMesh::init(const Json& mesh, const Json& teTab, double zeta, double kvMax_, double floor_) {
    te.load(teTab);
    z = mesh["z"].num(); rRef = mesh["r_ref"].num(); k = mesh["k"].num();
    pair = pairFilter(mesh["fn"].num(), zeta);
    aS40 = std::exp(-2 * PI * 40.0 / FS);
    aS30 = std::exp(-2 * PI * 30.0 / FS);
    kvMax = kvMax_; floor = floor_;
    aG = std::exp(-2 * PI * 30.0 / FS);
    const int w = int(0.010 * FS);
    envMax.init(w, true);
    gMin.init(2 * w, false);
    reset();
}

void PlanetSet::init(const Json& def, const Json& mesh, const Json& TE, double zeta, double kvMax, double floor) {
    n = int(def["n"].num());
    if (n < 1 || n > 4) throw std::runtime_error("drivetrain.json: planets");
    for (int q = 0; q < n; ++q) {
        m[q].init(mesh, TE[def["te"][q].str()], zeta, kvMax, floor);
        share[q] = def["share"][q].num();
        ph[q] = def["phase"][q].num();
    }
    kappa = def["kappa"].num();
    norm = def["norm"].num();
}

double PlanetSet::tick(double u, double Tpp, double thC) {
    double out = 0;
    for (int q = 0; q < n; ++q) {
        double f = m[q].tick(u + ph[q], Tpp * share[q], 1.0);
        out += f * std::exp(kappa * (std::cos(thC - 2 * PI * q / n) - 1.0)) / norm;
    }
    return out;
}

static inline void sincos2pi(double u, double& c, double& s) {
    double fr = u - std::floor(u);
    double a = 2 * PI * fr;
    c = std::cos(a); s = std::sin(a);
}

double LoadedMesh::tick(double u, double torqueRef, double mask) {
    sT = (1 - aS40) * torqueRef + aS40 * sT;
    double Ft = std::fabs(sT) / rRef;
    double c1, s1;
    sincos2pi(u, c1, s1);
    double x = te.te(u, c1, s1, Ft / k * te.var);
    x *= mask;
    Ft *= mask;
    double Fdyn = pair.tick(k * x);
    // Kv limit (gears.kv_limit), causal version: envelope = max |F_dyn| over the
    // last 10 ms, gain = min over the last 20 ms, two one-pole 30 Hz passes
    double env = std::max(envMax.push(std::fabs(Fdyn)), 1e-9);
    double r = std::min(1.0, ((kvMax - 1.0) * Ft + floor) / env);
    double gr = gMin.push(r);
    g1 = (1 - aG) * gr + aG * g1;
    g2 = (1 - aG) * g1 + aG * g2;
    lastGain = std::min(std::max(g2, 0.0), 1.0);
    Fdyn *= lastGain;
    // the flanks separate below 0 and fly in the backlash above 2 F_t + floor
    double Ftot = std::min(std::max(Ft + Fdyn, 0.0), 2.0 * Ft + floor);
    sF = (1 - aS30) * Ftot + aS30 * sF;
    return BT * (Ftot - sF);
}

double LooseGear::tick(double sDrv, double u, double m, double c, double rg, double loaded) {
    if (started == 0) {               // first sample: rattle_dof starts at t = 1
        sPrev = sDrv;
        started = 1;
        return 0.0;
    }
    const double hb = 0.5 * bl;
    const double vd = (sDrv - sPrev) * FS;
    if (started == 1) {
        v = vd;
        x = sPrev - hb - drag / rg / k;
        started = 2;
        follows = true;
    }
    if (loaded > 0.5) {
        x = sDrv - hb;
        v = vd;
        sPrev = sDrv;
        follows = true;
        return 0.0;
    }
    // transmission error only matters while rattling (pure function, so
    // computing it after the loaded branch changes nothing)
    double c1, s1;
    sincos2pi(u, c1, s1);
    const double teV = te.te(u, c1, s1, 0.0);
    if (follows) {                    // let go: it lies on the flank as it is, transmission error included
        x += teV;
        follows = false;
    }
    const double dtS = 1.0 / FS / sub;
    const double c_sq = 2.1, drag_visc = 0.015;
    double out = 0;
    for (int s = 0; s < sub; ++s) {
        double f = double(s) / sub;   // where the driving flank is now, as x is
        double y = x - sPrev - f * (sDrv - sPrev) - teV;
        double yd = v - vd;
        double F = 0.0;
        if (-hb <= y && y <= hb) {
            double h = yd > 0 ? hb - y : hb + y;
            if (h < 3e-6) h = 3e-6;
            double q = hb / h;
            F = c_sq * q * q * q * yd;
        }
        if (y > hb) {
            F = k * (y - hb) + c * yd;
            if (F < 0) F = 0.0;
        } else if (y < -hb) {
            F = k * (y + hb) + c * yd;
            if (F > 0) F = 0.0;
        }
        double w = v / rg;
        double Td = (drag + drag_visc * std::fabs(w)) * std::tanh(w / 0.5);
        v += (-F - Td / rg) / m * dtS;
        x += v * dtS;
        out += F / sub;
    }
    sPrev = sDrv;
    return out;
}

// ============================================================== friction noise
void FrictionNoise::init(double radius, double mu_, double rough_, uint64_t seed) {
    r = radius; mu = mu_; rough = rough_;
    aMacro = std::exp(-1.0 / (0.02 * FS));
    hp30 = butterHigh(2, 30.0);
    rng.reseed(seed);
    reset();
}
void FrictionNoise::reset() { macro = 0; s1 = s2 = 0; hp30.reset(); }

double FrictionNoise::tick(double T, double slipV, double N) {
    const double LAMBDA = 0.4e-3;
    macro = (1 - aMacro) * slipV + aMacro * macro;
    double m = std::fabs(macro) / stickV;
    double near = std::min(std::max(m, 0.0), 1.0);
    double sliding = std::min(std::max(m - 1.0, 0.0), 1.0);
    double stick = hp30.tick(T) / r * near;
    double fc = std::fabs(slipV) / LAMBDA;
    double fcl = std::min(std::max(fc, 20.0), 0.45 * FS);
    double a = std::exp(-2 * PI * fcl / FS);
    double nz = rng.normal();
    s1 = a * s1 + (1 - a) * nz;
    s2 = a * s2 + (1 - a) * s1;
    double noise = s2 * std::sqrt(fcl / 2000.0) * 2.5;
    return stick + rough * mu * std::fabs(N) * sliding * noise;
}

// ============================================================== sound layer
const char* DrivetrainSound::sourceName(int s) {
    static const char* n[COUNT] = {"gearbox_case", "steering_case", "brake_L", "brake_R", "linkage", "hydraulics",
                                   "main_clutch", "final_drive_L", "final_drive_R", "hull_front",
                                   "coupling_L", "coupling_R"};
    return (s >= 0 && s < COUNT) ? n[s] : "?";
}

void DrivetrainSound::sourcePosition(int s, double xyz[3]) {
    // render.POS (params/drivetrain.yaml positions + tank_common transmission_front),
    // checked against drivetrain.json in DrivetrainSound::init
    static const double pos[COUNT][3] = {
        {-0.21, -0.05, 0.878}, {0.63, 0.0, 0.955}, {0.52, 0.79, 0.968}, {0.52, -0.79, 0.968},
        {-0.10, 0.20, 1.10}, {-0.06, -0.05, 1.128}, {-0.49, 0.0, 0.788}, {0.69, 1.14, 0.797},
        {0.69, -1.14, 0.797}, {0.785, 0.0, 1.416}, {0.52, 0.54, 0.968}, {0.52, -0.54, 0.968}};
    for (int i = 0; i < 3; ++i) xyz[i] = pos[s][i];
}

static double noiseGain(Sos f) {           // sqrt(sum h^2) of a filter's impulse response
    f.reset();
    double e = 0;
    for (int i = 0; i < int(4 * FS); ++i) { double y = f.tick(i == 0 ? 1.0 : 0.0); e += y * y; }
    return std::sqrt(e);
}
static double noiseGain(Biquad f) {
    f.reset();
    double e = 0;
    for (int i = 0; i < int(4 * FS); ++i) { double y = f.tick(i == 0 ? 1.0 : 0.0); e += y * y; }
    return std::sqrt(e);
}

static void bankInit(ModalBankMulti& b, const Json& bank, const std::vector<std::string>& pts, double scale) {
    std::vector<std::vector<double>> G;
    for (auto& p : pts) G.push_back(bank["points"][p].numArray());
    b.init(bank["f"].numArray(), bank["eta"].numArray(), bank["rad"].numArray(), G, scale);
}

void DrivetrainSound::init(const DrivetrainParams& P, uint64_t seed) {
    P_ = &P;
    const Json& J = P.root;
    const Json& prm = J["params"];
    const Json& gn = J["gear_noise"];
    BT = gn["bearing_transfer"].num();
    const double zeta = gn["zeta"].num();
    const double kv = gn["kv_max"].num(), flo = gn["light_load_floor"].num();
    boss_ = gn["bearing_boss_factor"].num();
    rattleTr_ = gn["rattle_transfer"].num();
    caseTr_ = std::pow(10.0, prm.get("main_clutch.case_transmission") / 20.0);
    sideShare_ = prm.get("final_drive.side_share");
    rCoupling_ = prm.get("steering.coupling_radius");
    dogR_ = prm.get("gearbox.dog_radius");
    ifd_ = prm.get("ratios.final_drive");
    ibev_ = prm.get("ratios.bevel");
    aGlide_ = std::exp(-1.0 / (0.025 * FS));
    aSoft01_ = std::exp(-1.0 / (0.01 * FS));
    const Json& M = J["meshes"];
    const Json& TE = J["te"];
    static const char* PAIR[NPAIR] = {"mesh_1_2", "mesh_3_4", "mesh_5_6", "mesh_7_8", "mesh_5_9", "mesh_8_10"};
    const Json& PT = J["gearsets"]["pairs"];
    const double kR = gn["rattle_k"].num();
    for (int q = 0; q < NPAIR; ++q) {
        mesh_[q].init(M[PAIR[q]], TE[std::to_string(110 + q)], zeta, kv, flo);
        LooseGear& g = loose_[q];
        g.te.load(TE[std::to_string(210 + q)]);
        g.k = kR; g.bl = gn["rattle_backlash"].num(); g.drag = gn["loose_gear_drag"].num(); g.sub = 4;
        for (int a = -4; a <= 8; ++a) {
            const Json& t = PT[std::to_string(a != 0 ? a : 1)][size_t(q)];
            PairState& s = pair_[DrivetrainParams::at(a)][q];
            s.loaded = t[0].num(); s.cIn = t[1].num(); s.cOut = t[2].num(); s.torque = t[3].num();
            s.looseM = t[4].num(); s.looseR = t[5].num();
            s.looseC = 2 * 0.05 * std::sqrt(kR * s.looseM);
        }
    }
    {
        const Json& st = J["gearsets"]["steering_planetary"]; const Json& fp = J["gearsets"]["final_drive"];
        steerRing_ = st["ring"].num() / (st["ring"].num() + st["sun"].num()) / st["planets"].num();
        fdRing_ = fp["wheel"].num() / fp["pinion"].num() * fp["ring"].num() / fp["sun"].num() / fp["planets"].num();
    }
    bevel_.init(M["bevel"], TE["130"], zeta, kv, flo);
    const Json& PL = J["planets"];
    planet_[0].init(PL["steer_L"], M["steer_planet_L"], TE, zeta, kv, flo);
    planet_[1].init(PL["steer_R"], M["steer_planet_R"], TE, zeta, kv, flo);
    fdSpur_[0].init(M["fd_spur_L"], TE["140"], zeta, kv, flo);
    fdSpur_[1].init(M["fd_spur_R"], TE["141"], zeta, kv, flo);
    fdPlanet_[0].init(PL["fd_L"], M["fd_planet_L"], TE, zeta, kv, flo);
    fdPlanet_[1].init(PL["fd_R"], M["fd_planet_R"], TE, zeta, kv, flo);
    for (int sd = 0; sd < 2; ++sd) { cplHp_[sd] = butterHigh(2, 60.0); sideLp_[sd] = butterLow(2, prm.get("hull.mount_corner_hz")); }
    // churn band pass (gears.churn_force): w_hi s / (s^2 + (w_lo + w_hi) s + w_lo w_hi), bilinear
    {
        double wl = 2 * PI * 150.0, wh = 2 * PI * 5000.0, K = 2 * FS;
        double a0 = K * K + (wl + wh) * K + wl * wh;
        churnBp_.b0 = wh * K / a0; churnBp_.b1 = 0; churnBp_.b2 = -wh * K / a0;
        churnBp_.a1 = (2 * wl * wh - 2 * K * K) / a0;
        churnBp_.a2 = (K * K - (wl + wh) * K + wl * wh) / a0;
        churnNorm_ = noiseGain(churnBp_);
        churnScale_ = gn["churn_noise"].num();
        churnRng_.reseed(seed * 1000 + 1);
    }
    dogHp_ = butterHigh(2, 60.0);
    const double rough = gn["roughness"].num();
    sync_.init(0.08, 0.1, rough, seed * 1000 + 2);
    stDrum_ = prm.get("steering.clutch_drum_ratio");
    stR_ = prm.get("steering.clutch_radius");
    const double muSt = prm.get("steering.clutch_mu_kinetic");
    stN_ = prm.get("steering.clutch_capacity") / (stDrum_ * muSt * stR_);
    for (int j = 0; j < 4; ++j) stClutch_[j].init(stR_, muSt, 0.03, seed * 1000 + 3 + j);
    brR_ = prm.get("brakes.mean_radius");
    for (int s = 0; s < 2; ++s) brake_[s].init(brR_, prm.get("brakes.mu_kinetic"), prm.get("brakes.roughness"), seed * 1000 + 8 + s);
    mcR_ = prm.get("main_clutch.mean_radius");
    mainClutch_.init(mcR_, prm.get("main_clutch.mu_kinetic"), rough, seed * 1000 + 10);
    pumpTeeth_ = int(prm.get("steering.pump_teeth"));
    pumpRng_.reseed(seed * 1000 + 11);
    oilBp_ = butterBand(2, 1500.0, 9000.0);
    oilNorm_ = noiseGain(oilBp_);
    aOil_ = std::exp(-1.0 / (0.03 * FS));
    oilRng_.reseed(seed * 1000 + 12);
    mountLp_ = butterLow(2, prm.get("hull.mount_corner_hz"));
    mountTr_ = prm.get("hull.mount_transfer");
    // events
    const Json& E = J["events"];
    auto bankOf = [](const std::string& tgt, const std::string& pt) -> int {
        if (tgt == "gearbox") {
            if (pt == "valve") return EB_GB_VALVE;
            if (pt == "fork") return EB_GB_FORK;
            if (pt == "synchro") return EB_GB_SYNC;
            if (pt == "dog") return EB_GB_DOG;
        }
        if (tgt == "steering" && pt == "valve") return EB_ST_VALVE;
        if (tgt == "main_clutch" && pt == "release") return EB_MC_RELEASE;
        if (tgt == "linkage") {
            if (pt == "lever") return EB_LK_LEVER;
            if (pt == "detent") return EB_LK_DETENT;
            if (pt == "stop") return EB_LK_STOP;
        }
        throw std::runtime_error("drivetrain events: unknown target " + tgt + "/" + pt);
    };
    for (int i = 0; i < int(Ev::COUNT); ++i) evDef_[i] = EvDef{-1, 0, 0};
    for (int i = 0; i < int(Ev::COUNT); ++i) {
        std::string nm = evName(Ev(i));
        if (!E.has(nm)) continue;
        const Json& d = E[nm];
        evDef_[i] = EvDef{bankOf(d[0].str(), d[1].str()), d[2].num(), d[3].num()};
    }
    for (auto& o : evOla_) o.init(4096);
    evRng_.reseed(seed * 1000 + 13);
    evScratch_.assign(2048, 0.0);
    slideBp_ = butterBand(2, 800.0, 6000.0);
    // banks
    const double sc = RHO_C * 0.5;
    const Json& B = J["banks"];
    bankInit(gearbox_, B["gearbox"], {"mesh_1_2", "mesh_3_4", "mesh_5_6", "mesh_7_8", "mesh_5_9", "mesh_8_10", "churn",
                                      "dog", "synchro", "valve", "fork", "main_clutch"}, sc);
    bankInit(gearboxLever_, B["gearbox_lever"], {"lever_base"}, sc * 0.3);
    bankInit(steering_, B["steering"], {"bevel", "planet_L", "planet_R", "clutch_0", "clutch_1", "clutch_2", "clutch_3",
                                        "pump", "brake_mount_L", "brake_mount_R", "valve"}, sc);
    bankInit(brakeB_[0], B["brake_L"], {"pad"}, sc);
    bankInit(brakeB_[1], B["brake_R"], {"pad"}, sc);
    bankInit(clutchB_, B["main_clutch"], {"face", "release"}, sc);
    bankInit(couplingB_[0], B["steering"], {"coupling_L"}, sc);
    bankInit(couplingB_[1], B["steering"], {"coupling_R"}, sc);
    bankInit(finalB_[0], B["final_L"], {"spur", "planet", "coupling"}, sc);
    bankInit(finalB_[1], B["final_R"], {"spur", "planet", "coupling"}, sc);
    bankInit(sideB_[0], B["side_L"], {"flange"}, sc);
    bankInit(sideB_[1], B["side_R"], {"flange"}, sc);
    // the positions baked from render.POS must be the table of sourcePosition()
    if (J.has("positions"))
        for (int s = 0; s < COUNT; ++s) {
            double p[3]; sourcePosition(s, p);
            const Json& q = J["positions"][sourceName(s)];
            for (int i = 0; i < 3; ++i)
                if (std::fabs(q[i].num() - p[i]) > 1e-9)
                    throw std::runtime_error(std::string("drivetrain.json: position of ") + sourceName(s) +
                                             " differs from DrivetrainSound::sourcePosition (update the table)");
        }
    bankInit(hull_, B["hull"], {"mount"}, sc);
    bankInit(linkage_, B["linkage"], {"lever", "detent", "stop"}, sc);
    // scratch
    const int nBuf = G_N + S_N + 2 + 2 + 6 + 3 + 2 + 2 + 1 + 1 + COUNT;
    buf_.assign(size_t(nBuf) * BLOCK, 0.0);
    double* q = buf_.data();
    auto take = [&]() { double* r = q; q += BLOCK; return r; };
    for (auto& x : gb_) x = take();
    for (auto& x : stI_) x = take();
    for (auto& x : brk_) x = take();
    for (auto& x : mc_) x = take();
    for (auto& a : fd_) for (auto& x : a) x = take();
    for (auto& x : lk_) x = take();
    for (auto& x : cpl_) x = take();
    for (auto& x : side_) x = take();
    lkSum_ = take(); mount_ = take();
    for (auto& x : outD_) x = take();
    reset();
}

void DrivetrainSound::reset() {
    for (int q = 0; q < NPAIR; ++q) soft_[q] = thRef_[q] = 0;
    std::memset(cIn_, 0, sizeof cIn_); std::memset(cOut_, 0, sizeof cOut_);
    pairsStarted_ = false;
    for (auto& m : mesh_) m.reset();
    for (auto& g : loose_) g.reset();
    bevel_.reset();
    for (auto& m : planet_) m.reset();
    for (auto& m : fdSpur_) m.reset();
    for (auto& f : cplHp_) f.reset();
    for (auto& f : sideLp_) f.reset();
    for (auto& m : fdPlanet_) m.reset();
    churnBp_.reset(); dogHp_.reset();
    sync_.reset(); for (auto& f : stClutch_) f.reset();
    for (auto& f : brake_) f.reset();
    mainClutch_.reset();
    oilBp_.reset(); oilEnv_ = 0; hydStarted_ = false;
    mountLp_.reset();
    for (auto& o : evOla_) o.reset();
    gearbox_.reset(); gearboxLever_.reset(); steering_.reset();
    for (auto& b : couplingB_) b.reset();
    for (auto& b : sideB_) b.reset();
    for (auto& b : brakeB_) b.reset();
    clutchB_.reset();
    for (auto& b : finalB_) b.reset();
    hull_.reset(); linkage_.reset();
    started_ = false;
}

void DrivetrainSound::forceStats(std::vector<std::pair<std::string, double>>& rms) const {
    static const char* names[] = {
        "gearbox/mesh_1_2", "gearbox/mesh_3_4", "gearbox/mesh_5_6", "gearbox/mesh_7_8", "gearbox/mesh_5_9",
        "gearbox/mesh_8_10", "gearbox/churn", "gearbox/dog", "gearbox/synchro", "gearbox/valve", "gearbox/fork",
        "gearbox/main_clutch",
        "steering/bevel", "steering/planet_L", "steering/planet_R", "steering/clutch_0", "steering/clutch_1",
        "steering/clutch_2", "steering/clutch_3", "steering/pump", "steering/brake_mount_L", "steering/brake_mount_R",
        "steering/valve", "brake_L/pad", "brake_R/pad", "main_clutch/face", "main_clutch/release",
        "final_L/spur", "final_L/planet", "final_L/coupling", "final_R/spur", "final_R/planet", "final_R/coupling",
        "linkage/lever", "linkage/detent", "linkage/stop", "steering/coupling_L", "steering/coupling_R",
        "side_L/flange", "side_R/flange", "gearbox_lever/lever_base*0.4", "hull/mount"};
    rms.clear();
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); ++i)
        rms.push_back({names[i], fcN_ ? std::sqrt(fcSum_[i] / double(fcN_)) : 0.0});
}

static inline void halfSine(double* out, int L, double F) {
    for (int i = 0; i < L; ++i) out[i] = F * std::sin(PI * (i + 0.5) / L);
}

void DrivetrainSound::placeEvent(const Event& e, int rel) {
    if (e.type == Ev::SleeveSlide) {
        int L = int(evRng_.uniform(0.03, 0.04) * FS);
        if (L > int(evScratch_.size())) L = int(evScratch_.size());
        Sos f = slideBp_;
        f.reset();
        for (int i = 0; i < L; ++i) {
            double hann = L > 1 ? 0.5 - 0.5 * std::cos(2 * PI * i / (L - 1)) : 1.0;
            evScratch_[size_t(i)] = f.tick(evRng_.normal()) * hann * 60.0;
        }
        evOla_[EB_GB_FORK].add(evScratch_.data(), size_t(L), double(rel), 1.0);
        return;
    }
    const EvDef& d = evDef_[int(e.type)];
    if (d.bank < 0) return;
    double F = d.F;
    if (e.type == Ev::Ratchet) F *= std::min(std::fabs(e.value) / 15.0, 1.5) + 0.2;
    F *= evRng_.uniform(0.8, 1.2);
    int L = std::max(2, int(d.tau * evRng_.uniform(0.85, 1.15) * FS));
    L = std::min(L, int(evScratch_.size()));
    halfSine(evScratch_.data(), L, F);
    evOla_[d.bank].add(evScratch_.data(), size_t(L), double(rel), 1.0);
    if (e.type == Ev::LeverEnd) {
        int off = int(evRng_.uniform(0.006, 0.012) * FS);
        int L2 = std::max(2, int(d.tau * FS));
        halfSine(evScratch_.data(), L2, F * 0.25);
        evOla_[d.bank].add(evScratch_.data(), size_t(L2), double(rel + off), 1.0);
    }
}

void DrivetrainSound::process(const DrivetrainBlock& blk, float* const* out, int from) {
    processD(blk, outD_, from);
    const int n = blk.rec.n;
    for (int s = 0; s < COUNT; ++s)
        for (int k = from; k < n; ++k) out[s][k] = float(outD_[s][k]);
}

void DrivetrainSound::processD(const DrivetrainBlock& blk, double* const* out, int from) {
    ScopedNoDenormals ftz_;
    const int n = blk.rec.n;
    if (from >= n) return;
    const int m = n - from;
    const auto& R = blk.rec.v;
    // clear inputs
    double* all = buf_.data();
    const size_t nIn = size_t(G_N + S_N + 2 + 2 + 6 + 3 + 2 + 2 + 1 + 1);
    std::fill(all, all + nIn * BLOCK, 0.0);
    // events (sequencer events sit at sample 0 of the block, chain events inside)
    for (int i = 0; i < blk.nEv; ++i)
        if (blk.ev[i].sample >= from) placeEvent(blk.ev[i], blk.ev[i].sample - from);
    // hydraulic flow (np.gradient of the block-wise values, one sample later)
    double sfr = blk.steerFrac[0] + blk.steerFrac[1] + blk.steerFrac[2] + blk.steerFrac[3];
    if (!hydStarted_) { hydPrev_ = blk.hyd; sfrPrev_ = sfr; hydStarted_ = true; }
    const double flowEdge = std::fabs(blk.hyd - hydPrev_) / 2 * FS / 8.0 + std::fabs(sfr - sfrPrev_) / 2 * FS / 4.0;
    const int edge = started_ ? 0 : -10;     // no edge at the very first processed block
    hydPrev_ = blk.hyd; sfrPrev_ = sfr;

    // all six gear pairs always turn; the arrangement decides which carry the torque
    // (only while the dogs are in; in neutral every pair is unloaded)
    const PairState* ps = pair_[DrivetrainParams::at(blk.arr)];
    double loaded[NPAIR];
    for (int q = 0; q < NPAIR; ++q) loaded[q] = blk.gear != 0 ? ps[q].loaded : 0.0;
    if (blk.jump && from == 0) {               // loose gears start with the new speeds, they do not fly against the old ones
        for (auto& g : loose_) g.reset();
        pairsStarted_ = false;
    }
    if (!pairsStarted_) {
        for (int g = 0; g < GLIDE; ++g)
            for (int q = 0; q < NPAIR; ++q) { cIn_[g][q] = ps[q].cIn; cOut_[g][q] = ps[q].cOut; }
        pairsStarted_ = true;
    }
    const double TWO_PI = 2 * PI;

    for (int k = from; k < n; ++k) {
        const double w2 = R[R_W2][k], w3 = R[R_W3][k];
        const double T_mc = R[R_T_MC][k], T_dog = R[R_T_DOG][k];
        // ---- gearbox meshes and loose gears
        double wLower = 0;                                   // wheels 1, 3, 5, 7 run in the oil
        for (int q = 0; q < NPAIR; ++q) {
            // wheel speeds glide to the new arrangement in about 0.1 s, without a jolt (render._glide)
            double cIn = ps[q].cIn, cOut = ps[q].cOut;
            for (int g = 0; g < GLIDE; ++g) {
                cIn = cIn_[g][q] = (1 - aGlide_) * cIn + aGlide_ * cIn_[g][q];
                cOut = cOut_[g][q] = (1 - aGlide_) * cOut + aGlide_ * cOut_[g][q];
            }
            const double w = cIn * w2 + cOut * w3;
            thRef_[q] += w / FS;
            if (q < 4) wLower += std::fabs(w) / 4;
            soft_[q] = (1 - aSoft01_) * loaded[q] + aSoft01_ * soft_[q];
            const double u = mesh_[q].z * thRef_[q] / TWO_PI;
            double fl = mesh_[q].tick(u, T_dog * ps[q].torque, soft_[q]);
            double fr = loose_[q].tick(thRef_[q] * mesh_[q].rRef, u, ps[q].looseM, ps[q].looseC, ps[q].looseR, loaded[q]);
            gb_[G_MESH1 + q][k] = fl + rattleTr_ * fr;
        }
        {
            double xn = churnBp_.tick(churnRng_.normal()) / churnNorm_;
            double a = wLower / 300.0;
            gb_[G_CHURN][k] = 25.0 * churnScale_ * a * std::sqrt(a) * xn;
        }
        gb_[G_DOG][k] = dogHp_.tick(T_dog) / dogR_ * 0.5;
        {
            double Ts = R[R_T_SYNC][k];
            double v = std::fabs(Ts) > 1.0 ? 2.0 : 0.0;
            gb_[G_SYNC][k] = sync_.tick(Ts, v, std::fabs(Ts) / (0.1 * 0.08));
        }
        // ---- steering unit
        {
            const double th3 = R[R_TH3][k];
            stI_[S_BEVEL][k] = bevel_.tick(bevel_.z * th3 / TWO_PI, T_dog, 1.0);
            for (int sd = 0; sd < 2; ++sd) {
                double ths = sd == 0 ? R[R_TH5][k] : R[R_TH6][k];
                double rel = th3 / ibev_ - ths * ifd_;
                double Th = sd == 0 ? R[R_T_HL][k] : R[R_T_HR][k];
                // the carrier (output shaft) carries the planets past the case
                stI_[S_PLANET_L + sd][k] = planet_[sd].tick(planet_[sd].m[0].z * rel / TWO_PI, Th * steerRing_, ths * ifd_);
            }
            for (int j = 0; j < 4; ++j) {
                double N = R[R_N_ST0 + j][k] * stN_;
                double v = R[R_SLIP_ST0 + j][k] * stDrum_ * stR_;
                stI_[S_CL0 + j][k] = stClutch_[j].tick(R[R_T_ST0 + j][k] / stDrum_, v, N);
            }
            double u = pumpTeeth_ * R[R_TH0][k] / TWO_PI;
            double c1, s1;
            sincos2pi(u, c1, s1);
            double c2 = 2 * c1 * c1 - 1, s2 = 2 * s1 * c1;
            double c3 = c2 * c1 - s2 * s1, s3 = s2 * c1 + c2 * s1;
            double f = 4.0 * c1 + 1.5 * (c2 * std::cos(1.1) - s2 * std::sin(1.1)) + 0.6 * (c3 * std::cos(2.3) - s3 * std::sin(2.3));
            stI_[S_PUMP][k] = f * (1 + 0.05 * pumpRng_.normal());
        }
        // ---- brakes
        for (int sd = 0; sd < 2; ++sd) {
            double ws = sd == 0 ? R[R_W5][k] : R[R_W6][k];
            double v = ws * ifd_ * brR_;
            double f = brake_[sd].tick(sd == 0 ? R[R_T_BL][k] : R[R_T_BR][k], v, sd == 0 ? R[R_N_BL][k] : R[R_N_BR][k]);
            brk_[sd][k] = f;
            stI_[S_BMOUNT_L + sd][k] = 0.3 * f;
        }
        // ---- main clutch
        mc_[0][k] = mainClutch_.tick(T_mc, R[R_SLIP_MC][k] * mcR_, R[R_N_MC][k]);
        // the plate pack sits on the input shaft: its friction reaches the case
        // through the input bearing (2026-12-17, the clutch is inside the OLVAR)
        gb_[G_MCL][k] = BT * mc_[0][k];
        // ---- final drives
        for (int sd = 0; sd < 2; ++sd) {
            double ths = sd == 0 ? R[R_TH5][k] : R[R_TH6][k];
            double Th = sd == 0 ? R[R_T_HL][k] : R[R_T_HR][k];
            fd_[sd][0][k] = fdSpur_[sd].tick(fdSpur_[sd].z * ths * ifd_ / TWO_PI, Th, 1.0);
            // 4 planets on the fixed ring (54 teeth, sequential phasing), carrier = sprocket shaft
            fd_[sd][1][k] = fdPlanet_[sd].tick(fdPlanet_[sd].m[0].z * ths / TWO_PI, Th * fdRing_, ths);
            // barrel gear couplings (D 656/21 p.112): knock = fast part of the half-shaft
            // torque / tooth radius, half into the steering case, half into the final drive
            double knock = cplHp_[sd].tick(Th) / rCoupling_ * 0.5;
            cpl_[sd][k] = knock;
            fd_[sd][2][k] = knock;
        }
        // ---- hydraulics (direct pressure)
        {
            double flow = (k == edge || k == edge + 1) ? flowEdge : 0.0;
            flow = std::min(std::max(flow, 0.0), 3.0);
            oilEnv_ = (1 - aOil_) * flow + aOil_ * oilEnv_;
            double nz = oilBp_.tick(oilRng_.normal()) / oilNorm_;
            out[Hydraulics][k] = 0.10 * oilEnv_ * nz;
        }
    }
    // ---- event forces into their input points
    evOla_[EB_GB_VALVE].read(gb_[G_VALVE] + from, m, true);
    evOla_[EB_GB_FORK].read(gb_[G_FORK] + from, m, true);
    evOla_[EB_GB_SYNC].read(gb_[G_SYNC] + from, m, true);
    evOla_[EB_GB_DOG].read(gb_[G_DOG] + from, m, true);
    evOla_[EB_ST_VALVE].read(stI_[S_VALVE] + from, m, true);
    evOla_[EB_MC_RELEASE].read(mc_[1] + from, m, true);
    evOla_[EB_LK_LEVER].read(lk_[0] + from, m, true);
    evOla_[EB_LK_DETENT].read(lk_[1] + from, m, true);
    evOla_[EB_LK_STOP].read(lk_[2] + from, m, true);
    // ---- sums for the lever base and the hull mounts
    for (int k = from; k < n; ++k) {
        lkSum_[k] = 0.4 * (lk_[0][k] + lk_[1][k] + lk_[2][k]);
        double sGb = 0, sSt = 0;
        for (int i = 0; i < G_N; ++i) sGb += gb_[i][k];
        for (int i = 0; i < S_N; ++i) sSt += stI_[i][k];
        sSt += cpl_[0][k] + cpl_[1][k];
        double sFdL = fd_[0][0][k] + fd_[0][1][k] + fd_[0][2][k];
        double sFdR = fd_[1][0][k] + fd_[1][1][k] + fd_[1][2][k];
        // forces before the boss factor (render.F_raw); the final drives give
        // side_share to the hull side plate and the rest to the front (2026-12-17)
        mount_[k] = mountLp_.tick(sGb + sSt + (1.0 - sideShare_) * (sFdL + sFdR)) * mountTr_;
        side_[0][k] = sideLp_[0].tick(sFdL) * mountTr_ * sideShare_;
        side_[1][k] = sideLp_[1].tick(sFdR) * mountTr_ * sideShare_;
    }
    // ---- bearing bosses: case inputs are stiffer than mid-wall (render.BOSS), except churn
    for (int k = from; k < n; ++k) {
        for (int i = 0; i < G_N; ++i) if (i != G_CHURN) gb_[i][k] *= boss_;
        for (int i = 0; i < S_N; ++i) stI_[i][k] *= boss_;
        for (int sd = 0; sd < 2; ++sd) {
            cpl_[sd][k] *= boss_;
            for (int j = 0; j < 3; ++j) fd_[sd][j][k] *= boss_;
        }
    }
    // ---- diagnostics
    if (fcSkip_ >= 0) {
        for (int k = from; k < n; ++k, ++fcSeen_) {
            if (fcSeen_ < fcSkip_) continue;
            if (fdump_) {
                if (fdump_->empty()) fdump_->resize(42);
                int q2 = 0;
                auto put = [&](double v) { (*fdump_)[q2++].push_back(float(v)); };
                for (int i = 0; i < G_N; ++i) put(gb_[i][k]);
                for (int i = 0; i < S_N; ++i) put(stI_[i][k]);
                for (int i = 0; i < 2; ++i) put(brk_[i][k]);
                for (int i = 0; i < 2; ++i) put(mc_[i][k]);
                for (int i = 0; i < 2; ++i) for (int j = 0; j < 3; ++j) put(fd_[i][j][k]);
                for (int i = 0; i < 3; ++i) put(lk_[i][k]);
                for (int i = 0; i < 2; ++i) put(cpl_[i][k]);
                for (int i = 0; i < 2; ++i) put(side_[i][k]);
                put(lkSum_[k]); put(mount_[k]);
            }
            int q = 0;
            for (int i = 0; i < G_N; ++i) fcSum_[q++] += gb_[i][k] * gb_[i][k];
            for (int i = 0; i < S_N; ++i) fcSum_[q++] += stI_[i][k] * stI_[i][k];
            for (int i = 0; i < 2; ++i) fcSum_[q++] += brk_[i][k] * brk_[i][k];
            for (int i = 0; i < 2; ++i) fcSum_[q++] += mc_[i][k] * mc_[i][k];
            for (int i = 0; i < 2; ++i) for (int j = 0; j < 3; ++j) fcSum_[q++] += fd_[i][j][k] * fd_[i][j][k];
            for (int i = 0; i < 3; ++i) fcSum_[q++] += lk_[i][k] * lk_[i][k];
            for (int i = 0; i < 2; ++i) fcSum_[q++] += cpl_[i][k] * cpl_[i][k];
            for (int i = 0; i < 2; ++i) fcSum_[q++] += side_[i][k] * side_[i][k];
            fcSum_[q++] += lkSum_[k] * lkSum_[k];
            fcSum_[q++] += mount_[k] * mount_[k];
            ++fcN_;
        }
    }
    // ---- modal responses
    for (int s = 0; s < COUNT; ++s)
        if (s != Hydraulics) std::fill(out[s] + from, out[s] + n, 0.0);
    auto off = [&](double* const* src, int cnt, const double** dst) { for (int i = 0; i < cnt; ++i) dst[i] = src[i] + from; };
    const double* in[16];
    off(gb_, G_N, in);     gearbox_.process(in, G_N, out[GearboxCase] + from, m);
    off(stI_, S_N, in);    steering_.process(in, S_N, out[SteeringCase] + from, m);
    for (int sd = 0; sd < 2; ++sd) { in[0] = brk_[sd] + from; brakeB_[sd].process(in, 1, out[BrakeL + sd] + from, m); }
    off(lk_, 3, in);       linkage_.process(in, 3, out[Linkage] + from, m);
    in[0] = lkSum_ + from; gearboxLever_.process(in, 1, out[Linkage] + from, m);
    for (int sd = 0; sd < 2; ++sd) { in[0] = cpl_[sd] + from; couplingB_[sd].process(in, 1, out[CouplingL + sd] + from, m); }
    off(mc_, 2, in);       clutchB_.process(in, 2, out[MainClutch] + from, m);
    for (int k = from; k < n; ++k) out[MainClutch][k] *= caseTr_;      // plates' own ringing, inside the closed case
    for (int sd = 0; sd < 2; ++sd) {
        off(fd_[sd], 3, in); finalB_[sd].process(in, 3, out[FinalDriveL + sd] + from, m);
        in[0] = side_[sd] + from; sideB_[sd].process(in, 1, out[FinalDriveL + sd] + from, m);   // + hull side plate
    }
    in[0] = mount_ + from; hull_.process(in, 1, out[HullFront] + from, m);
    started_ = true;
}

}  // namespace dt
}  // namespace tanksnd
