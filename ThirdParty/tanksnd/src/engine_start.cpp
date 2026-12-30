// Port of tank_track_sound/engine_start/estart/model.py (simulate) and
// acoustics.py (intake_sound, electric/inertia starter, stand-ins).
#include "tanksnd/engine_start.hpp"
#include <algorithm>
#include <cmath>

namespace tanksnd {
namespace {
constexpr double R_AIR = 287.0, KAPPA = 1.35, P_AMB = 101325.0, T_AMB = 288.0, RHO = 1.2;
constexpr double DT = 1.0 / FS;
inline double pymod(double a, double b) { double r = std::fmod(a, b); if (r < 0) r += b; return r; }
inline double clip(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

inline double psi(double pr, double k) {
    const double crit = std::pow(2.0 / (k + 1.0), k / (k - 1.0));
    if (pr < crit) pr = crit;
    if (pr > 1.0) pr = 1.0;
    return std::sqrt(2.0 * k / (k - 1.0) * (std::pow(pr, 2.0 / k) - std::pow(pr, (k + 1.0) / k)));
}
inline double orifice(double area, double p1, double T1, double p2, double T2) {
    if (area <= 0.0) return 0.0;
    if (p1 >= p2) return area * p1 / std::sqrt(R_AIR * T1) * psi(p2 / p1, KAPPA);
    return -area * p2 / std::sqrt(R_AIR * T2) * psi(p1 / p2, KAPPA);
}
inline double lift(double a, double aOpen, double dur) {
    double u = pymod(a - aOpen, 720.0);
    if (u >= dur) return 0.0;
    double s = std::sin(PI * u / dur);
    return s * s;
}
}  // namespace

// Source positions (see sourcePosition). Defaults = the baked values of 2026-12-22.
static std::array<std::array<double, 3>, 8> g_positions = {{
    {-3.3, 0.45, 1.87}, {-3.3, -0.45, 1.87}, {-3.7, 0.45, 1.87}, {-3.7, -0.45, 1.87},
    {-3.5, 0.0, 1.87}, {-4.388, 0.0, 1.2}, {-4.84, 0.0, 1.98}, {-3.6, 0.0, 1.86}}};

void EngineStartParams::load(const Json& root) {
    auto g = [&](const char* k) { return root.get(std::string("params.") + k); };
    bore = g("engine.bore"); stroke = g("engine.stroke"); rod = g("engine.conrod_length"); cr = g("engine.compression_ratio");
    ivo = g("engine.ivo_btdc"); ivc = g("engine.ivc_abdc"); evo = g("engine.evo_bbdc"); evc = g("engine.evc_atdc");
    dvIn = g("engine.intake_valve_diameter"); dvEx = g("engine.exhaust_valve_diameter"); lift = g("engine.valve_lift"); cd = g("engine.valve_cd");
    spark = g("engine.spark_btdc"); wdur = g("engine.wiebe_duration"); wa = g("engine.wiebe_a"); wm = g("engine.wiebe_m");
    lhv = g("engine.fuel_lhv"); afrStart = g("engine.afr_start"); afrIdle = g("engine.afr_idle"); etaC = g("engine.combustion_efficiency");
    tCold = g("engine.friction_torque_cold"); tWarm = g("engine.friction_torque_warm"); tLin = g("engine.friction_speed_coeff");
    J = g("engine.inertia"); idleRpm = g("engine.idle_rpm");
    if (root["derived"].has("positions")) {
        const Json& P = root.at("derived.positions");
        for (int s = 0; s < IntakeStartSound::COUNT; ++s) {
            auto v = P.at(IntakeStartSound::sourceName(s)).numArray();
            for (int i = 0; i < 3; ++i) g_positions[s][i] = v[size_t(i)];
        }
    }
    auto off = root.at("derived.firing_offsets_deg").numArray();
    auto carbs = root.at("derived.carb_of_cylinder").numArray();
    for (int c = 0; c < 12; ++c) { fireOff[c] = off[c]; carb[c] = int(carbs[c]); }
    Vm = g("intake.plenum_volume"); AthMax = g("intake.throttle_area_max"); thIdle = g("intake.throttle_idle");
    govP = g("intake.idle_gov_p"); govI = g("intake.idle_gov_i"); throttleStart = g("intake.throttle_start");
    ductLen = g("intake.duct_length"); cleanerVol = g("intake.cleaner_volume"); outletLen = g("intake.outlet_length");
    ductDia = g("intake.duct_diameter"); hissGain = g("intake.hiss_gain"); cylPerCarb = int(g("intake.cylinders_per_carb"));
    sePower = g("starter_electric.power"); seFree = g("starter_electric.free_speed"); seRatio = g("starter_electric.pinion_ratio");
    sePinion = int(g("starter_electric.pinion_teeth")); seSegments = int(g("starter_electric.commutator_segments"));
    siCrank = g("starter_inertia.crank_rpm"); siUp = g("starter_inertia.step_up_ratio"); siJ = g("starter_inertia.flywheel_inertia");
    siRatio = g("starter_inertia.engage_ratio"); siTc = g("starter_inertia.clutch_torque");
    siMenPower = g("starter_inertia.men_power"); siMenTorque = g("starter_inertia.men_torque"); siLoss = g("starter_inertia.loss_time");
    auto teeth = root.at("derived.inertia_gear_teeth").numArray();
    auto st = root.at("derived.inertia_stage_ratios").numArray();
    for (int i = 0; i < 3; ++i) { siTeeth[i] = int(teeth[i]); siStage[i] = st[i]; }
}

// ---------------------------------------------------------------- starter
StarterModel::Out StarterModel::pre(int cmd, double w, double J, double gas, double friction) {
    const EngineStartParams& p = *p_;
    Out o;
    o.jEff = J;
    const double seWfree = p.seFree * 2 * PI / 60;
    const double seTstall = p.sePower * 6.75 / seWfree;
    if (cmd == STARTER_ELECTRIC) {
        double wm = w * p.seRatio;
        if (wm < seWfree) { double q = 1 - wm / seWfree; o.torque = seTstall * q * q * p.seRatio * 0.85; }
        o.starterRpm = std::max(wm, 0.0) * 60 / (2 * PI);
    }
    if (cmd == STARTER_INERTIA_SPIN) {
        // the men: as much torque as their arms give, then as much power, and no faster than siCrank
        const double wc = wf_ / p.siUp;
        const double hold = clip((1.0 - wc * 60.0 / (2 * PI) / p.siCrank) / 0.05, 0.0, 1.0);
        const double men = std::min(p.siMenTorque, p.siMenPower / std::max(wc, 1e-3)) * hold * (1.0 + 0.3 * std::cos(2 * phi_));
        wf_ += (men / p.siUp / p.siJ - wf_ / p.siLoss) * DT;
        phi_ += wc * DT;
    } else if (cmd == STARTER_INERTIA_ENGAGE) {
        double we = w * p.siRatio;
        if (wf_ > we + 0.5) {
            o.torque = p.siTc;
            wf_ -= (p.siTc / p.siRatio / p.siJ + wf_ / p.siLoss) * DT;
            o.slipRpm = (wf_ - we) * 60 / (2 * PI);
        } else if (wf_ > 1.0 && we <= wf_ + 0.5 && gas < friction) {
            o.jEff = J + p.siJ * p.siRatio * p.siRatio;
            o.locked = true;
            wf_ = w * p.siRatio;
        } else {
            wf_ -= wf_ / p.siLoss * DT;                     // the engine is faster: the clutch runs free
        }
    } else {
        wf_ -= wf_ * DT / p.siLoss;
    }
    if ((cmd >= STARTER_INERTIA_SPIN || wf_ > 0) && cmd != STARTER_ELECTRIC) o.starterRpm = wf_ * 60 / (2 * PI);
    return o;
}

// ---------------------------------------------------------------- engine
void EngineStandin::init(const EngineStartParams& p, uint64_t seed, double omega0, double theta0, double warm,
                         const std::vector<double>* uniforms) {
    p_ = &p;
    if (uniforms && !uniforms->empty()) u_ = *uniforms;
    else { Rng r(seed); u_.resize(5000); for (auto& v : u_) v = r.uniform(); }
    restart(omega0, theta0, warm);
}

void EngineStandin::restart(double omega0, double theta0, double warm) {
    const EngineStartParams& p = *p_;
    starter_.init(p);
    th_ = theta0; w_ = omega0; warm_ = warm; integ_ = 0; pcMax_ = 0; i_ = 0; kU_ = 0; first_ = true;
    const double Ap = PI * p.bore * p.bore / 4, Vd = Ap * p.stroke, Vc = Vd / (p.cr - 1.0);
    for (int c = 0; c < 12; ++c) {
        pC_[c] = P_AMB; mC_[c] = P_AMB * Vc * 2 / (R_AIR * T_AMB); Q_[c] = 0; prime_[c] = 0;
        fireOff_[c] = p.fireOff[c]; carb_[c] = p.carb[c];
        prevLocal_[c] = pymod(th_ - fireOff_[c], 720.0);
    }
    for (auto& v : pM_) v = omega0 < 1.0 ? P_AMB : P_AMB * 0.3;
}

void EngineStandin::process(const double* thrCmd, const int* stCmd, const int* ignition, const double* rpmTarget,
                            int n, EngineFrame& out) {
    ScopedNoDenormals ftz_;
    const EngineStartParams& p = *p_;
    const double Ap = PI * p.bore * p.bore / 4, r = p.stroke / 2, Vd = Ap * p.stroke, Vc = Vd / (p.cr - 1.0);
    const double aIv = 360.0 - p.ivo, durIv = 180.0 + p.ivo + p.ivc;
    const double aEv = 180.0 - p.evo, durEv = 180.0 + p.evo + p.evc;
    const double AinMax = p.cd * PI * p.dvIn * p.lift, AexMax = p.cd * PI * p.dvEx * p.lift;
    const double aIvc = pymod(aIv + durIv, 720.0);
    const int nu = int(u_.size());
    out.n = n; out.nEv = 0;
    if (first_) { thrEff_ = thrCmd[0] >= 0.0 ? thrCmd[0] : p.thIdle; }
    for (int j = 0; j < n; ++j) {
        const double rpm = w_ * 60.0 / (2 * PI);
        double thr;
        if (thrCmd[j] >= 0.0) { thr = thrCmd[j]; integ_ = 0.0; }
        else {
            double tgt = rpmTarget ? rpmTarget[j] : p.idleRpm;
            double err = (tgt - rpm) / 800.0;
            // anti-windup (2026-12-17, as estart/model.py): while the throttle
            // sits on its lower stop (0.002) and the error is negative, stop
            // integrating, so the integrator does not pile up below idle after a blip.
            if (!(p.thIdle + p.govP * err + integ_ <= 0.002 && err < 0.0)) integ_ += err * DT * p.govI;
            if (integ_ < -p.thIdle) integ_ = -p.thIdle;
            thr = p.thIdle + p.govP * err + integ_;
            if (thr < 0.002) thr = 0.002;
        }
        thrEff_ += (thr - thrEff_) * DT / 0.12;
        const double Ath = thrEff_ * p.AthMax;
        out.throttle[j] = thrEff_;
        double Tgas = 0.0, mdotCarb[4] = {0, 0, 0, 0}, mex[2] = {0, 0};
        for (int c = 0; c < 12; ++c) {
            const double a = pymod(th_ - fireOff_[c], 720.0);
            const double ar = a * PI / 180.0, s = std::sin(ar);
            const double sq = std::sqrt(p.rod * p.rod - r * r * s * s);
            const double x = r * (1 - std::cos(ar)) + p.rod - sq;
            const double dxda = r * s * (1 + r * std::cos(ar) / sq);
            const double V = Vc + Ap * x, dV = Ap * dxda * w_;
            if (first_ && j == 0) mC_[c] = pC_[c] * V / (R_AIR * T_AMB);
            const double Tc = pC_[c] * V / (mC_[c] * R_AIR);
            const double Ain = AinMax * lift(a, aIv, durIv), Aex = AexMax * lift(a, aEv, durEv);
            const int k = carb_[c];
            double mi = orifice(Ain, pM_[k], T_AMB, pC_[c], Tc);
            double me = orifice(Aex, pC_[c], Tc, P_AMB * (1.0 + 0.04 * std::min(rpm / 800.0, 1.5)), 850.0);
            const double lim = 0.3 * mC_[c] / DT;
            mi = clip(mi, -lim, lim); me = clip(me, -lim, lim);
            const double prev = prevLocal_[c];
            if (prev < aIvc && a >= aIvc) {
                double speedOk = clip((rpm - 40.0) / 160.0, 0.0, 1.0);
                double pFire = speedOk * (0.25 + 0.75 * prime_[c]);
                int fired;
                if (ignition[j] > 0 && u_[kU_ % nu] < pFire) {
                    double afr = p.afrStart + (p.afrIdle - p.afrStart) * warm_;
                    Q_[c] = p.etaC * mC_[c] / (1.0 + afr) * p.lhv;
                    Q_[c] *= 0.94 + 0.12 * u_[(kU_ + 2500) % nu];
                    fired = 1;
                } else { Q_[c] = 0.0; fired = 0; }
                ++kU_;
                if (ignition[j] > 0 && rpm > 30.0) prime_[c] = std::min(1.0, prime_[c] + 0.34);
                if (out.nEv < int(out.evSample.size())) {
                    out.evSample[out.nEv] = j; out.evCyl[out.nEv] = c + 1; out.evFired[out.nEv] = fired; ++out.nEv;
                }
            }
            prevLocal_[c] = a;
            double dQ = 0.0;
            if (Q_[c] > 0.0) {
                double u = pymod(a + p.spark, 720.0) / p.wdur;
                if (u < 1.0) {
                    double xb = p.wa * (p.wm + 1) * std::pow(u, p.wm) * std::exp(-p.wa * std::pow(u, p.wm + 1)) / p.wdur;
                    dQ = Q_[c] * xb * w_ * 180.0 / PI;
                }
            }
            const double dm = mi - me;
            const double hIn = mi > 0 ? T_AMB : Tc, hEx = me > 0 ? Tc : 850.0;
            const double dp = (-KAPPA * pC_[c] * dV + (KAPPA - 1.0) * dQ + KAPPA * R_AIR * (mi * hIn - me * hEx)) / V;
            pC_[c] += dp * DT;
            mC_[c] += dm * DT;
            if (mC_[c] < 1e-6) mC_[c] = 1e-6;
            if (pC_[c] < 2000.0) pC_[c] = 2000.0;
            if (pC_[c] > pcMax_) pcMax_ = pC_[c];
            Tgas += (pC_[c] - P_AMB) * Ap * dxda;
            mdotCarb[k] += mi;
            mex[c / 6] += me;
        }
        for (int k = 0; k < 4; ++k) {
            double mth = orifice(Ath, P_AMB, T_AMB, pM_[k], T_AMB);
            pM_[k] += R_AIR * T_AMB / p.Vm * (mth - mdotCarb[k]) * DT;
            if (pM_[k] < 3000.0) pM_[k] = 3000.0;
            out.mdotThrottle[k][j] = mth;
            out.pPlenum[k][j] = pM_[k];
        }
        const double Tf = (p.tCold + (p.tWarm - p.tCold) * warm_) + p.tLin * rpm;
        const int cmd = stCmd[j];
        StarterModel::Out so = starter_.pre(cmd, w_, p.J, Tgas, Tf);
        const double tf = w_ > 0.05 ? Tf : std::min(Tf, std::fabs(Tgas + so.torque));
        const double sgn = (w_ + 1e-9) > 0 ? 1.0 : ((w_ + 1e-9) < 0 ? -1.0 : 0.0);
        const double acc = (Tgas + so.torque - sgn * tf) / so.jEff;
        starter_.post(cmd, so, w_ + acc * DT);
        w_ += acc * DT;
        if (w_ < 0.0) w_ = 0.0;
        th_ = pymod(th_ + w_ * DT * 180.0 / PI, 720.0);
        out.rpm[j] = w_ * 60.0 / (2 * PI);
        out.starterTorque[j] = so.torque;
        out.starterRpm[j] = so.starterRpm;
        out.slipRpm[j] = so.slipRpm;
        out.starterCmd[j] = cmd;
        out.mdotExhaustBank[0][j] = mex[0];
        out.mdotExhaustBank[1][j] = mex[1];
        ++i_;
    }
    first_ = false;
}

// ---------------------------------------------------------------- sound
const char* IntakeStartSound::sourceName(int s) {
    static const char* n[] = {"carb1", "carb2", "carb3", "carb4", "hiss", "starter", "exhaust_standin", "valvetrain_standin"};
    return (s >= 0 && s < COUNT) ? n[s] : "?";
}

std::array<double, 3> IntakeStartSound::sourcePosition(int s) {
    // Common vehicle frame (tank_common/vehicle_frame.yaml): X forward from the first
    // road-wheel axle, Y left from the hull centre line, Z up from the ground (m).
    // Filled by EngineStartParams::load from engine_start.json derived.positions
    // (2026-12-17 T6; was hard coded at Z 1.95, the old deck height).
    if (s >= 0 && s < COUNT) return g_positions[s];
    return {0, 0, 0};
}

void IntakeStartSound::init(const EngineStartParams& p, StarterKind kind, uint64_t seed) {
    p_ = &p; kind_ = kind; rng_.reseed(seed * 7 + 3);
    const double A = PI * p.ductDia * p.ductDia / 4;
    fBox_ = C_AIR / (2 * PI) * std::sqrt(A / (p.cleanerVol * (p.outletLen + 0.03)));
    const int d1 = std::max(int(p.ductLen / C_AIR * FS), 2), d2 = std::max(int(p.outletLen / C_AIR * FS), 2);
    for (int k = 0; k < 4; ++k) {
        t1_[k].init(d1, 0.55, 0.995);
        t2_[k].init(d2, 0.45, 0.995);
        hp_[k] = butterHigh(2, 15.0);
        lpA_[k] = butterLow(1, std::max(fBox_ * 3, 200.0));
        lpB_[k] = butterLow(2, fBox_);
        c1_[k] = c2_[k] = 0;
    }
    hissBp_ = butterBand(2, 1800, 9000);
    hissEnv_ = butterLow(1, 30.0);
    for (int b = 0; b < 2; ++b) {
        tEx_[b].init(int(1.6 / 520 * FS), 0.5, 0.99);
        exHp_[b] = butterHigh(2, 15.0);
        exLp_[b] = butterLow(2, 1200);
    }
    ex1_ = ex2_ = 0;
    brush_ = butterBand(2, 2500, 8000);
    starterLp_ = kind == Electric ? butterLow(2, 6000) : butterLow(2, 7000);
    hum_ = butterBand(2, 300, 3000);
    squeal_ = butterBand(2, 1200, 4200);
    clunkBp_ = butterBand(2, 800, 7000);
    tailBp_ = butterBand(2, 1500, 6000);
    ph_ = crank_ = sqPh_ = 0; prevCmd_ = 0; i_ = 0;
    clunks_.init(size_t(0.25 * FS) * 2 + BLOCK * 2);
    ticks_.init(4096);
    scratch_.assign(size_t(0.25 * FS) + 8, 0.0);
    rClosedSmooth_ = 0.92;
}

void IntakeStartSound::clunk(double t, double amp, const double* freqs, int nf) {
    // acoustics._clunk: decaying sines with random phase and level + a short noise burst.
    const int L = int(0.25 * FS);
    double* y = scratch_.data();
    double ph[6], g[6];
    for (int q = 0; q < nf; ++q) { ph[q] = rng_.uniform() * 6; g[q] = rng_.uniform(0.5, 1); }
    clunkBp_.reset();
    for (int s = 0; s < L; ++s) {
        double tt = s / FS, v = 0;
        for (int q = 0; q < nf; ++q) v += std::sin(2 * PI * freqs[q] * tt + ph[q]) * std::exp(-tt * freqs[q] / 25.0) * g[q];
        v += clunkBp_.tick(rng_.normal()) * std::exp(-tt / 0.004) * 0.6;
        y[s] = amp * v;
    }
    clunks_.add(y, size_t(L), t, 1.0);
}

void IntakeStartSound::process(const EngineFrame& f, float* const* out) {
    ScopedNoDenormals ftz_;
    const EngineStartParams& p = *p_;
    const int n = f.n;
    double tmp[COUNT][BLOCK];
    for (int s = 0; s < COUNT; ++s) for (int j = 0; j < n; ++j) tmp[s][j] = 0;

    // ---- intake per carburettor; radiated by central difference (1 sample late)
    for (int j = 0; j < n; ++j) {
        double thr = clip(f.throttle[j], 0, 1);
        rClosedSmooth_ += ((0.92 - 0.3 * thr) - rClosedSmooth_) * (1.0 / (0.5 * FS));
        const double rc = fixedRClosed_ >= 0 ? fixedRClosed_ : rClosedSmooth_;
        double env = 0;
        for (int k = 0; k < 4; ++k) {
            const double mth = f.mdotThrottle[k][j];
            const double u = hp_[k].tick(mth / RHO);
            const double a = t1_[k].tick(u, rc);
            const double b = lpA_[k].tick(a) * 0.7 + lpB_[k].tick(a) * 0.3;
            const double c = t2_[k].tick(b, 0.5);
            tmp[Carb1 + k][j] = RHO / (4 * PI) * (c - c2_[k]) * 0.5 * FS;
            c2_[k] = c1_[k]; c1_[k] = c;
            double drop = clip(1 - f.pPlenum[k][j] / 101325.0, 0, 1);
            env += mth * drop * std::sqrt(drop);
        }
        tmp[Hiss][j] = hissBp_.tick(rng_.normal()) * hissEnv_.tick(env) * 0.5 * p.hissGain;
    }
    // c2_/c1_ hold x[i-2], x[i-1]: output at i is (x[i] - x[i-2]) / 2, i.e. gradient at i-1.

    // ---- starter
    for (int j = 0; j < n; ++j) {
        const int cmd = f.starterCmd[j];
        const double tEv = j;
        if (kind_ == Electric) {
            if (cmd == STARTER_ELECTRIC && prevCmd_ != STARTER_ELECTRIC) {
                static const double a[4] = {210, 540, 1220, 2650}, b[4] = {780, 1900, 3400, 5200};
                clunk(tEv, 0.9, a, 4);
                clunk(tEv + int(0.045 * FS), 1.3, b, 4);
            }
            if (cmd != STARTER_ELECTRIC && prevCmd_ == STARTER_ELECTRIC) {
                static const double a[4] = {180, 460, 1500, 3100};
                clunk(tEv, 0.7, a, 4);
                // pinion run-down rattle
                const int L = int(0.25 * FS);
                tailBp_.reset();
                for (int s = 0; s < L; ++s) scratch_[s] = tailBp_.tick(rng_.normal()) * std::exp(-(s / FS) / 0.06) * 0.3;
                clunks_.add(scratch_.data(), size_t(L), tEv, 1.0);
            }
            const double rpmM = f.starterRpm[j], load = std::fabs(f.starterTorque[j]) / 800.0;
            const bool on = rpmM > 1 || load > 0;
            ph_ += rpmM / 60.0 / FS;
            double whine = 0.6 * std::sin(2 * PI * p.seSegments * ph_) + 0.5 * std::sin(2 * PI * p.sePinion * ph_)
                         + 0.25 * std::sin(2 * PI * 2 * p.sePinion * ph_) + 0.15 * std::sin(2 * PI * ph_);
            whine *= (0.25 + load) * (on ? 1 : 0);
            const double brush = brush_.tick(rng_.normal()) * 0.15 * (on ? 1 : 0) * (0.3 + load);
            tmp[Starter][j] = starterLp_.tick(whine + brush);
        } else {
            double sig = 0;
            if (cmd == STARTER_INERTIA_ENGAGE && prevCmd_ != STARTER_INERTIA_ENGAGE) {
                static const double a[4] = {320, 880, 2100, 4300}; clunk(tEv, 1.5, a, 4);
            }
            if (cmd == STARTER_INERTIA_SPIN && prevCmd_ == STARTER_OFF) {
                static const double a[3] = {600, 1700, 3900}; clunk(tEv, 0.4, a, 3);
            }
            if (cmd == STARTER_OFF && prevCmd_ == STARTER_INERTIA_ENGAGE) {
                static const double a[3] = {250, 700, 1900}; clunk(tEv, 0.6, a, 3);
            }
            const double rpmF = f.starterRpm[j];
            ph_ += rpmF / 60.0 / FS;
            crank_ += rpmF / p.siUp / 60.0 / FS;
            double whine = 0;
            for (int q = 0; q < 3; ++q) {
                const double z = p.siTeeth[q] * p.siStage[q], fz = z * rpmF / 60.0;
                whine += std::sin(2 * PI * z * ph_) * fz * fz / (fz * fz + 600.0 * 600.0);      // a case of 9 cm radius: ka = 1 at 600 Hz
            }
            const double lvl = clip(rpmF / 10000.0, 0, 1.2);
            const double cc = std::cos(2 * PI * 2 * crank_);
            whine *= std::pow(lvl, 1.5) * (0.7 + 0.3 * cc * cc);
            const double hum = hum_.tick(rng_.normal()) * 0.08 * lvl;
            const double slip = f.slipRpm[j], ks = clip(slip / 3000.0, 0, 1);
            sqPh_ += (1800 + 0.1 * slip) / FS;
            const double squeal = squeal_.tick(rng_.normal()) * ks * 0.6 + 0.25 * std::sin(2 * PI * sqPh_) * ks;
            sig = whine * 0.5 + hum + squeal;
            tmp[Starter][j] = sig;   // low-passed below together with the clunks
        }
        prevCmd_ = cmd;
    }
    if (kind_ == Electric) {
        double cl[BLOCK];
        clunks_.read(cl, n);
        for (int j = 0; j < n; ++j) tmp[Starter][j] = (tmp[Starter][j] + cl[j]) * 0.64;
    } else {
        double cl[BLOCK];
        clunks_.read(cl, n);
        for (int j = 0; j < n; ++j) tmp[Starter][j] = starterLp_.tick(tmp[Starter][j] + cl[j]) * 0.4;
    }

    // ---- stand-ins: exhaust and valvetrain ticks (replaced by engine sound v1)
    for (int j = 0; j < n; ++j) {
        double o = 0;
        for (int b = 0; b < 2; ++b) o += exLp_[b].tick(tEx_[b].tick(exHp_[b].tick(f.mdotExhaustBank[b][j] / 0.45), 0.7));
        tmp[ExhaustStandin][j] = RHO / (4 * PI) * (o - ex2_) * 0.5 * FS * 0.6;
        ex2_ = ex1_; ex1_ = o;
    }
    for (int e = 0; e < f.nEv; ++e) {
        const int s = f.evSample[e];
        const double a = 0.02 + 0.00002 * f.rpm[s], fr = rng_.uniform(2500, 4500);
        double y[400];
        for (int q = 0; q < 400; ++q) { double tt = q / FS; y[q] = a * std::sin(2 * PI * fr * tt) * std::exp(-tt / 0.0015) * 8.0; }
        ticks_.add(y, 400, double(s), 1.0);
    }
    ticks_.read(tmp[ValvetrainStandin], n);

    for (int s = 0; s < COUNT; ++s)
        if (out[s]) for (int j = 0; j < n; ++j) out[s][j] = float(tmp[s][j]);
    i_ += n;
}

}  // namespace tanksnd
