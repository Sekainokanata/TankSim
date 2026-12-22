// Auxiliary unit sounds: port of tank_aux_sound/auxsound (fan.py, turret.py,
// generator.py, dsp.py). See include/tanksnd/auxiliary.hpp for what is exact
// and what is statistical.
#include "tanksnd/auxiliary.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace tanksnd {
namespace auxil {

namespace {
constexpr double TWO_PI = 2.0 * PI;

double numOf(const Json& n) {
    if (n.isObject() && n.has("value")) return numOf(n["value"]);
    if (n.isString()) return std::strtod(n.str().c_str(), nullptr);
    return n.num();
}

Biquad biquadRow(const Json& row) {
    Biquad b;
    const double a0 = row[3].num();
    b.b0 = row[0].num() / a0; b.b1 = row[1].num() / a0; b.b2 = row[2].num() / a0;
    b.a1 = row[4].num() / a0; b.a2 = row[5].num() / a0;
    return b;
}

// sqrt(sum h^2) of a filter (output rms for unit white noise in)
double noiseGain(Sos s) {
    s.reset();
    double e = 0;
    for (int i = 0; i < int(4 * FS); ++i) { double y = s.tick(i == 0 ? 1.0 : 0.0); e += y * y; }
    return std::sqrt(e);
}

void bankInit(ModalBankMulti& b, const Json& bank, const std::vector<std::string>& pts, double scale) {
    std::vector<std::vector<double>> G;
    for (auto& p : pts) G.push_back(bank["points"][p].numArray());
    b.init(bank["f"].numArray(), bank["eta"].numArray(), bank["rad"].numArray(), G, scale);
}

// Only the modes whose group is in [gLo, gHi] (modal.Bank.respond(groups=...)).
// 2026-12-17 (T6, review v2 T3): turret ring = group 0, turret shell = groups 1..4.
void bankInitGroups(ModalBankMulti& b, const Json& bank, const std::vector<std::string>& pts, double scale,
                    int gLo, int gHi) {
    const std::vector<double> f = bank["f"].numArray(), eta = bank["eta"].numArray(), rad = bank["rad"].numArray();
    const std::vector<double> grp = bank["group"].numArray();
    std::vector<size_t> keep;
    for (size_t i = 0; i < f.size(); ++i)
        if (int(grp[i]) >= gLo && int(grp[i]) <= gHi) keep.push_back(i);
    auto pick = [&](const std::vector<double>& v) {
        std::vector<double> o;
        for (size_t i : keep) o.push_back(v.size() == 1 ? v[0] : v[i]);
        return o;
    };
    std::vector<std::vector<double>> G;
    for (auto& p : pts) G.push_back(pick(bank["points"][p].numArray()));
    b.init(pick(f), pick(eta), pick(rad), G, scale);
}

inline double clip(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

// dsp.log_parabola_bands for one block: total power over the 29 bands,
// dB = -curv * log2(f / f_peak)^2, normalised to the total.
void logParabola(const double* fc, double total, double fPeak, double curv, double* out) {
    fPeak = std::max(fPeak, 1.0);
    double w[29], s = 0;
    for (int i = 0; i < 29; ++i) {
        double oc = std::log2(fc[i] / fPeak);
        w[i] = std::pow(10.0, -curv * oc * oc / 10);
        s += w[i];
    }
    for (int i = 0; i < 29; ++i) out[i] = w[i] / s * total;
}

// dsp.db_at: amplitude factor rising in log f from lf_db (300 Hz) to hf_db (4 kHz)
inline double dbAt(double f, double lfDb, double hfDb) {
    double x = clip(std::log(std::max(f, 1.0) / 300.0) / std::log(4000.0 / 300.0), 0, 1);
    return std::pow(10.0, -(lfDb + (hfDb - lfDb) * x) / 20);
}

// dsp.crossings for one sample pair: fractional position in [0, 1] after
// sample a where the phase (in counts) crosses an integer, or -1.
inline double crossing(double a, double b) {
    if (std::floor(a) == std::floor(b)) return -1.0;
    double target = b > a ? std::floor(b) : std::floor(a);
    double d = b != a ? b - a : 1.0;
    return clip((target - a) / d, 0, 1);
}
}  // namespace

// ------------------------------------------------------------------ params
void AuxParams::load(const Json& j) {
    root = j;
    rhoC = root["rho_c"].num();
    cAir = p("common", "c_air");
}

double AuxParams::p(const char* sect, const char* key) const { return numOf(root["params"][sect][key]); }

std::vector<double> AuxParams::pa(const char* sect, const char* key) const {
    const Json* n = &root["params"][sect][key];
    if (n->isObject() && n->has("value")) n = &(*n)["value"];
    std::vector<double> v;
    for (size_t i = 0; i < n->size(); ++i) v.push_back(numOf((*n)[i]));
    return v;
}

// ------------------------------------------------------------ band noise
void BandNoise29::init(const AuxParams& P, int nSets, uint64_t seed) {
    nSets_ = std::min(nSets, MAX_SETS);
    rng_.reseed(seed);
    const Json& B = P.root["bands"];
    for (int i = 0; i < NB; ++i) {
        unit_[i] = B["unit"][size_t(i)].num();
        f_[i][0] = biquadRow(B["sos"][size_t(i)][0]);
        f_[i][1] = biquadRow(B["sos"][size_t(i)][1]);
    }
    std::memset(gPrev_, 0, sizeof gPrev_);
    std::memset(gCur_, 0, sizeof gCur_);
    first_ = true;
}

void BandNoise29::setPower(int s, const double* pw) {
    for (int i = 0; i < NB; ++i) gCur_[s][i] = std::sqrt(std::max(pw[i], 0.0) / unit_[i]);
}

void BandNoise29::process(double* const* out, int n) {
    if (first_) { std::memcpy(gPrev_, gCur_, sizeof gPrev_); first_ = false; }
    for (int k = 0; k < n; ++k) x_[k] = rng_.normal();
    const double inv = 1.0 / BLOCK;
    // four bands per pass: independent recursions side by side (the serial
    // latency of one biquad chain would otherwise dominate)
    int idx[NB], m = 0;
    for (int i = 0; i < NB; ++i) {
        bool any = false;
        for (int s = 0; s < nSets_; ++s) any = any || gPrev_[s][i] != 0.0 || gCur_[s][i] != 0.0;
        if (any) idx[m++] = i;              // a silent band's state just pauses
    }
    for (int q = 0; q < m; q += 4) {
        const int c = std::min(4, m - q);
        Biquad* f[4][2];
        for (int j = 0; j < 4; ++j) { const int i = idx[q + (j < c ? j : 0)]; f[j][0] = &f_[i][0]; f[j][1] = &f_[i][1]; }
        Biquad a0 = *f[0][0], a1 = *f[0][1], b0 = *f[1][0], b1 = *f[1][1];
        Biquad c0 = *f[2][0], c1 = *f[2][1], d0 = *f[3][0], d1 = *f[3][1];
        for (int k = 0; k < n; ++k) {
            const double x = x_[k];
            y4_[0][k] = a1.tick(a0.tick(x));
            y4_[1][k] = b1.tick(b0.tick(x));
            y4_[2][k] = c1.tick(c0.tick(x));
            y4_[3][k] = d1.tick(d0.tick(x));
        }
        Biquad* src[4][2] = {{&a0, &a1}, {&b0, &b1}, {&c0, &c1}, {&d0, &d1}};
        for (int j = 0; j < c; ++j) { *f[j][0] = *src[j][0]; *f[j][1] = *src[j][1]; }
        for (int j = 0; j < c; ++j) {
            const int i = idx[q + j];
            for (int s = 0; s < nSets_; ++s) {
                const double g0 = gPrev_[s][i], dg = (gCur_[s][i] - g0) * inv;
                double* o = out[s];
                const double* y = y4_[j];
                for (int k = 0; k < n; ++k) o[k] += y[k] * (g0 + dg * double(k + 1));
            }
        }
    }
    std::memcpy(gPrev_, gCur_, sizeof gPrev_);
}

void LowpassNoise::init(double fc, double fs) {
    a = std::exp(-2 * PI * fc / fs);
    const double var = std::pow(1 - a, 4) * (1 + a * a) / std::pow(1 - a * a, 3);
    g = 1.0 / std::sqrt(var);
    y1 = y2 = 0;
}

void HalfSinePulses::add(double s0, double amp, double dur) {
    const int L = std::max(int(std::ceil(dur * FS)) + 2, 3);
    const double i0 = std::floor(s0);
    for (int k = 0; k < L; ++k) {
        const double idx = i0 + k;
        if (idx < 0) continue;
        const double tt = (idx - s0) / FS;
        if (tt < 0 || tt > dur) continue;
        oa_.addSample(idx, amp * std::sin(PI * clip(tt / dur, 0, 1)));
    }
}

// ------------------------------------------------------------ cooling fans
void CoolingFans::init(const AuxParams& P, int stage, uint64_t seed) {
    P_ = &P;
    const Json& F = P.root["fan"];
    B_ = int(P.p("fan", "blades"));
    std::vector<double> sg = P.pa("fan", "distortion");
    K_ = int(std::min<size_t>(sg.size(), 8));
    for (int k = 0; k < K_; ++k) sigma_[k] = sg[size_t(k)];
    nRef_ = F["n_ref"].num(); aAnn_ = F["a_ann"].num(); kAero_ = F["k_aero"].num(); iTail_ = F["i_tail"].num();
    qRef_ = P.p("fan", "ref_flow"); dpRef_ = P.p("fan", "ref_dp");
    J_ = 2 * P.p("fan", "inertia") + 0.01;
    cap_ = P.p("fan", "clutch_capacity");
    aEng_ = std::exp(-1.0 / (P.p("fan", "clutch_ramp") / 3 * FS));
    std::vector<double> fl = P.pa("fan", "ratio_flange");
    flange_[0] = fl[0]; flange_[1] = fl[1];
    lws_ = P.p("fan", "Lws"); peakRatio_ = P.p("fan", "broadband_peak_ratio"); curv_ = P.p("fan", "broadband_curvature");
    gArea_ = P.p("fan", "grille_open_area"); gBar_ = P.p("fan", "grille_bar"); gK_ = P.p("fan", "grille_K");
    split_ = P.p("fan", "split_outlet");
    jitD_ = P.p("fan", "tone_jitter_depth"); jitP_ = P.p("fan", "tone_phase_jitter");
    gIlHf_ = P.p("fan", "grille_il_hf"); rIlLf_ = P.p("fan", "radiator_il_lf"); rIlHf_ = P.p("fan", "radiator_il_hf");
    clutchNoise_ = P.p("fan", "clutch_noise");
    const double turbDb = P.p("fan", "radiator_turb_db");
    for (int i = 0; i < 29; ++i) {
        fc_[i] = P.root["bands"]["fc"][size_t(i)].num();
        double x = clip(std::log(fc_[i] / 300.0) / std::log(4000.0 / 300.0), 0, 1);
        shOut_[i] = std::pow(10.0, -(0.3 + (gIlHf_ - 0.3) * x) / 10);
        double turb = (fc_[i] > 100 && fc_[i] < 1000) ? std::pow(10.0, turbDb / 10) : 1.0;
        shIn_[i] = std::pow(10.0, -(rIlLf_ + (rIlHf_ - rIlLf_) * x) / 10) * turb;
    }
    zs_ = P.pa("fan", "gear_teeth_shaft")[0];
    zf_ = P.pa("fan", "gear_teeth_fan")[0];
    shaftToMain_ = P.p("fan", "ratio_shaft_to_main");
    gearDyn_ = P.p("fan", "gear_dyn_fraction");
    gearFloor_ = P.p("fan", "gear_stiffness") * P.p("fan", "gear_te") * 1e-6 * 0.05;
    rng_.reseed(seed);
    for (int s = 0; s < 2; ++s) { side_[s] = Side(); side_[s].eng.a = aEng_; }
    first_ = true;
    for (int f = 0; f < 4; ++f) {
        Fan& fn = fan_[f];
        fn.phOff = rng_.uniform(0, TWO_PI);
        fn.phSum = 0;
        for (int k = 0; k < 2 * K_; ++k) fn.jit[k].init(8.0, FS / JIT_DEC);
        fn.jcnt = 0;
        for (int h = 0; h < K_; ++h) {
            fn.jaN[h] = fn.jaP[h] = fn.jit[h].tick(rng_);
            const double ph = jitP_ * fn.jit[K_ + h].tick(rng_);
            fn.cpN[h] = fn.cpP[h] = std::cos(ph);
            fn.spN[h] = fn.spP[h] = std::sin(ph);
        }
        fn.first = true;
        fn.grille.init(P, 1, seed * 100 + 50 + uint64_t(f));
        fn.bb.init(P, 2, seed * 100 + uint64_t(f));
    }
    clutchBp_ = butterBand(2, 250, std::min(3500.0, 0.45 * FS));
    phSh_ = 0;
    for (double& x : pe_) x = rng_.uniform(0, 6.28);
    bankInit(gbBank_, P.bank("fan_gearbox"), {"mesh1", "mesh2"}, P.rhoC * 0.5);
    fs_[0].name = "fan_gearbox/mesh1"; fs_[1].name = "fan_gearbox/mesh2";
    stage_ = stage == 2 ? 2 : 1;
    pendingStage_.store(0);
}

void CoolingFans::setStage(int stage) { pendingStage_.store(stage == 2 ? 2 : 1); }

void CoolingFans::process(const AuxInput& in, double* const* out) {
    ScopedNoDenormals ftz_;
    const int n = BLOCK;
    const double* we = in.engineRadPerSec;
    for (int s = 0; s < COUNT; ++s) std::fill(out[s], out[s] + n, 0.0);
    if (const int ps = pendingStage_.exchange(0)) stage_ = ps;   // stage switch at the block boundary
    const double iFan = flange_[stage_ - 1] * iTail_;
    const double dt = 1.0 / 48000.0;

    // --- slip clutch per side (fan._side_dynamics, literal)
    for (int s = 0; s < 2; ++s) {
        Side& sd = side_[s];
        for (int k = 0; k < n; ++k) {
            const double cmd = in.fanClutch[s] ? in.fanClutch[s][k] : 1.0;
            if (first_) sd.eng.y = cmd;                    // lfilter zi = cmd[0] * a
            const double engage = sd.eng.tick(cmd);
            const double wd = we[k] * iFan;
            if (first_) {
                sd.wf = engage > 0.5 ? wd : 0.0;
                sd.locked = engage > 0.5;
                sd.wdPrev = wd;
            }
            const double tcap = cap_ * engage;
            const double tAero = 2.0 * kAero_ * sd.wf * std::fabs(sd.wf);
            slip_[s][k] = 0.0;
            bool done = false;
            if (sd.locked) {
                const double tNeed = J_ * (wd - sd.wdPrev) / dt + 2.0 * kAero_ * wd * std::fabs(wd);
                if (std::fabs(tNeed) <= tcap) {
                    sd.wf = wd;
                    sideW_[s][k] = sd.wf;
                    done = true;
                } else {
                    sd.locked = false;
                }
            }
            if (!done) {
                const double sg = wd >= sd.wf ? 1.0 : -1.0;
                const double tc = tcap * sg;
                double wfNew = sd.wf + dt * (tc - tAero) / J_;
                if (wd != sd.wf && (wd - sd.wf) * (wd - wfNew) <= 0.0 && tcap > 0.0) {
                    wfNew = wd;
                    sd.locked = true;
                }
                slip_[s][k] = std::fabs(tc * (wd - sd.wf));
                sd.wf = wfNew;
                sideW_[s][k] = sd.wf;
            }
            sd.wdPrev = wd;
            if (s == 1) {}  // first_ is cleared after both sides
        }
    }
    first_ = false;

    const double p2half = P_->rhoC / (2 * PI);
    const double so = std::sqrt(split_), si = std::sqrt(1 - split_);
    const double c13 = std::cos(1.3), s13 = std::sin(1.3);
    const double toneK = double(B_) / (4 * PI * P_->cAir);
    for (int f = 0; f < 4; ++f) {
        Fan& fn = fan_[f];
        const int s = f < 2 ? 0 : 1;
        const double* w = sideW_[s];
        // --- broadband (block rate, from the block mean of the fan speed)
        double nb = 0;
        for (int k = 0; k < n; ++k) nb += std::fabs(w[k]) / (2 * PI);
        nb /= n;
        const double r = nb / nRef_;
        const double Q = qRef_ * r, dp = dpRef_ * r * r;
        const double Lw = lws_ + 10 * std::log10(std::max(Q, 1e-9)) + 20 * std::log10(std::max(dp, 1e-9));
        const double Wac = r > 1e-3 ? std::pow(10.0, Lw / 10) * 1e-12 : 0.0;
        double bands[29], gb[29], po[29], pi_[29];
        logParabola(fc_, Wac, peakRatio_ * double(B_) * nb, curv_, bands);
        const double Vg = Q / gArea_;
        const double Lg = 10 * std::log10(gArea_) + 60 * std::log10(std::max(Vg, 1e-6)) + gK_;
        const double Wg = Vg > 0.05 ? std::pow(10.0, Lg / 10) * 1e-12 : 0.0;
        logParabola(fc_, Wg, 0.2 * Vg / gBar_, 3.0, gb);
        for (int i = 0; i < 29; ++i) {
            gb[i] *= p2half;
            po[i] = bands[i] * p2half * split_ * shOut_[i];
            pi_[i] = bands[i] * p2half * (1 - split_) * shIn_[i];
        }
        fn.grille.setPower(0, gb);
        fn.bb.setPower(0, po);
        fn.bb.setPower(1, pi_);
        double* o1[1] = {out[f]};
        fn.grille.process(o1, n);
        double* o2[2] = {out[f], out[FanInletL + s]};
        fn.bb.process(o2, n);
        // --- path factors of the tones at the block end (linear in between)
        double dbo[8], dbi[8];
        const double nEnd = std::fabs(w[n - 1]) / (2 * PI);
        for (int k = 0; k < K_; ++k) {
            const double fk = (k + 1) * B_ * nEnd;
            dbo[k] = dbAt(fk, 0.3, gIlHf_);
            dbi[k] = dbAt(fk, rIlLf_, rIlHf_);
        }
        if (fn.first) { std::memcpy(fn.dbOutPrev, dbo, sizeof dbo); std::memcpy(fn.dbInPrev, dbi, sizeof dbi); fn.first = false; }
        // --- blade tones (per sample)
        double* oo = out[f];
        double* oi = out[FanInletL + s];
        for (int k = 0; k < n; ++k) {
            const double nrev = std::fabs(w[k]) / (2 * PI);
            fn.phSum += w[k];
            const double phase = fn.phSum / FS + fn.phOff;
            const double rs = nrev / nRef_;
            const double T = dpRef_ * rs * rs * aAnn_;
            const double Om = 2 * PI * nrev;
            const double base = toneK * Om * T;          // k * B * Om * T / (4 pi c) / k
            const double th = double(B_) * phase;
            const double c1 = std::cos(th), s1 = std::sin(th);
            double ck = c1, sk = s1;
            const double fr = double(k + 1) / BLOCK;
            double tOut = 0, tIn = 0;
            if (fn.jcnt == 0) {
                for (int h = 0; h < K_; ++h) {
                    fn.jaP[h] = fn.jaN[h]; fn.cpP[h] = fn.cpN[h]; fn.spP[h] = fn.spN[h];
                    fn.jaN[h] = fn.jit[h].tick(rng_);
                    const double ph = jitP_ * fn.jit[K_ + h].tick(rng_);
                    fn.cpN[h] = std::cos(ph); fn.spN[h] = std::sin(ph);
                }
            }
            const double jf = double(fn.jcnt) / JIT_DEC;
            if (++fn.jcnt == JIT_DEC) fn.jcnt = 0;
            for (int h = 0; h < K_; ++h) {
                const double ja = fn.jaP[h] + (fn.jaN[h] - fn.jaP[h]) * jf;
                const double amp = (h + 1) * base * sigma_[h] * (1 + jitD_ * ja);
                const double cp = fn.cpP[h] + (fn.cpN[h] - fn.cpP[h]) * jf;
                const double sp = fn.spP[h] + (fn.spN[h] - fn.spP[h]) * jf;
                const double u = ck * cp - sk * sp;          // cos(k th + ph)
                const double v = sk * cp + ck * sp;          // sin(k th + ph)
                const double dO = fn.dbOutPrev[h] + (dbo[h] - fn.dbOutPrev[h]) * fr;
                const double dI = fn.dbInPrev[h] + (dbi[h] - fn.dbInPrev[h]) * fr;
                tOut += amp * so * dO * u;
                tIn += amp * si * dI * (u * c13 - v * s13);
                const double cn = ck * c1 - sk * s1;
                sk = sk * c1 + ck * s1;
                ck = cn;
            }
            oo[k] += tOut;
            oi[k] += tIn;
        }
        std::memcpy(fn.dbOutPrev, dbo, sizeof dbo);
        std::memcpy(fn.dbInPrev, dbi, sizeof dbi);
    }

    // --- clutch slip noise + fan drive gearbox (two bevel meshes)
    const double r50 = 0.05;
    double* og = out[FanGearbox];
    for (int k = 0; k < n; ++k) {
        const double sl = slip_[0][k] + slip_[1][k];
        const double pcl = std::sqrt(P_->rhoC * clutchNoise_ * sl / (4 * PI));
        og[k] = clutchBp_.tick(rng_.normal()) * pcl;
        phSh_ += we[k] * flange_[stage_ - 1];
        const double phS = phSh_ / FS / (2 * PI);
        const double phM = phS * shaftToMain_;
        const double wm = 0.5 * (sideW_[0][k] + sideW_[1][k]);
        const double tSide = 2 * kAero_ * wm * wm;
        const double Fd = gearDyn_ * (2 * tSide / r50) + gearFloor_;
        const double run = clip(std::fabs(we[k]) / 50.0, 0, 1);
        f1_[k] = Fd * (std::cos(zs_ * 2 * PI * phS + pe_[0]) + 0.35 * std::cos(2 * zs_ * 2 * PI * phS + pe_[1])) * run;
        f2_[k] = Fd * (std::cos(zf_ * 2 * PI * phM + pe_[2]) + 0.35 * std::cos(2 * zf_ * 2 * PI * phM + pe_[3])) * run;
    }
    fs_[0].add(f1_, n);
    fs_[1].add(f2_, n);
    const double* F[2] = {f1_, f2_};
    gbBank_.process(F, 2, og, n);
}

void CoolingFans::forceStats(std::vector<std::pair<std::string, double>>& out) const {
    for (auto& f : fs_) out.push_back({f.name, f.rms()});
}

// ------------------------------------------------------ traverse mechanics
void TraverseMechanics::init(const AuxParams& P) {
    const Json& k = P.root["turret_pack"];
    J_t = k["J_t"].num(); J_w = k["J_w"].num(); k_c = k["k_c"].num(); c_c = k["c_c"].num(); b = k["b"].num();
    ripple = k["ripple"].num(); T_t = k["T_t"].num(); T_wc = k["T_wc"].num(); c_wv = k["c_wv"].num();
    tan_g = k["tan_g"].num(); mu_hi = k["mu_hi"].num(); mu_lo = k["mu_lo"].num(); v_mu = k["v_mu"].num();
    r_w = k["r_w"].num(); e_max = k["e_max"].num(); tau_e = k["tau_e"].num(); e_rate = k["e_rate"].num();
    Vp = k["Vp"].num(); Vm = k["Vm"].num(); beta2V = k["beta2V"].num(); C_leak = k["C_leak"].num();
    p_set = k["p_set"].num(); K_rv = k["K_rv"].num(); eta_m = k["eta_m"].num(); k_arm = k["k_arm"].num();
    T_arm = k["T_arm"].num(); c_arm = k["c_arm"].num(); i_wr = k["i_wr"].num(); i_sp = k["i_sp"].num();
    i_hw = k["i_hw"].num(); ring = k["ring"].num();
    reset();
}

void TraverseMechanics::reset() { th_t = w_t = th_w = w_w = p_ = e_ = 0.0; }

void TraverseMechanics::step(double wPump, double pedal, double manual, double thHand, double* out) {
    const double dt = 1.0 / 48000.0;
    const double eps_w = 1e-3, eps_t = 1e-6;
    // --- servo of the eccentricity
    const double e_cmd = manual < 0.5 ? pedal * e_max : 0.0;
    double de = (e_cmd - e_) / tau_e;
    if (de > e_rate) de = e_rate;
    else if (de < -e_rate) de = -e_rate;
    e_ += de * dt;
    // --- mesh contact (ring coordinate)
    const double dlt = th_w / i_wr - th_t;
    const double ddl = w_w / i_wr - w_t;
    const double phi = th_t * ring / (2.0 * PI);
    const double kk = k_c * (1.0 + ripple * std::tanh(4.0 * std::sin(2.0 * PI * phi)));
    double Tc;
    if (dlt > b) {
        Tc = kk * (dlt - b) + c_c * ddl;
        if (Tc < 0.0) Tc = 0.0;
    } else if (dlt < -b) {
        Tc = kk * (dlt + b) + c_c * ddl;
        if (Tc > 0.0) Tc = 0.0;
    } else {
        Tc = 0.0;
    }
    // --- hydraulics
    const bool hyd = manual < 0.5;
    const double w_m = w_w * i_sp;
    const double Qp = Vp * (e_ / e_max) * wPump / (2.0 * PI);
    const double Qm = hyd ? Vm * w_m / (2.0 * PI) : 0.0;
    // leak and relief implicit: the relief valve is much stiffer than the oil
    double Qrv = 0.0;
    const double kb = dt * beta2V, p0 = p_ + kb * (Qp - Qm);
    p_ = p0 / (1.0 + kb * C_leak);
    if (std::fabs(p_) > p_set) {
        const double ps = p_ > 0.0 ? p_set : -p_set;
        p_ = (p0 + kb * K_rv * ps) / (1.0 + kb * (C_leak + K_rv));
        Qrv = K_rv * (p_ - ps);
    }
    double T_drive = 0.0;
    if (hyd) {
        T_drive = eta_m * p_ * Vm / (2.0 * PI) * i_sp;
    } else {
        const double tgt = thHand / i_hw;
        T_drive = k_arm * (tgt - th_w) - c_arm * w_w;
        if (T_drive > T_arm) T_drive = T_arm;
        else if (T_drive < -T_arm) T_drive = -T_arm;
    }
    // --- worm shaft
    const double v_s = std::fabs(w_w) * r_w / std::cos(std::atan(tan_g));
    const double mu = mu_hi + (mu_lo - mu_hi) * std::exp(-v_s / v_mu);
    const double rho = std::atan(mu);
    const double gam = std::atan(tan_g);
    const double T_m0 = -Tc / i_wr;
    double acc_w;
    if (std::fabs(w_w) < eps_w) {
        const double cap = std::fabs(Tc / i_wr) * (std::tan(gam + std::atan(mu_lo)) / tan_g - 1.0) + T_wc;
        const double net = T_drive + T_m0;
        if (std::fabs(net) <= cap) {
            w_w = 0.0;
            acc_w = 0.0;
        } else {
            const double s = net > 0.0 ? 1.0 : -1.0;
            const double sig = s * (Tc > 0.0 ? 1.0 : -1.0);
            const double Tw = T_m0 * std::tan(gam + rho * sig) / tan_g;
            acc_w = (T_drive + Tw - T_wc * s) / J_w;
        }
    } else {
        const double s = w_w > 0.0 ? 1.0 : -1.0;
        const double sig = s * (Tc > 0.0 ? 1.0 : -1.0);
        const double Tw = T_m0 * std::tan(gam + rho * sig) / tan_g;
        acc_w = (T_drive + Tw - T_wc * s - c_wv * w_w) / J_w;
    }
    // --- turret (Karnopp stiction)
    double acc_t;
    if (std::fabs(w_t) < eps_t && std::fabs(Tc) <= T_t) {
        w_t = 0.0;
        acc_t = 0.0;
    } else {
        const double s = (w_t > 0.0 || (w_t == 0.0 && Tc > 0.0)) ? 1.0 : -1.0;
        acc_t = (Tc - T_t * s) / J_t;
        const double w_new = w_t + acc_t * dt;
        if (w_t != 0.0 && w_new * w_t < 0.0 && std::fabs(Tc) <= T_t) acc_t = -w_t / dt;
    }
    double w_w_new = w_w + acc_w * dt;
    if (w_w != 0.0 && w_w_new * w_w < 0.0 && std::fabs(w_w) < 10 * eps_w) w_w_new = 0.0;
    w_w = w_w_new;
    w_t = w_t + acc_t * dt;
    th_w += w_w * dt;
    th_t += w_t * dt;
    out[TH_T] = th_t; out[W_T] = w_t; out[TH_W] = th_w; out[W_W] = w_w; out[PRES] = p_;
    out[Q_RELIEF] = Qrv; out[T_C] = Tc; out[E] = e_; out[T_DRIVE] = T_drive;
}

// ---------------------------------------------------------- traverse sound
namespace {
const char* TRAV_PTS[13] = {"turret/pinion", "turret/race_a", "turret/race_b", "turret/race_c",
                            "pump_housing/cam", "pump_housing/relief", "pump_housing/motor",
                            "basket_floor/mount", "traverse_gearbox/spur", "traverse_gearbox/worm",
                            "traverse_gearbox/chain", "handwheel_case/chain", "handwheel_case/detent"};
enum { F_PIN, F_RA, F_RB, F_RC, F_CAM, F_REL, F_MOTOR, F_MOUNT, F_SPUR, F_WORM, F_GCHAIN, F_HCHAIN, F_DETENT, F_N };
}  // namespace

void TraverseSound::init(const AuxParams& P, uint64_t seed) {
    P_ = &P;
    M_.init(P);
    rng_.reseed(seed);
    pumpRatio_ = P.p("turret", "pump_ratio");
    Z0_ = P.p("turret", "hose_factor") * P.p("turret", "oil_density") * P.p("turret", "oil_c") /
          (PI / 4 * std::pow(P.p("turret", "pipe_d"), 2));
    area_ = P.p("turret", "ripple_port_area");
    vaneContact_ = P.p("turret", "vane_contact");
    pumpVmax_ = P.p("turret", "pump_vmax");
    eMax_ = P.p("turret", "max_eccentricity");
    rippleKin_ = P.p("turret", "ripple_kin");
    bulk_ = P.p("turret", "bulk_modulus");
    qmax_ = pumpVmax_ * P.p("turret", "rate_ref_engine_rpm") * pumpRatio_ / 60;
    reliefK_ = P.p("turret", "relief_noise") * P.p("turret", "relief_pressure") * P.p("turret", "relief_seat_area");
    poppet_ = P.p("turret", "poppet_hz");
    motorV_ = P.p("turret", "motor_v");
    std::vector<double> sp = P.pa("turret", "motor_spur");
    iSpur_ = sp[1] / sp[0];
    spur0_ = sp[0];
    spurR_ = P.p("turret", "spur_module") * spur0_ / 2;
    spurFloor_ = P.p("turret", "spur_stiffness") * P.p("turret", "spur_te") * 1e-6 * 0.05;
    const double ringT = P.p("turret", "ring_teeth");
    iWr_ = P.p("turret", "differential") * P.p("turret", "wheel_teeth") / P.p("turret", "worm_starts") * ringT /
           P.p("turret", "pinion_teeth");
    rWorm_ = P.p("turret", "worm_radius");
    cosLead_ = std::cos(std::atan(P.p("turret", "worm_lead_tan")));
    rPitch_ = P.p("turret", "ring_module") * ringT / 2;
    raceR_ = P.p("turret", "race_radius");
    nBalls_ = P.p("turret", "bearing_load_balls");
    gritPerM_ = P.p("turret", "grit_per_m");
    std::vector<double> gf = P.pa("turret", "grit_force");
    gritLo_ = std::log(gf[0]); gritHi_ = std::log(gf[1]);
    rollRms_ = P.p("turret", "roll_force_rms");
    wMax_ = P.p("turret", "max_rate") * PI / 180.0;
    std::vector<double> ch = P.pa("manual", "chain_teeth");
    chain0_ = ch[0]; chain1_ = ch[1];
    iHw_ = ch[1] / ch[0];
    holes_ = P.p("manual", "lock_holes");
    chainImpact_ = P.p("manual", "chain_impact");
    tickF_ = P.p("manual", "tick_force");
    snapF_ = P.p("manual", "snap_force");
    zv_ = int(P.p("turret", "pump_vanes"));
    zm_ = int(P.p("turret", "motor_vanes"));
    rPump_ = Ripple(); rMotor_ = Ripple();
    for (int k = 0; k < 6; ++k) {
        flowDec_[k] = std::pow(k + 1.0, -P.p("turret", "ripple_decay"));
        contactDec_[k] = std::pow(k + 1.0, -0.8);
    }
    for (Ripple* r : {&rPump_, &rMotor_})
        for (int k = 0; k < r->nh; ++k) r->pe[k] = rng_.uniform(0, TWO_PI);
    phW_ = phM_ = thHand_ = 0;
    nhPrev_ = 0; c1Prev_ = c2Prev_ = c3Prev_ = 0; firstX_ = true;
    wJit_.init(30.0);
    bpHiss_ = butterBand(2, 1500, std::min(11000.0, 0.45 * FS));
    bpFlow_ = butterBand(2, 300, 6000);
    bpRough_ = butterBand(2, 200, 6000);
    bpRoll_ = butterBand(2, 150, 4000);
    hpRing_ = butterHigh(2, 15.0);
    floorLp_.set(1200.0); floorLp_.y = 0;
    for (auto* h : {&race_[0], &race_[1], &race_[2], &chain_, &detent_}) h->init();
    const double sc = P.rhoC * 0.5;
    bankInitGroups(bRing_, P.bank("turret"), {"pinion", "race_a", "race_b", "race_c"}, sc, 0, 0);
    bankInitGroups(bTurret_, P.bank("turret"), {"pinion", "race_a", "race_b", "race_c"}, sc, 1, 4);
    bankInit(bPump_, P.bank("pump"), {"cam", "relief", "motor"}, sc);
    bankInit(bFloor_, P.bank("floor"), {"mount"}, sc);
    bankInit(bGear_, P.bank("traverse_gearbox"), {"spur", "worm", "chain"}, sc);
    bankInit(bHand_, P.bank("hand"), {"chain", "detent"}, sc);
    for (int i = 0; i < F_N; ++i) { fs_[i] = ForceStat(); fs_[i].name = TRAV_PTS[i]; }
    nGrit_ = 0;
}

void TraverseSound::process(const AuxInput& in, double* const* out) {
    ScopedNoDenormals ftz_;
    const int n = BLOCK;
    double mo[TraverseMechanics::NOUT];
    double roll[BLOCK];
    const double sq3 = std::sqrt(3.0);
    auto ripple = [&](Ripple& r, double nRev, int Z, double dQ, double contact) {
        r.sum += nRev;
        const double ph = r.sum / FS * Z * 2 * PI;
        double F = 0;
        const double a0 = Z0_ * dQ * area_;
        for (int k = 1; k <= r.nh; ++k)
            F += (a0 * flowDec_[k - 1] + contact * contactDec_[k - 1]) * std::cos(k * ph + r.pe[k - 1]);
        return F;
    };
    for (int k = 0; k < n; ++k) {
        const double wE = in.engineRadPerSec[k];
        const double wPump = wE * pumpRatio_;
        const double ped = in.pedal ? in.pedal[k] : 0.0;
        const double man = in.manual ? in.manual[k] : 0.0;
        const double thH = in.handAngle ? in.handAngle[k] : 0.0;
        M_.step(wPump, ped, man, thH, mo);
        for (int q = 0; q < TraverseMechanics::NOUT; ++q) mech_[q][k] = mo[q];
        const double e = mo[TraverseMechanics::E], p = mo[TraverseMechanics::PRES];
        const double ww = mo[TraverseMechanics::W_W], wt = mo[TraverseMechanics::W_T];
        const double Tc = mo[TraverseMechanics::T_C];
        const bool hyd = man < 0.5;
        const double run = clip(std::fabs(wE) / 30.0, 0, 1);
        // ---- pump: vane ripple + contact; relief valve
        const double nP = wPump / (2 * PI);
        const double Qp = pumpVmax_ * std::fabs(e) / eMax_ * nP;
        const double dQ = rippleKin_ * Qp + Qp * std::fabs(p) / bulk_;
        const double Fpump = ripple(rPump_, nP, zv_, dQ, vaneContact_ * run);
        const double qr = std::fabs(mo[TraverseMechanics::Q_RELIEF]) / qmax_;
        const double Frv = reliefK_ * std::sqrt(clip(qr, 0, 2));
        phW_ += poppet_ * (1 + 0.05 * qr);
        const double phw = phW_ / FS * 2 * PI;
        const double jit = wJit_.tick(rng_);
        const double whistle = Frv * (std::cos(phw + 0.4 * jit) + 0.3 * std::cos(2 * phw));
        const double hiss = Frv * bpHiss_.tick(rng_.normal()) * 1.2;
        const double Fflow = 0.004 * std::sqrt(std::fabs(Qp * p)) * bpFlow_.tick(rng_.normal());
        F_[F_CAM][k] = Fpump + whistle;
        F_[F_REL][k] = hiss + Fflow;
        // ---- motor (in the pump's casing) + bevel gears + worm
        const double nW = ww / (2 * PI);
        const double nM = std::fabs(nW) * iSpur_ * (hyd ? 1.0 : 0.0);
        const double dQm = rippleKin_ * (motorV_ * nM);
        const double Fmotor = ripple(rMotor_, nM, zm_, dQm, 0.5 * vaneContact_ * (nM > 0.5 ? 1.0 : 0.0));
        F_[F_MOUNT][k] = floorLp_.tick(Fpump + Fmotor + whistle + hiss) * 0.3;
        const double Tm = std::fabs(mo[TraverseMechanics::T_DRIVE]) / iSpur_ * (hyd ? 1.0 : 0.0);
        const double Fdyn = 0.10 * (Tm / spurR_) + spurFloor_ * (nM > 0.2 ? 1.0 : 0.0);
        phM_ += nM;
        const double phm = phM_ / FS * 2 * PI * spur0_;
        F_[F_MOTOR][k] = Fmotor;
        F_[F_SPUR][k] = Fdyn * (std::cos(phm) + 0.4 * std::cos(2 * phm + 1.0));
        const double Nw = std::fabs(Tc) / iWr_ / rWorm_;
        const double vs = std::fabs(ww) * rWorm_ / cosLead_;
        F_[F_WORM][k] = 0.02 * 0.08 * Nw * bpRough_.tick(rng_.normal()) * clip(vs / 0.3, 0, 1.5);
        // ---- ring contact + bearing
        F_[F_PIN][k] = hpRing_.tick(Tc) / rPitch_;
        const double vBall = std::fabs(wt) * raceR_ / 2;
        const double rate = nBalls_ * vBall * gritPerM_;
        if (rng_.uniform() < rate / FS) {
            double a = std::exp(rng_.uniform(gritLo_, gritHi_)) * (rng_.uniform() < 0.5 ? -1.0 : 1.0);
            race_[rng_.integers(3)].add(double(k), a, 80e-6);
            ++nGrit_;
        }
        roll[k] = rollRms_ * std::fabs(wt) / wMax_ * bpRoll_.tick(rng_.normal()) / sq3;
        // ---- manual: chain rollers, detent plate
        const double nH = ww * iHw_ / (2 * PI) * (hyd ? 0.0 : 1.0);
        thHand_ += nH;
        const double th = thHand_ / FS;
        const double c1 = th * chain0_, c2 = th / iHw_ * chain1_, c3 = th * holes_;
        if (!firstX_) {
            double fr;
            if ((fr = crossing(c1Prev_, c1)) >= 0)
                chain_.add(k - 1 + fr, chainImpact_ * std::fabs(nhPrev_ + fr * (nH - nhPrev_)) * rng_.uniform(0.6, 1.4), 0.4e-3);
            if ((fr = crossing(c2Prev_, c2)) >= 0)
                chain_.add(k - 1 + fr, chainImpact_ * std::fabs(nhPrev_ + fr * (nH - nhPrev_)) * rng_.uniform(0.6, 1.4), 0.4e-3);
            if ((fr = crossing(c3Prev_, c3)) >= 0)
                detent_.add(k - 1 + fr, tickF_ * rng_.uniform(0.7, 1.3), 0.25e-3);
        }
        firstX_ = false;
        c1Prev_ = c1; c2Prev_ = c2; c3Prev_ = c3; nhPrev_ = nH;
    }
    for (int i = 0; i < in.nPin; ++i)
        detent_.add(double(in.pin[i].sample), in.pin[i].kind == AuxInput::Snap ? snapF_ : 0.4 * snapF_, 0.3e-3);
    for (int j = 0; j < 3; ++j) {
        race_[j].read(F_[F_RA + j], n, false);
        for (int k = 0; k < n; ++k) F_[F_RA + j][k] += roll[k];
    }
    chain_.read(F_[F_HCHAIN], n, false);
    detent_.read(F_[F_DETENT], n, false);
    for (int k = 0; k < n; ++k) F_[F_GCHAIN][k] = 0.3 * F_[F_HCHAIN][k];
    for (int i = 0; i < F_N; ++i) fs_[i].add(F_[i], n);

    for (int s = 0; s < COUNT; ++s) std::fill(out[s], out[s] + n, 0.0);
    const double* ft[4] = {F_[F_PIN], F_[F_RA], F_[F_RB], F_[F_RC]};
    bRing_.process(ft, 4, out[TurretRing], n);
    bTurret_.process(ft, 4, out[TurretShell], n);
    const double* fp[3] = {F_[F_CAM], F_[F_REL], F_[F_MOTOR]};
    bPump_.process(fp, 3, out[TraversePump], n);
    const double* ff[1] = {F_[F_MOUNT]};
    bFloor_.process(ff, 1, out[TraversePump], n);
    const double* fg[3] = {F_[F_SPUR], F_[F_WORM], F_[F_GCHAIN]};
    bGear_.process(fg, 3, out[TraverseGearbox], n);
    const double* fh[2] = {F_[F_HCHAIN], F_[F_DETENT]};
    bHand_.process(fh, 2, out[Handwheel], n);
}

void TraverseSound::forceStats(std::vector<std::pair<std::string, double>>& out) const {
    for (int i = 0; i < F_N; ++i) out.push_back({fs_[i].name, fs_[i].rms()});
}

// --------------------------------------------------------------- generator
void GeneratorSound::init(const AuxParams& P, uint64_t seed) {
    P_ = &P;
    rng_.reseed(seed);
    ratio_ = P.p("generator", "ratio");
    cut_ = P.p("generator", "cut_in_engine_rpm");
    slots_ = P.p("generator", "slots");
    segs_ = P.p("generator", "commutator_segments");
    blades_ = P.p("generator", "fan_blades");
    fanD_ = P.p("generator", "fan_diameter");
    slotF_ = P.p("generator", "slot_force");
    brushF_ = P.p("generator", "brush_force");
    relayF_ = P.p("generator", "relay_force");
    t_ = 0; state_ = false;
    load_.set(3.0); load_.y = 0;
    phSum_ = 0; ngPrev_ = 0; segPrev_ = 0;
    bpBrush_ = butterBand(2, 2000, 12000);
    bpFan_ = butterBand(2, 400, 8000);
    fanGain_ = 1.0 / noiseGain(bpFan_);
    jit_.init(20.0);
    brush_.init(); relay_.init();
    const double sc = P.rhoC * 0.5;
    bankInit(housing_, P.bank("generator"), {"slot", "brush"}, sc);
    bankInit(regulator_, P.bank("regulator"), {"relay"}, sc);
    fs_[0] = ForceStat(); fs_[0].name = "generator/slot";
    fs_[1] = ForceStat(); fs_[1].name = "generator/brush";
    fs_[2] = ForceStat(); fs_[2].name = "regulator/relay";
    relayEdges_.clear();
    relayEdges_.reserve(256);
}

void GeneratorSound::process(const AuxInput& in, double* out) {
    ScopedNoDenormals ftz_;
    const int n = BLOCK;
    double direct[BLOCK];
    for (int k = 0; k < n; ++k, ++t_) {
        const double wE = in.engineRadPerSec[k];
        const double ng = wE * ratio_ / (2 * PI);
        const double rpm = wE * 60 / (2 * PI);
        if (t_ % 64 == 0) {
            const bool old = state_;
            if (!state_ && rpm > cut_) state_ = true;
            else if (state_ && rpm < 0.9 * cut_) state_ = false;
            if (state_ != old && t_ > 0) {
                relay_.add(double(k), relayF_, 0.15e-3);
                if (relayEdges_.size() < relayEdges_.capacity()) relayEdges_.push_back(t_);
            }
        }
        const double load = load_.tick(state_ ? 1.0 : 0.0);
        phSum_ += ng;
        const double ph = phSum_ / FS * 2 * PI;
        slot_[k] = slotF_ * (0.3 + 0.7 * load) *
                   (std::cos(slots_ * ph) + 0.5 * std::cos(2 * slots_ * ph + 0.7) + 0.25 * std::cos(3 * slots_ * ph + 2.1));
        const double seg = phSum_ / FS * segs_;
        if (t_ > 0) {
            const double fr = crossing(segPrev_, seg);
            if (fr >= 0) {
                const double ngi = ngPrev_ + fr * (ng - ngPrev_);
                brush_.add(k - 1 + fr, brushF_ * rng_.uniform(0.5, 1.5) * std::min(1.0, ngi / 20.0), 0.06e-3);
            }
        }
        segPrev_ = seg; ngPrev_ = ng;
        br_[k] = 0.3 * brushF_ * clip(ng / 30, 0, 1.5) * bpBrush_.tick(rng_.normal());
        // cooling fan of the generator
        const double u = PI * fanD_ * ng;
        const double W = 1e-12 * std::pow(10.0, (50 * std::log10(std::max(u, 1e-3) / 30.0) + 72) / 10);
        const double prms = std::sqrt(P_->rhoC * W / (4 * PI));
        const double bb = bpFan_.tick(rng_.normal()) * fanGain_ * prms;
        const double tone = prms * 0.5 * std::cos(blades_ * ph + 0.4 * jit_.tick(rng_));
        direct[k] = bb + tone;
    }
    brush_.read(br_, n, true);
    relay_.read(rel_, n, false);
    fs_[0].add(slot_, n); fs_[1].add(br_, n); fs_[2].add(rel_, n);
    std::copy(direct, direct + n, out);
    const double* fh[2] = {slot_, br_};
    housing_.process(fh, 2, out, n);
    const double* fr[1] = {rel_};
    regulator_.process(fr, 1, out, n);
}

void GeneratorSound::forceStats(std::vector<std::pair<std::string, double>>& out) const {
    for (auto& f : fs_) out.push_back({f.name, f.rms()});
}

// ------------------------------------------------------- turret smoke extractor
// smoke_fan.render (tank_aux_sound, 2026-12-18 review v3)
namespace {
constexpr int SMOKE_IDLE_BLOCKS = 400;      // ~2.1 s off with the rotor at rest -> zeros, no work
}

void SmokeFanSound::init(const AuxParams& P, uint64_t seed) {
    P_ = &P;
    rng_.reseed(seed);
    const Json& D = P.root["smoke_fan"];
    B_ = int(P.p("smoke_fan", "blades"));
    std::vector<double> sg = P.pa("smoke_fan", "distortion");
    K_ = int(std::min<size_t>(sg.size(), 3));
    for (int k = 0; k < K_; ++k) sigma_[k] = sg[size_t(k)];
    n0_ = D["n0"].num(); aAnn_ = D["a_ann"].num();
    J_ = D["J"].num(); Kq_ = D["K"].num(); b_ = D["b"].num(); wnl_ = D["w_nl"].num(); Tm_ = D["Tm"].num();
    q0_ = P.p("smoke_fan", "flow"); dp0_ = P.p("smoke_fan", "dp");
    lws_ = P.p("smoke_fan", "Lws");
    peakRatio_ = P.p("smoke_fan", "broadband_peak_ratio"); curv_ = P.p("smoke_fan", "broadband_curvature");
    split_ = P.p("smoke_fan", "split_inlet"); coverHf_ = P.p("smoke_fan", "cover_il_hf");
    jitD_ = P.p("smoke_fan", "tone_jitter_depth");
    seg_ = P.p("smoke_fan", "commutator_segments"); poles_ = P.p("smoke_fan", "poles");
    brushF_ = P.p("smoke_fan", "brush_force"); rippleF_ = P.p("smoke_fan", "ripple_force");
    switchF_ = P.p("smoke_fan", "switch_force");
    drop_ = P.p("smoke_fan", "inlet_drop");
    u_ = D["turret_uvw"][0].num(); v_ = D["turret_uvw"][1].num(); w_ = D["turret_uvw"][2].num();
    ax_ = D["axis_x"].num(); ay_ = D["axis_y"].num();
    for (int i = 0; i < 29; ++i) {
        fc_[i] = P.root["bands"]["fc"][size_t(i)].num();
        const double x = clip(std::log(fc_[i] / 300.0) / std::log(4000.0 / 300.0), 0, 1);
        shOut_[i] = std::pow(10.0, -(coverHf_ * x) / 10);     // dsp.band_db_shelf(0, cover_il_hf)
    }
    x_ = 0; phSum_ = 0; segPrev_ = 0; rPrev_ = 0; swPrev_ = 0; on_ = false; firstDb_ = true; t_ = 0; idle_ = 0;
    onS_.set(5.0); onS_.y = 0;                                  // dsp.onepole_lp(switch, 5.0)
    for (auto& j : jit_) j.init(8.0);
    bb_.init(P, 2, seed * 10 + 1);
    brush_.init(); sw_.init();
    const double sc = P.rhoC * 0.5;
    bankInit(housing_, P.bank("smoke_fan_housing"), {"brush", "ripple"}, sc);
    bankInit(switchBox_, P.bank("smoke_fan_switch"), {"switch"}, sc);
    fs_[0] = ForceStat(); fs_[0].name = "smoke_fan_housing/brush";
    fs_[1] = ForceStat(); fs_[1].name = "smoke_fan_housing/ripple";
    fs_[2] = ForceStat(); fs_[2].name = "smoke_fan_switch/switch";
}

void SmokeFanSound::position(int which, double az, double xyz[3]) const {
    const double c = std::cos(az), s = std::sin(az);
    xyz[0] = ax_ + c * u_ - s * v_;
    xyz[1] = ay_ + s * u_ + c * v_;
    xyz[2] = which == Inlet ? w_ - drop_ : w_ + 0.05;
}

void SmokeFanSound::process(const AuxInput& in, double* inl, double* outl) {
    ScopedNoDenormals ftz_;
    const int n = BLOCK;
    bool anyOn = false;
    if (in.smokeFan)
        for (int k = 0; k < n; ++k) anyOn = anyOn || in.smokeFan[k] > 0.5;
    std::fill(inl, inl + n, 0.0);
    std::fill(outl, outl + n, 0.0);
    if (!anyOn && x_ == 0.0 && idle_ >= SMOKE_IDLE_BLOCKS) {     // off and at rest: nothing sounds
        std::fill(nrev_, nrev_ + n, 0.0);
        for (auto& f : fs_) f.n += n;
        swPrev_ = 0; on_ = false; t_ += n;
        return;
    }
    // --- rotor (smoke_fan._rotor, literal): J dw/dt = T_m (1 - w/w_nl) - K w^2 - b w
    const double dt = 1.0 / FS;
    double rsum = 0;
    for (int k = 0; k < n; ++k) {
        const double sw = in.smokeFan ? in.smokeFan[k] : 0.0;
        const double tm = sw > 0.5 ? Tm_ * (1 - x_ / wnl_) : 0.0;
        x_ = std::max(x_ + dt * (tm - Kq_ * x_ * x_ - b_ * x_) / J_, 0.0);
        nrev_[k] = x_ / (2 * PI);
        rsum += nrev_[k] / n0_;
    }
    // --- broadband (block mean of the speed, fan law, 1/3 octaves)
    const double rb = rsum / n;
    const double Q = q0_ * rb, dp = dp0_ * rb * rb;
    const double Lw = lws_ + 10 * std::log10(std::max(Q, 1e-9)) + 20 * std::log10(std::max(dp, 1e-9));
    const double W = rb > 1e-3 ? std::pow(10.0, Lw / 10) * 1e-12 : 0.0;
    double bands[29], pin[29], pout[29];
    logParabola(fc_, W, peakRatio_ * double(B_) * n0_ * rb, curv_, bands);
    const double p2 = P_->rhoC / (4 * PI);
    for (int i = 0; i < 29; ++i) {
        pin[i] = bands[i] * p2 * split_;
        pout[i] = bands[i] * p2 * (1 - split_) * shOut_[i];
    }
    bb_.setPower(0, pin);
    bb_.setPower(1, pout);
    double* o2[2] = {inl, outl};
    bb_.process(o2, n);
    // --- cover-plate factor of the outlet tones at the block end (linear in between)
    double db[3];
    const double nEnd = nrev_[n - 1];
    for (int h = 0; h < K_; ++h) db[h] = dbAt((h + 1) * B_ * nEnd, 0.0, coverHf_);
    if (firstDb_) { std::memcpy(dbPrev_, db, sizeof db); firstDb_ = false; }
    const double si = std::sqrt(split_), so = std::sqrt(1 - split_);
    const double toneK = double(B_) / (4 * PI * P_->cAir);
    for (int k = 0; k < n; ++k) {
        const double sw = in.smokeFan ? in.smokeFan[k] : 0.0;
        const double nr = nrev_[k], r = nr / n0_;
        phSum_ += nr;
        const double phRev = phSum_ / FS;
        const double phase = 2 * PI * phRev;
        // blade tones (Lowson, on axis), amplitude from the thrust dp * A
        const double T = dp0_ * r * r * aAnn_;
        const double base = toneK * 2 * PI * nr * T;
        const double fr = double(k + 1) / n;
        double tIn = 0, tOut = 0;
        for (int h = 0; h < K_; ++h) {
            const double a = (h + 1) * base * sigma_[h] * (1 + jitD_ * jit_[h].tick(rng_));
            const double th = (h + 1) * B_ * phase;
            tIn += a * si * std::cos(th);
            tOut += a * so * (dbPrev_[h] + (db[h] - dbPrev_[h]) * fr) * std::cos(th + 1.1);
        }
        inl[k] += tIn;
        outl[k] += tOut;
        // brush hit at each commutator segment crossing
        const double sp = phRev * seg_;
        if (t_ > 0) {
            const double c = crossing(segPrev_, sp);
            if (c >= 0) {
                const double rAt = rPrev_ + c * (r - rPrev_), onAt = swPrev_ + c * (sw - swPrev_);
                brush_.add(k - 1 + c, brushF_ * rng_.uniform(0.5, 1.5) * std::min(1.0, rAt) * (0.3 + 0.7 * onAt), 0.05e-3);
            }
        }
        segPrev_ = sp; rPrev_ = r; swPrev_ = sw;
        // torque ripple (current flows only while switched on)
        const double ons = onS_.tick(sw);
        fr_[k] = rippleF_ * ons * std::min(r, 1.0) * (std::cos(seg_ * 2 * PI * phRev) + 0.3 * std::cos(poles_ * 2 * PI * phRev));
        // switch click at each edge
        const bool o = sw > 0.5;
        if (t_ > 0 && o != on_) sw_.add(double(k), switchF_, 0.2e-3);
        on_ = o;
        ++t_;
    }
    std::memcpy(dbPrev_, db, sizeof db);
    brush_.read(fb_, n, false);
    sw_.read(fsw_, n, false);
    fs_[0].add(fb_, n); fs_[1].add(fr_, n); fs_[2].add(fsw_, n);
    std::fill(pm_, pm_ + n, 0.0);
    const double* fh[2] = {fb_, fr_};
    housing_.process(fh, 2, pm_, n);
    for (int k = 0; k < n; ++k) { inl[k] += 0.7 * pm_[k]; outl[k] += 0.3 * pm_[k]; }   // the motor sits in the turret
    const double* fsw[1] = {fsw_};
    switchBox_.process(fsw, 1, inl, n);
    idle_ = (!anyOn && x_ == 0.0) ? idle_ + 1 : 0;
}

void SmokeFanSound::forceStats(std::vector<std::pair<std::string, double>>& out) const {
    for (auto& f : fs_) out.push_back({f.name, f.rms()});
}

// ------------------------------------------------------------- all of them
void AuxSound::init(const AuxParams& P, int parts, int fanStage, uint64_t seed) {
    P_ = &P;
    parts_ = parts;
    if (parts_ & PartFans) fans_.init(P, fanStage, 11 + seed);
    if (parts_ & PartTraverse) trav_.init(P, 21 + seed);
    if (parts_ & PartGenerator) gen_.init(P, 31 + seed);
    if (parts_ & PartSmokeFan) smoke_.init(P, 41 + seed);
}

void AuxSound::process(const AuxInput& in, float* const* out) {
    for (int s = 0; s < COUNT; ++s) std::fill(buf_[s], buf_[s] + BLOCK, 0.0);
    if (parts_ & PartFans) {
        double* o[CoolingFans::COUNT];
        for (int s = 0; s < CoolingFans::COUNT; ++s) o[s] = buf_[Fan1Outlet + s];
        fans_.process(in, o);
    }
    if (parts_ & PartTraverse) {
        double* o[TraverseSound::COUNT];
        for (int s = 0; s < TraverseSound::COUNT; ++s) o[s] = buf_[TurretRing + s];
        trav_.process(in, o);
    }
    if (parts_ & PartGenerator) gen_.process(in, buf_[Generator]);
    az_ = in.turretAzimuth;
    if (parts_ & PartSmokeFan) smoke_.process(in, buf_[SmokeFanInlet], buf_[SmokeFanOutlet]);
    for (int s = 0; s < COUNT; ++s)
        for (int k = 0; k < BLOCK; ++k) out[s][k] = float(buf_[s][k]);
}

const char* AuxSound::sourceName(int s) {
    static const char* N[COUNT] = {"fan1_outlet", "fan2_outlet", "fan3_outlet", "fan4_outlet", "fan_inlet_L", "fan_inlet_R",
                                   "fan_gearbox", "turret_ring", "turret_shell", "traverse_pump", "traverse_gearbox", "handwheel", "generator",
                                   "smoke_fan_inlet", "smoke_fan_outlet"};
    return (s >= 0 && s < COUNT) ? N[s] : "?";
}

void AuxSound::sourcePosition(int s, double xyz[3]) const {
    std::vector<double> v;
    if (s == SmokeFanInlet || s == SmokeFanOutlet) {      // turns with the turret (last block's azimuth)
        if (parts_ & PartSmokeFan) { smoke_.position(s - SmokeFanInlet, az_, xyz); return; }
        const Json& D = P_->root["smoke_fan"];
        const double c = std::cos(az_), sn = std::sin(az_);
        const double u = D["turret_uvw"][0].num(), vv = D["turret_uvw"][1].num(), w = D["turret_uvw"][2].num();
        xyz[0] = D["axis_x"].num() + c * u - sn * vv;
        xyz[1] = D["axis_y"].num() + sn * u + c * vv;
        xyz[2] = s == SmokeFanInlet ? w - P_->p("smoke_fan", "inlet_drop") : w + 0.05;
        return;
    }
    if (s <= Fan4Outlet) {
        const Json& a = P_->root["params"]["fan"]["positions"];
        const Json& q = a.isObject() ? a["value"] : a;
        for (int i = 0; i < 3; ++i) xyz[i] = q[size_t(s)][size_t(i)].num();
        return;
    }
    if (s == FanInletL || s == FanInletR) {
        const Json& a = P_->root["params"]["fan"]["intake_positions"];
        const Json& q = a.isObject() ? a["value"] : a;
        for (int i = 0; i < 3; ++i) xyz[i] = q[size_t(s - FanInletL)][size_t(i)].num();
        return;
    }
    switch (s) {
        case FanGearbox: v = P_->pa("fan", "gearbox_position"); break;
        case TurretRing: v = P_->pa("turret", "centre"); break;          // ring mesh, turret bottom
        case TurretShell: v = P_->pa("turret", "shell_position"); break; // shell, mid height
        case TraversePump: v = P_->pa("turret", "pump_position"); break;
        case TraverseGearbox: v = P_->pa("turret", "gearbox_position"); break;
        case Handwheel: v = P_->pa("manual", "position"); break;
        default: v = P_->pa("generator", "position"); break;
    }
    for (int i = 0; i < 3; ++i) xyz[i] = v[size_t(i)];
}

void AuxSound::forceStats(std::vector<std::pair<std::string, double>>& out) const {
    if (parts_ & PartFans) fans_.forceStats(out);
    if (parts_ & PartTraverse) trav_.forceStats(out);
    if (parts_ & PartGenerator) gen_.forceStats(out);
    if (parts_ & PartSmokeFan) smoke_.forceStats(out);
}

}  // namespace auxil
}  // namespace tanksnd
