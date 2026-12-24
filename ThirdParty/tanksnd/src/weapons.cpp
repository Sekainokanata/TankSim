// Weapon events, ported line by line from tank_weapon_sound/wsound (see weapons.hpp).
#include "tanksnd/weapons.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tanksnd {
namespace weap {

namespace {
constexpr double PI = 3.14159265358979323846;

double interp(double x, const std::vector<double>& xp, const std::vector<double>& fp) {   // np.interp
    if (x <= xp.front()) return fp.front();
    if (x >= xp.back()) return fp.back();
    size_t i = size_t(std::upper_bound(xp.begin(), xp.end(), x) - xp.begin());
    double w = (x - xp[i - 1]) / (xp[i] - xp[i - 1]);
    return fp[i - 1] + w * (fp[i] - fp[i - 1]);
}
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }

// scipy.optimize.brentq (Brent 1973), xtol 2e-12, rtol 4 eps
template <class F>
double brent(F f, double a, double b) {
    const double xtol = 2e-12, rtol = 4 * 2.220446049250313e-16;
    double fa = f(a), fb = f(b);
    if (fa * fb > 0) throw std::runtime_error("weapons: brent without a sign change");
    if (fa == 0) return a;
    if (fb == 0) return b;
    double pre = 0, cur = b, fpre = fa, fcur = fb, blk = 0, fblk = 0, spre = 0, scur = 0;
    pre = a;
    for (int it = 0; it < 200; ++it) {
        if (fpre * fcur < 0) { blk = pre; fblk = fpre; spre = scur = cur - pre; }
        if (std::fabs(fblk) < std::fabs(fcur)) {
            pre = cur; cur = blk; blk = pre;
            fpre = fcur; fcur = fblk; fblk = fpre;
        }
        double delta = (xtol + rtol * std::fabs(cur)) / 2;
        double sbis = (blk - cur) / 2;
        if (fcur == 0 || std::fabs(sbis) < delta) return cur;
        if (std::fabs(spre) > delta && std::fabs(fcur) < std::fabs(fpre)) {
            double stry;
            if (pre == blk) stry = -fcur * (cur - pre) / (fcur - fpre);
            else {
                double dpre = (fpre - fcur) / (pre - cur), dblk = (fblk - fcur) / (blk - cur);
                stry = -fcur * (fblk * dblk - fpre * dpre) / (dblk * dpre * (fblk - fpre));
            }
            if (2 * std::fabs(stry) < std::min(std::fabs(spre), 3 * std::fabs(sbis) - delta)) { spre = scur; scur = stry; }
            else { spre = sbis; scur = sbis; }
        } else { spre = sbis; scur = sbis; }
        pre = cur; fpre = fcur;
        if (std::fabs(scur) > delta) cur += scur;
        else cur += (sbis > 0 ? delta : -delta);
        fcur = f(cur);
    }
    return cur;
}
}  // namespace

double Weapons::P(const char* sec, const char* key) const {
    return (*raw_)[sec].at(key).num();
}

void Weapons::load(const Json& root) {
    root_ = root;
    raw_ = &root_["params"];
    const Json& R = *raw_;
    p0_ = P("common", "p0"); rho_ = P("common", "rho_air"); c_ = P("common", "c_air"); gamma_ = P("common", "gamma");
    eTnt_ = P("blast", "tnt_energy"); handoff_ = P("blast", "handoff_overpressure");
    lead_ = P("blast", "precursor_lead"); riseRef_ = P("blast", "rise_time_ref");
    propE_ = P("blast", "propellant_energy"); heatFrac_ = P("blast", "barrel_heat_frac");
    blastFrac_ = P("blast", "blast_frac_of_rest");
    lobe_ = R["blast"].has("lobe_horizontal") ? P("blast", "lobe_horizontal") : 0.0;
    stretch_ = R["blast"].at("weak_shock_stretch").boolean();
    calibre_ = P("gun", "calibre"); tube_ = P("gun", "tube_length");
    gun_ = {P("gun", "recoil_mass"), P("gun", "gas_velocity_factor"), R["gun"].at("recoil_share")[0].num(),
            P("gun", "recoil_length"), P("gun", "recup_pressure") * P("gun", "recup_area"), P("gun", "recup_compression"),
            P("gun", "barrel_time"), P("gun", "runout_speed"), P("gun", "runout_buffer"), P("gun", "battery_speed")};
    auto m = R["positions"].at("muzzle").numArray();
    muzzle_ = {m[0], m[1], m[2]};
    ammo_.clear();
    for (const auto& kv : R["ammo"].items()) {
        Ammo a;
        a.name = kv.first;
        a.projectileMass = kv.second.at("projectile_mass").num();
        a.chargeMass = kv.second.at("charge_mass").num();
        a.v0 = kv.second.at("v0").num();
        a.length = kv.second.at("length").num();
        a.cdScale = kv.second.at("cd_scale").num();
        ammo_.push_back(a);
    }
    const char* tabs[2] = {"blast", "mg34"};
    for (int t = 0; t < 2; ++t) {
        dTh_[t] = R[tabs[t]].at("directivity_theta").numArray();
        dDb_[t] = R[tabs[t]].at("directivity_db").numArray();
        dDv_[t].clear();
        if (R[tabs[t]].has("directivity_db_vertical") && !R[tabs[t]].at("directivity_db_vertical").isNull())
            dDv_[t] = R[tabs[t]].at("directivity_db_vertical").numArray();
        // blast._norm_db: mean energy factor over the sphere (721 points, sin weight)
        double sl = 0, sw = 0;
        for (int i = 0; i < 721; ++i) {
            double th = 180.0 * i / 720.0, w = std::sin(th * PI / 180.0);
            double l = dDv_[t].empty() ? std::pow(10.0, tableDb(t, 0, th) / 10.0)
                                       : 0.5 * (lin(th, 0.0, t) + lin(th, 1.0, t));
            sl += l * w; sw += w;
        }
        norm_[t] = 10 * std::log10(sl / sw);
    }
    whK_ = P("shock", "whitham_k"); durK_ = P("shock", "duration_k"); bMin_ = P("shock", "b_min");
    g_ = P("shock", "gravity");
    cdM_.clear(); cdV_.clear();
    const Json& cdt = R["shock"].at("cd_supersonic");
    for (size_t i = 0; i < cdt.size(); ++i) { cdM_.push_back(cdt[i][0].num()); cdV_.push_back(cdt[i][1].num()); }
    const size_t cap = 12100;                       // t_max 6 s / dt 0.5 ms + margin
    tt_.assign(cap, 0.0); ts_.assign(cap, 0.0); tx_.assign(cap, Vec3{{0, 0, 0}});
    nTraj_ = 0;
    const Json& bl = root_["bl_event"];
    os_ = int(bl["oversample"].num());
    fir_ = bl["fir"].numArray();
    centre_ = int(bl["fir_centre"].num());
    hi_.assign(size_t(std::ceil((maxSeg_ + 2 * 64.0 / FS + 1.0 / FS) * FS * os_)) + 16, 0.0);
}

void Weapons::useMg34() {
    Ammo a;
    a.name = "sS";
    a.projectileMass = mg34("bullet_mass"); a.chargeMass = mg34("charge_mass"); a.v0 = mg34("v0"); a.length = mg34("bullet_length");
    ammo_.assign(1, a);
    calibre_ = mg34("bullet_d");
}

int Weapons::ammoIndex(const std::string& name) const {
    for (size_t i = 0; i < ammo_.size(); ++i) if (ammo_[i].name == name) return int(i);
    return -1;
}

// ------------------------------------------------------------------ blast.py
EnergyBudget Weapons::energyBudget(int i) const {
    const Ammo& a = ammo_[size_t(i)];
    EnergyBudget e;
    e.E_chem = a.chargeMass * propE_;
    e.E_projectile = 0.5 * a.projectileMass * a.v0 * a.v0;
    e.E_heat = heatFrac_ * e.E_chem;
    e.E_rest = std::max(e.E_chem - e.E_projectile - e.E_heat, 0.05 * e.E_chem);
    e.E_blast = blastFrac_ * e.E_rest;
    double A = PI * (calibre_ / 2) * (calibre_ / 2);
    double mAir = rho_ * A * tube_;
    e.E_precursor = 0.5 * mAir * a.v0 * a.v0;
    e.r_star_doc = 0.73 * std::cbrt(e.E_blast / (rho_ * c_ * c_));
    return e;
}

double Weapons::kinneyRatio(double Z) const {
    return 808 * (1 + std::pow(Z / 4.5, 2)) /
           (std::sqrt(1 + std::pow(Z / 0.048, 2)) * std::sqrt(1 + std::pow(Z / 0.32, 2)) * std::sqrt(1 + std::pow(Z / 1.35, 2)));
}

double Weapons::kinneyTd(double Z) const {
    return 1e-3 * 980 * (1 + std::pow(Z / 0.54, 10)) /
           ((1 + std::pow(Z / 0.02, 3)) * (1 + std::pow(Z / 0.74, 6)) * std::sqrt(1 + std::pow(Z / 6.9, 2)));
}

void Weapons::peakAndDuration(double r, double E, double& Pk, double& T) const {
    double s = std::pow(E / eTnt_, 1.0 / 3.0);
    double Z = r / s;
    Pk = p0_ * kinneyRatio(Z);
    T = kinneyTd(Z) * s;
}

double Weapons::handoffRadius(double E) const {
    double s = std::pow(E / eTnt_, 1.0 / 3.0);
    return brent([&](double r) { return kinneyRatio(r / s) - handoff_; }, 1e-3, 1e5);
}

double Weapons::tableDb(int t, int which, double th) const {
    return interp(th, dTh_[t], which ? dDv_[t] : dDb_[t]);
}

double Weapons::lin(double th, double s2, int t) const {
    double eh = std::pow(10.0, tableDb(t, 0, th) / 10.0);
    if (dDv_[t].empty()) return eh;
    double ev = std::pow(10.0, tableDb(t, 1, th) / 10.0);
    return eh * (1 - s2) + ev * s2;
}

double Weapons::directivityDb(double cosTheta, double sinElev, int t) const {
    double th = std::acos(std::min(1.0, std::max(-1.0, cosTheta))) * 180.0 / PI;
    if (!dDv_[t].empty()) return 10 * std::log10(lin(th, sinElev * sinElev, t)) - norm_[t];
    double L = tableDb(t, 0, th) - norm_[t];
    if (t == BLAST && L > 0) L *= 1 - lobe_ * sinElev * sinElev;
    return L;
}

void Weapons::directionTerms(const Vec3& src, const Vec3& bore, const Vec3& dest, double& c, double& sEl, double& r) {
    Vec3 d{{dest[0] - src[0], dest[1] - src[1], dest[2] - src[2]}};
    r = norm(d);
    double rr = std::max(r, 1e-9);
    Vec3 u{{d[0] / rr, d[1] / rr, d[2] / rr}};
    double bn = norm(bore);
    Vec3 b{{bore[0] / bn, bore[1] / bn, bore[2] / bn}};
    c = dot(u, b);
    Vec3 perp{{u[0] - c * b[0], u[1] - c * b[1], u[2] - c * b[2]}};
    double pn = norm(perp);
    if (pn < 1e-9) { sEl = 0.0; return; }
    Vec3 up{{-b[2] * b[0], -b[2] * b[1], 1.0 - b[2] * b[2]}};
    double un = norm(up);
    for (auto& v : up) v /= un;
    sEl = std::fabs(dot(perp, up)) / pn;
}

double Weapons::riseTime(double dp) const {
    double tau = riseRef_ * 1000.0 / std::max(dp, 1e-6);
    return std::min(3e-3, std::max(2e-5, tau));
}

BlastInfo Weapons::muzzleEvent(double E, double r, double cosTheta, double sinElev, int table) const {
    const double dirDb = directivityDb(cosTheta, sinElev, table);
    BlastInfo bi = blastAt(E * std::pow(10.0, dirDb / 10.0), r);
    bi.dirDb = dirDb;
    return bi;
}

BlastInfo Weapons::blastAt(double Edir, double r) const {      // blast_params
    BlastInfo bi;
    bi.Edir = Edir;
    double rh = handoffRadius(Edir);
    double re = std::min(std::max(r, 0.3), rh);
    double Pk, T;
    peakAndDuration(re, Edir, Pk, T);
    Pk = Pk * re / std::max(r, re);
    if (r > rh && stretch_) {
        double Ph = handoff_ * p0_;
        double eps = Ph / (rho_ * c_ * c_), beta = (gamma_ + 1) / 2;
        double S = std::sqrt(1 + 2 * beta * eps * rh / (c_ * T) * std::log(r / rh));
        Pk /= S; T *= S;
    }
    bi.peakPa = Pk; bi.T = T; bi.rHandoff = rh;
    bi.rise = riseTime(Pk);
    return bi;
}

double Weapons::arrivalTime(double r, double Edir) const {
    double rh = handoffRadius(Edir);
    const double r0 = 0.3;
    double hi = std::max(std::min(r, rh), r0 + 1e-6);
    const int N = 200;
    double t = 0, prev = 0, xprev = 0;
    for (int i = 0; i < N; ++i) {
        double x = r0 + (hi - r0) * i / double(N - 1);
        if (i == N - 1) x = hi;
        double Pk, T;
        peakAndDuration(x, Edir, Pk, T);
        double Ms = std::sqrt(1 + (gamma_ + 1) / (2 * gamma_) * Pk / p0_);
        double y = 1.0 / (Ms * c_);
        if (i > 0) t += 0.5 * (y + prev) * (x - xprev);
        prev = y; xprev = x;
    }
    t += r0 / c_ / 3.0;
    if (r > rh) t += (r - rh) / c_;
    return t;
}

// ------------------------------------------------------------------ shock.py
double Weapons::cd(double M, double scale) const { return scale * interp(M, cdM_, cdV_); }

void Weapons::fly(const Vec3& muzzle, const Vec3& direction, int ai, const Vec3* heard) {
    const Ammo& a = ammo_[size_t(ai)];
    const double dt = 5e-4, tMax = 6.0;
    double d = calibre_;
    double A = PI * d * d / 4;
    double k = 0.5 * rho_ * A / a.projectileMass;
    double cs = a.cdScale;
    auto acc = [&](const Vec3& v) {
        double s = norm(v);
        double f = -k * cd(s / c_, cs) * s;
        return Vec3{{f * v[0], f * v[1], f * v[2] - g_}};
    };
    double un = norm(direction);
    Vec3 x = muzzle, v{{a.v0 * direction[0] / un, a.v0 * direction[1] / un, a.v0 * direction[2] / un}};
    trajD_ = d; trajL_ = a.length;
    size_t n = 0;
    tt_[n] = 0; tx_[n] = x; ts_[n] = norm(v); ++n;
    double t = 0, first = 1e30;
    size_t past = 0;
    while (t < tMax && n < tt_.size()) {
        Vec3 k1v = acc(v), k1x = v;
        Vec3 v2, v3, v4;
        for (int c = 0; c < 3; ++c) v2[size_t(c)] = v[size_t(c)] + 0.5 * dt * k1v[size_t(c)];
        Vec3 k2v = acc(v2), k2x = v2;
        for (int c = 0; c < 3; ++c) v3[size_t(c)] = v[size_t(c)] + 0.5 * dt * k2v[size_t(c)];
        Vec3 k3v = acc(v3), k3x = v3;
        for (int c = 0; c < 3; ++c) v4[size_t(c)] = v[size_t(c)] + dt * k3v[size_t(c)];
        Vec3 k4v = acc(v4), k4x = v4;
        for (size_t c = 0; c < 3; ++c) {
            x[c] = x[c] + dt / 6 * (k1x[c] + 2 * k2x[c] + 2 * k3x[c] + k4x[c]);
            v[c] = v[c] + dt / 6 * (k1v[c] + 2 * k2v[c] + 2 * k3v[c] + k4v[c]);
        }
        t += dt;
        tt_[n] = t; tx_[n] = x; ts_[n] = norm(v); ++n;
        if (x[2] < -50) break;
        if (heard) {                       // the sound of each point comes earlier and earlier, then later and later
            const double at = t + norm(Vec3{{(*heard)[0] - x[0], (*heard)[1] - x[1], (*heard)[2] - x[2]}}) / c_;
            if (at < first) { first = at; past = n; }
            else if (n > past + 8) break;
        }
    }
    nTraj_ = int(n);
}

ShockInfo Weapons::shockAt(const Vec3& L) const {
    ShockInfo s;
    int n = nTraj_, nSup = n;
    for (int i = 0; i < n; ++i) if (!(ts_[size_t(i)] > c_ * 1.0005)) { nSup = i; break; }
    if (nSup < 3) return s;
    auto ta = [&](int i) {
        const Vec3& x = tx_[size_t(i)];
        Vec3 d{{L[0] - x[0], L[1] - x[1], L[2] - x[2]}};
        return tt_[size_t(i)] + norm(d) / c_;
    };
    int im = 0;
    double best = ta(0);
    for (int i = 1; i < nSup; ++i) { double v = ta(i); if (v < best) { best = v; im = i; } }
    if (im == 0 || im >= nSup - 1) return s;
    double y0 = ta(im - 1), y1 = ta(im), y2 = ta(im + 1);
    double den = y0 - 2 * y1 + y2;
    double frac = den > 0 ? 0.5 * (y0 - y2) / den : 0.0;
    frac = std::min(1.0, std::max(-1.0, frac));
    double j = im + frac;
    int k = int(std::floor(j));
    double w = j - k;
    int k1 = std::min(k + 1, n - 1);
    Vec3 xe;
    for (size_t c = 0; c < 3; ++c) xe[c] = tx_[size_t(k)][c] * (1 - w) + tx_[size_t(k1)][c] * w;
    double te = tt_[size_t(k)] * (1 - w) + tt_[size_t(k1)] * w;
    double M = (ts_[size_t(k)] * (1 - w) + ts_[size_t(k1)] * w) / c_;
    Vec3 d{{L[0] - xe[0], L[1] - xe[1], L[2] - xe[2]}};
    double rRay = norm(d);
    s.valid = true;
    s.tEmit = te; s.tArr = te + rRay / c_; s.xEmit = xe; s.M = M; s.rRay = rRay;
    s.b = rRay * std::sqrt(std::max(1 - 1 / (M * M), 0.0));
    for (size_t c = 0; c < 3; ++c) s.dir[c] = d[c] / rRay;
    // whitham
    double b = std::max(s.b, bMin_), m2 = M * M - 1;
    s.dp = whK_ * p0_ * std::pow(m2, 0.125) * trajD_ / (std::pow(b, 0.75) * std::pow(trajL_, 0.25));
    s.T = durK_ * M * std::pow(b, 0.25) * trajD_ / (c_ * std::pow(m2, 0.375) * std::pow(trajL_, 0.25));
    s.tau = riseTime(s.dp);
    return s;
}

// ------------------------------------------------------------------ gunmech.recoil_sim
RecoilSummary Weapons::recoil(int ai, double tEnd) const {
    const Ammo& a = ammo_[size_t(ai)];
    const double dt = 1.0 / FS;
    const Gun& G = gun_;
    double m = G.m;
    double I = a.projectileMass * a.v0 + a.chargeMass * G.gasF * a.v0;
    double Efree = I * I / (2 * m);
    double Er = (1 - G.share0) * Efree;
    double vr = std::sqrt(2 * Er / m);
    double s = G.s, Frec0 = G.Frec0, kc = G.kc;
    double Erec = Frec0 * s * (1 + (kc - 1) / 2);
    double Fb = std::max(Er - Erec, 0.0) / s;
    double tb = G.tb, vro = G.vro, rob = G.rob, vbat = G.vbat;
    double cro = Frec0 * (1 + (kc - 1) * 0.5) / (vro * vro);
    int n = int(tEnd * FS);
    double xi = 0, vi = 0, maxX = 0, vHit = -1, tBat = -1;
    int ph = 0, firstStop = -1;
    for (int i = 0; i < n; ++i) {
        double t = i * dt;
        double frec = Frec0 * (1 + (kc - 1) * std::max(xi, 0.0) / s);
        if (ph == 0) {
            double u = std::min(t / (tb * 1.6), 1.0);
            vi = vr * (3 * u * u - 2 * u * u * u);
            if (u >= 1.0) ph = 1;
        } else if (ph == 1) {
            double acc = -(Fb + frec) / m;
            vi += acc * dt;
            if (vi <= 0) { vi = 0.0; ph = 2; }
        } else if (ph == 2) {
            double sp = -vi, c = cro;
            if (xi < rob) c = frec / std::pow(std::max(vbat, 1e-3), 2);
            double drag = c * sp * sp;
            double acc = (-frec + drag) / m;
            vi += acc * dt;
            if (xi <= 0) { ph = 3; tBat = t; vHit = -vi; xi = 0.0; vi = 0.0; }
        } else {
            vi = 0.0;
        }
        if (ph == 0 || ph == 1 || ph == 2) xi += vi * dt;
        maxX = std::max(maxX, xi);
        if (firstStop < 0 && ph >= 2) firstStop = i;
    }
    RecoilSummary r;
    r.vRecoil = vr; r.Efree = Efree; r.Erecoil = Er; r.Fbuffer = Fb; r.Frec0 = Frec0;
    r.tRecoilEnd = firstStop < 0 ? 0.0 : double(firstStop) / FS;
    r.tBattery = tBat; r.vBattery = tBat >= 0 ? vHit : -1; r.Ifree = I; r.maxX = maxX;
    return r;
}

// ------------------------------------------------------------------ shot and drawing
double Event::eval(double t) const {
    if (kind == 2) {                                   // shock.n_wave
        double u = t - t0;
        double s1 = 0.5 * (1 + std::tanh(u / tau)), s2 = 0.5 * (1 + std::tanh((T - u) / tau));
        double cl = std::min(std::max(u, 0.0), T);
        return a * (1 - 2 * cl / T) * s1 * s2;
    }
    if (t < 0) return 0.0;                             // blast.friedlander
    return a * (1 - t / T) * std::exp(-t / T) * (1 - std::exp(-t / tau));
}

Shot Weapons::mainGunShot(int ai, const Vec3& mz, const Vec3& bore, const Vec3& L, double tShot) {
    Shot sh;
    EnergyBudget eb = energyBudget(ai);
    double c, sEl, r;
    directionTerms(mz, bore, L, c, sEl, r);
    sh.blast = muzzleEvent(eb.E_blast, r, c, sEl, BLAST);
    double ta = arrivalTime(r, sh.blast.Edir);
    sh.rBlast = r; sh.tBlast = tShot + ta;
    Event& b = sh.ev[sh.count++];
    b.kind = 0; b.tStart = tShot + ta; b.segDur = 8 * sh.blast.T + 0.04;
    b.a = sh.blast.peakPa; b.T = sh.blast.T; b.tau = sh.blast.rise; b.r = r;
    sh.precursor = muzzleEvent(eb.E_precursor, r, c, sEl, MG34);
    Event& p = sh.ev[sh.count++];
    p.kind = 1; p.tStart = tShot + ta - lead_ * std::min(1.0, 10.0 / r); p.segDur = 8 * sh.precursor.T + 0.02;
    p.a = sh.precursor.peakPa; p.T = sh.precursor.T; p.tau = sh.precursor.rise; p.r = r;
    fly(mz, bore, ai, &L);
    sh.shock = shockAt(L);
    if (sh.shock.valid) {
        Event& s = sh.ev[sh.count++];
        s.kind = 2; s.t0 = 3 * sh.shock.tau;
        s.tStart = tShot + sh.shock.tArr - s.t0; s.segDur = sh.shock.T + 6 * sh.shock.tau + 0.02;
        s.a = sh.shock.dp; s.T = sh.shock.T; s.tau = sh.shock.tau; s.r = sh.shock.rRay;
    }
    return sh;
}

void Weapons::render(const Event& e, float* out, int nOut, double gain) {
    // render._path placement (pre 4 ms), then dsp.bl_event on the segment
    const double pre = 0.004, preBl = 64.0 / FS;
    const double fsHi = double(FS) * os_;
    long i0 = long(std::floor(e.tStart * FS - pre * FS));
    double frac0 = e.tStart - double(i0) / FS;
    long nSeg = long((e.segDur + pre) * FS) + 512;
    // 2026-12-18 (本拠レビュー v3, dsp.bl_event): the oversampled grid starts on the 48 kHz grid
    // (ib = floor), so output sample m is time (ib + m) / FS and the fraction of frac0 is kept.
    // Before: grid from frac0 - preBl and ib = nearbyint(...) (event start rounded, +-10.4 us).
    long ib = long(std::floor((frac0 - preBl) * FS));
    double t0 = double(ib) / FS;
    size_t nHi = size_t(std::ceil((e.segDur + 2 * preBl + 1.0 / FS) * fsHi));
    nHi = std::min(nHi, hi_.size());
    // behind the front a blast is so smooth that its samples are its values: only the front is drawn finely
    long mSmooth = long((nHi + size_t(os_) - 1) / size_t(os_));
    const long mEnd = mSmooth;
    if (e.kind != 2) {
        const long front = long(std::ceil((std::max(frac0, 0.0) + 40 * e.tau) * FS)) - ib + centre_ / os_ + 4;
        if (front < mSmooth) { mSmooth = front; nHi = std::min(nHi, size_t(mSmooth * os_ + centre_ + 1)); }
    }
    for (size_t k = 0; k < nHi; ++k) hi_[k] = e.eval((t0 + double(k) / fsHi) - frac0);
    const int nf = int(fir_.size());
    for (long m = 0; m < mEnd; ++m) {
        long iSeg = ib + m;
        if (iSeg < 0 || iSeg >= nSeg) continue;
        long io = i0 + iSeg;
        if (io < 0 || io >= nOut) continue;
        if (m >= mSmooth) { out[io] += float(gain * e.eval(t0 + double(m) / FS - frac0)); continue; }
        long base = long(os_) * m + centre_;
        int jlo = int(std::max(0L, base - long(nHi) + 1)), jhi = int(std::min(long(nf) - 1, base));
        double y = 0;
        for (int j = jlo; j <= jhi; ++j) y += fir_[size_t(j)] * hi_[size_t(base - j)];
        out[io] += float(gain * y);
    }
}

}  // namespace weap
}  // namespace tanksnd
