#include "impact.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace tanksnd {
namespace {

// samples of rho / 4 pi dQ/dt from time t0 on, each the mean over its length: shorter pulses stay in the band
template <class Q> void steps(Q&& flow, double rho, double t0, float* out, int n) {
    double last = flow(-0.5 / FS - t0);
    for (int k = 0; k < n; ++k) {
        const double q = flow((k + 0.5) / FS - t0);
        out[k] += float(rho / (4 * PI) * (q - last) * FS);
        last = q;
    }
}

}  // namespace

void Impacts::init(const tanksnd_data* d, const Json& weapons, uint64_t seed) {
    gun_.load(weapons);
    const Json& P = weapons["params"];
    const Json& I = P["impact"];
    caseA_ = I.get("case_a"); yield_ = I.get("ground_yield"); cover_ = I.get("cover_db"); coverMax_ = I.get("cover_max_db");
    height_ = I.get("source_height"); nose_ = I.get("nose"); rebound_ = I.get("rebound"); force_ = I.get("tumble_force");
    drag_ = I.get("tumble_drag"); lopsided_ = I.get("lopsided"); wake_ = I.get("wake");
    density_ = I.at("soil_density").numArray();
    rho_ = P["common"].get("rho_air"); c_ = P["common"].get("c_air");
    const double tnt = P["blast"].get("tnt_energy");
    for (int i = 0; i < gun_.ammoCount(); ++i) {
        const weap::Ammo& a = gun_.ammo(i);
        Shell s;
        s.name = a.name; s.calibre = gun_.calibre(); s.length = a.length; s.mass = a.projectileMass; s.v0 = a.v0;
        s.twist = I.get("twist_gun");
        s.fill = I.has("fill_" + a.name) ? I.get("fill_" + a.name) : 0;
        if (s.fill > 0) s.energy = s.fill * (caseA_ + (1 - caseA_) / (1 + (s.mass - s.fill) / s.fill)) * yield_ * tnt;
        shells_.push_back(s);
    }
    Shell s;
    s.name = "sS"; s.calibre = gun_.mg34("bullet_d"); s.length = gun_.mg34("bullet_length"); s.mass = gun_.mg34("bullet_mass");
    s.v0 = gun_.mg34("v0"); s.twist = I.get("twist_mg");
    shells_.push_back(s);
    const double zero[3] = {0, 0, 0};
    for (Slot& q : slots_) {
        q.prop.reset(tanksnd_prop_create(d, zero, TANKSND_PROP_OMNI, MAX_DELAY));
        if (!q.prop) throw std::runtime_error("no propagation.json in the data folder");
        tanksnd_prop_set_minimum_phase(q.prop.get(), 1);
        q.ring.assign(size_t(RING), 0.f);
    }
    drawn_.assign(size_t(DRAWN), 0.f);
    rng_.reseed(seed);
}

void Impacts::setEnvironment(tanksnd_prop_env env) {
    env.body_screen = 0;
    for (Slot& q : slots_) if (q.prop) tanksnd_prop_set_env(q.prop.get(), &env);
}

int Impacts::shellIndex(const char* name) const {
    for (size_t i = 0; i < shells_.size(); ++i) if (shells_[i].name == name) return int(i);
    return -1;
}

double Impacts::coverDb(int shell, double depth) const {
    const double W = shells_[size_t(shell)].fill;
    return W > 0 ? std::min(cover_ * std::max(depth, 0.0) / std::cbrt(W), coverMax_) : 0;
}
double Impacts::burstPeak(int shell, double depth, double r) const {
    const double E = shells_[size_t(shell)].energy;
    return E > 0 ? gun_.blastAt(E, r).peakPa * std::pow(10.0, -coverDb(shell, depth) / 20) : 0;
}
double Impacts::burstPeakTime(int shell, double r) const {
    const double E = shells_[size_t(shell)].energy;
    return E > 0 ? gun_.blastAt(E, r).T : 0;
}

void Impacts::entry(const Hit& h, float* out, int n, double t0) const {
    const Shell& s = shells_[size_t(h.shell)];
    if (h.speed <= 0) return;
    const double t1 = (h.soil == 0 ? s.calibre : nose_ * s.length) / h.speed, t2 = std::max(h.inGround / 3, 2 * t1);
    const double q0 = PI / 4 * s.calibre * s.calibre * h.speed;
    steps([&](double t) {
        const double u = std::clamp(t / t1, 0.0, 1.0);
        return u <= 0 ? 0.0 : q0 * (u - std::sin(2 * PI * u) / (2 * PI)) * std::exp(-std::max(t - t1, 0.0) / t2);
    }, rho_, t0, out, n);
}

void Impacts::soil(const Hit& h, float* out, int n, double t0) const {
    if (h.thrown <= 0 || h.thrownEnergy <= 0) return;
    const double density = density_[size_t(std::clamp(h.soil, 0, int(density_.size()) - 1))];
    const double v = std::min(std::sqrt(2 * h.thrownEnergy / (density * h.thrown)), c_), T = 2 * std::cbrt(h.thrown) / v;
    steps([&](double t) {
        const double u = std::clamp(t / T, 0.0, 1.0);
        return h.thrown / T * (1 - std::cos(2 * PI * u));
    }, rho_, t0, out, n);
}

void Impacts::burst(const Hit& h, double r, float* out, int n, double t0) {
    if (!h.bursts || shells_[size_t(h.shell)].energy <= 0) return;
    weap::Event e;
    e.a = burstPeak(h.shell, h.depth, r); e.T = burstPeakTime(h.shell, r); e.tau = gun_.riseTime(e.a);
    e.r = r; e.segDur = 8 * e.T + 0.002; e.tStart = t0;
    gun_.render(e, out, n, r / 2);
}

double Impacts::Slot::away(const double p[3]) const {
    return std::sqrt((p[0] - pose[0]) * (p[0] - pose[0]) + (p[1] - pose[1]) * (p[1] - pose[1]) + (p[2] - height) * (p[2] - height));
}

// the path for a hit: one that lies on the way to it, a free one, or the one that is through first; -1: none
int Impacts::choose(const Hit& h, bool large, double height, const double* L) {
    const double dx = h.place[0] - L[0], dy = h.place[1] - L[1], flat = std::max(std::hypot(dx, dy), 1e-3);
    const double r = std::max(std::hypot(flat, height - L[2]), 3.0);
    int free = -1, first = -1;
    for (int i = 0; i < SLOTS; ++i) {
        const Slot& s = slots_[size_t(i)];
        if (s.left <= 0) { if (free < 0) free = i; continue; }
        const double sx = s.pose[0] - L[0], sy = s.pose[1] - L[1], rs = std::max(s.away(L), 3.0);
        const bool same = sx * dx + sy * dy > 0.9986 * flat * std::max(std::hypot(sx, sy), 1e-3) || r < 5;      // 3 degrees
        if (same && r >= rs && r < 1.3 * rs && std::fabs(s.height - height) < 1 + 0.02 * r) return i;
        if (!s.large && (first < 0 || s.left < slots_[size_t(first)].left)) first = i;
    }
    int i = free >= 0 ? free : first;
    if (i < 0 && large) for (int k = 0; k < SLOTS; ++k) if (i < 0 || slots_[size_t(k)].left < slots_[size_t(i)].left) i = k;
    if (i < 0) return -1;
    Slot& s = slots_[size_t(i)];
    if (s.left > 0) {
        std::fill(s.ring.begin(), s.ring.end(), 0.f);
        for (Whine& w : whines_) if (w.slot == i) w.slot = -1;
    }
    const double share = std::min(large ? 1.0 : 0.93, FARTHEST / flat);          // bullets that fall short of this one join it
    s.pose[0] = L[0] + share * dx; s.pose[1] = L[1] + share * dy; s.height = height;
    s.large = large; s.fresh = true; s.left = 1;
    const double pos[3] = {0, 0, height};
    tanksnd_prop_set_position(s.prop.get(), pos);
    return i;
}

void Impacts::add(const Hit& h, const double* L) {
    const Shell& shell = shells_[size_t(h.shell)];
    if (h.speed <= 0 && h.bursts)                                          // what was flying on is gone
        for (Whine& w : whines_) if (w.slot >= 0 && w.shell == h.shell) w.slot = -1;
    const double height = h.depth < 0 ? height_ - h.depth : height_;
    const int i = choose(h, shell.large(), height, L);
    if (i < 0) return;
    Slot& s = slots_[size_t(i)];
    const double dx = h.place[0] - L[0], dy = h.place[1] - L[1];
    const double r = std::max(std::sqrt(dx * dx + dy * dy + (height - L[2]) * (height - L[2])), 3.0), rs = std::max(s.away(L), 3.0);
    const double t0 = double(LATE) / FS + std::clamp(h.delay, 0.0, 0.2) + std::max((r - rs) / c_, 0.0);
    double first = t0;
    const bool bursts = h.bursts && shell.energy > 0;
    const double t1 = t0 + (h.speed > 0 ? h.inGround : 0) + (bursts ? gun_.arrivalTime(r, shell.energy) - r / c_ : 0);
    if (bursts) first = std::min(first, t1);
    const int from = std::max(int((first - 0.0045) * FS), 0);
    if (from + DRAWN + BLOCK > RING) return;
    std::fill(drawn_.begin(), drawn_.end(), 0.f);
    entry(h, drawn_.data(), DRAWN, t0 - double(from) / FS);
    soil(h, drawn_.data(), DRAWN, t0 - double(from) / FS);
    burst(h, r, drawn_.data(), DRAWN, std::max(t1 - double(from) / FS, 0.0045));
    const float g = float(rs / r);
    for (int k = 0; k < DRAWN; ++k) s.ring[(at_ + size_t(from + k)) & (RING - 1)] += g * drawn_[size_t(k)];
    s.left = std::max(s.left, (long long)(from + DRAWN + 1.05 * rs / c_ * FS) + tanksnd_prop_latency() + 4800);

    const double v = std::sqrt(h.leaves[0] * h.leaves[0] + h.leaves[1] * h.leaves[1] + h.leaves[2] * h.leaves[2]);
    if (v < 30) return;
    Whine* w = &whines_[0];
    for (Whine& q : whines_) if (q.slot < 0 || (w->slot >= 0 && q.age > w->age)) w = &q;
    *w = Whine{};
    w->slot = i; w->shell = h.shell;
    std::copy_n(h.place, 2, w->x);
    w->x[2] = height;
    std::copy_n(h.leaves, 3, w->v);
    w->r0 = rs;
    w->wait = t0 * FS;
    w->a = rng_.uniform(0, 2 * PI); w->b = rng_.uniform(0, 2 * PI);
    w->spin = shell.v0 / shell.twist * rebound_ * rng_.uniform(0.8, 1.2);
    w->tumble = w->spin * (0.125 * shell.calibre * shell.calibre) / (shell.length * shell.length / 12 + shell.calibre * shell.calibre / 16);
}

// one block of what flies on, into the block that the path gets next
void Impacts::whine(Whine& w, Slot& s, const double* L) {
    const Shell& shell = shells_[size_t(w.shell)];
    int k = 0;
    if (w.wait > 0) {
        k = int(std::min(w.wait, double(BLOCK)));
        w.wait -= k;
        if (k == BLOCK) return;
    }
    double d[3], r = 0, v = 0, to = 0;
    for (int q = 0; q < 3; ++q) { d[q] = L[q] - w.x[q]; r += d[q] * d[q]; v += w.v[q] * w.v[q]; to += w.v[q] * d[q]; }
    r = std::max(std::sqrt(r), 1.0); v = std::sqrt(v);
    const double side = 0.8 * shell.calibre * shell.length;
    const double D = std::max(1 - to / (r * c_), 0.25);                    // its time runs so much slower than ours
    const double F = force_ * 0.5 * rho_ * v * v * side, g = w.r0 / r / (4 * PI * c_) / D;
    const double fw = 0.4 * v / (shell.calibre + shell.length), K = std::tan(std::min(PI * fw / D / FS, 1.4)), c = 1 / (1 + 1.414 * K + K * K);
    const double noise = 1.414 * wake_ * F * 2 * PI * fw * g * std::sqrt(FS / (2 * 2.22 * fw / D));
    const double da = 4 * PI * w.tumble / D / FS, db = 2 * PI * w.spin / D / FS;
    const double ga = g * F * 4 * PI * w.tumble, gb = g * F * 2 * PI * lopsided_ * w.spin;
    const int n = BLOCK - k;
    for (; k < BLOCK; ++k) {
        w.a += da; w.b += db;
        const double hp = (rng_.normal() - (1.414 + K) * w.w1 - w.w2) * c, bp = K * hp + w.w1, lp = K * bp + w.w2;
        w.w1 = K * hp + bp; w.w2 = K * bp + lp;
        const double in = std::min(w.age * 1000, 1.0);
        s.ring[(at_ + size_t(k)) & (RING - 1)] += float(in * (ga * std::cos(w.a) + gb * std::cos(w.b) + noise * bp));
        w.age += 1 / FS / D;
    }
    w.a = std::remainder(w.a, 2 * PI); w.b = std::remainder(w.b, 2 * PI);
    const double dt = n / FS / D, slow = std::max(1 - rho_ * drag_ * side / (2 * shell.mass) * v * dt, 0.0);
    for (int q = 0; q < 3; ++q) { w.x[q] += w.v[q] * dt; w.v[q] *= slow; }
    w.v[2] -= 9.81 * dt;
    s.left = std::max(s.left, (long long)(1.05 * w.r0 / c_ * FS) + tanksnd_prop_latency() + 4800);
    if (v < 25 || w.age > 8 || (w.x[2] < 0 && w.age > 0.05)) w.slot = -1;     // too slow to be heard, or on the ground again
}

double Impacts::run(Slot& s, const double* L, double* to) {
    for (Whine& w : whines_) if (w.slot >= 0 && &slots_[size_t(w.slot)] == &s) whine(w, s, L);
    float* dry = &s.ring[at_];
    std::copy_n(dry, BLOCK, dry_.begin());
    std::fill_n(dry, BLOCK, 0.f);
    if (s.fresh) { tanksnd_prop_reset(s.prop.get(), s.pose, L); s.fresh = false; }
    tanksnd_prop_process(s.prop.get(), dry_.data(), BLOCK, s.pose, L, wet_.data());
    s.left -= BLOCK;
    to[0] = s.pose[0] - L[0]; to[1] = s.pose[1] - L[1]; to[2] = s.height - L[2];
    return std::max(s.away(L), 1e-3);
}

}  // namespace tanksnd
