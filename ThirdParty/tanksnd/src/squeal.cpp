#include "tanksnd/squeal.hpp"

#include <algorithm>
#include <cmath>

#include "tanksnd/track.hpp"

namespace tanksnd {

FallingFriction::FallingFriction() {
    for (int i = 0; i < N + 2; ++i) {
        const double v = std::max(std::min(i, N) * (TOP / N), 1e-6);
        drop[size_t(i)] = 0.5 * std::exp(-0.138 / v) + 0.5 * std::exp(-6.9 / v);
    }
}

// ------------------------------------------------------------------ one contact
void SquealContact::init(const std::vector<Mode>& modes) {
    modes_ = modes;
    const size_t n = modes.size();
    for (auto* v : {&q_, &v_, &a11_, &a12_, &a21_, &a22_, &b1_, &b2_, &g_, &r_}) v->assign(n, 0.0);
    for (size_t i = 0; i < n; ++i) { g_[i] = modes[i].gain; r_[i] = modes[i].rad; }
    tune(1, 0);
    reset();
}

void SquealContact::reset() {
    std::fill(q_.begin(), q_.end(), 0.0);
    std::fill(v_.begin(), v_.end(), 0.0);
    x_ = 0; slip_ = false; quiet_ = true;
}

void SquealContact::tune(double factor, double extraLoss) {
    // exact step of q'' + eta w q' + w^2 q = g F for a force that is constant within the sample
    constexpr double dt = 1 / FS;
    Z_ = 0;
    for (size_t i = 0; i < modes_.size(); ++i) {
        const double w = 2 * PI * modes_[i].f * factor, z = (modes_[i].eta + extraLoss) / 2, wd = w * std::sqrt(1 - z * z);
        const double e = std::exp(-z * w * dt), c = e * std::cos(wd * dt), s = e * std::sin(wd * dt);
        a11_[i] = c + z * w / wd * s; a12_[i] = s / wd; a21_[i] = -w * w / wd * s; a22_[i] = c - z * w / wd * s;
        b1_[i] = (1 - a11_[i]) / (w * w); b2_[i] = a12_[i];
        Z_ += g_[i] * g_[i] * b2_[i];
    }
}

void SquealContact::process(const FallingFriction& mu, double fall, const double* N, const double* v0, int n, double gain, double* out) {
    const size_t M = modes_.size();
    double energy = 0;
    for (int k = 0; k < n; ++k) {
        double free = 0;                                          // speed of the contact point without a force in this sample
        for (size_t m = 0; m < M; ++m) free += g_[m] * (a21_[m] * q_[m] + a22_[m] * v_[m]);
        const double a = v0[k] - free, aa = std::fabs(a), sign = a < 0 ? -1.0 : 1.0, ZN = Z_ * N[k];
        double F = 0;
        if (N[k] > 0) {
            // sliding: x + Z N mu(x) = |a|. A contact that slides goes on sliding as long as that has a solution
            bool slides = false;
            double y = 0;
            const bool sticks = aa <= ZN * mu.still;
            if (slip_ || !sticks) {
                y = slip_ ? std::max(std::fabs(x_), aa - ZN * mu.still) : aa;
                for (int it = 0; it < 5; ++it) {
                    const double d = 1 + ZN * mu.slope(y, fall), g = y + ZN * mu.at(y, fall) - aa;
                    y = std::max(y - g / std::max(d, 0.1), 0.0);
                    if (std::fabs(g) < 1e-9) break;
                }
                slides = y > 0 && std::fabs(y + ZN * mu.at(y, fall) - aa) < 1e-3 * aa + 1e-7;
            }
            if (slides) { F = (aa - y) / Z_ * sign; x_ = y * sign; slip_ = true; }
            else if (sticks) { F = a / Z_; x_ = 0; slip_ = false; }
            else { F = sign * N[k] * mu.at(aa, fall); x_ = a - Z_ * F; slip_ = true; }
        } else { x_ = a; slip_ = true; }
        double p = 0;
        for (size_t m = 0; m < M; ++m) {
            const double f = g_[m] * F, q = a11_[m] * q_[m] + a12_[m] * v_[m] + b1_[m] * f;
            v_[m] = a21_[m] * q_[m] + a22_[m] * v_[m] + b2_[m] * f;
            q_[m] = q;
            p += r_[m] * v_[m];
        }
        out[k] += gain * p;
        energy += p * p;
    }
    quiet_ = energy < 1e-12 * n;
}

// ------------------------------------------------------------------ one track
namespace {
using Mode = SquealContact::Mode;
// the modes that a contact at this point moves most
void collect(std::vector<Mode>& to, const ModeTable& t, const char* point, double along, double top, size_t count) {
    std::vector<Mode> all;
    const auto& g = t.gain.at(point);
    for (size_t i = 0; i < t.f.size(); ++i) if (t.f[i] < top) all.push_back({t.f[i], t.eta[i], g[i] * along, t.rad[i] * RHO_C});
    std::stable_sort(all.begin(), all.end(), [](const Mode& a, const Mode& b) { return std::fabs(a.gain) > std::fabs(b.gain); });
    if (all.size() > count) all.resize(count);
    to.insert(to.end(), all.begin(), all.end());
}
}  // namespace

void TrackSqueal::init(const Json& J, int side, uint64_t seed) {
    const Json& P = J["params"];
    const Json& G = J["geometry"];
    rng_.reseed(seed * 10 + 3 + uint64_t(side));
    pitch_ = G["pitch_m"].num();
    x_ = G["stations_x"].numArray();
    auto S = [&](const char* k) { return P.get(std::string("squeal.") + k); };
    pin_ = S("pin_radius"); rest_ = S("rest_tension");
    const auto R = P.at("squeal.bend_radius").numArray();
    std::copy_n(R.begin(), 3, bend_);
    slide_ = S("guide_height") / S("wheel_radius");
    touch_ = S("guide_touch"); wobble_ = S("load_wobble"); wobbleWay_ = S("wobble_way");
    wheelLoad_ = P.get("ground_slide.rest_load_n");
    patchFrom_ = S("patch_from"); patchSoft_ = S("patch_soft"); patchWay_ = S("patch_way"); patchCommon_ = S("patch_common");
    base_ = std::pow(10.0, S("gain_db") / 20);
    const char* names[4] = {"", "dry", "wet", "mud"};
    for (int k = Dry; k <= Mud; ++k) {
        auto of = [&](const char* what) { return P["squeal"][what][names[k]].num(); };
        friction_[size_t(k)].still = of("static_friction");
        friction_[size_t(k)].viscous = of("viscous");
        fallShare_[k] = of("fall");
        extraLoss_[k] = of("extra_loss");
    }
    const auto mu = P.at("squeal.side_friction").numArray(), shear = P.at("squeal.side_shear").numArray();
    for (size_t g = 0; g < 4; ++g) { sideMu_[g] = mu[g]; sideShear_[g] = shear[g]; }
    const int links = int(G["links_per_side"].num());
    squeaky_.resize(size_t(links)); tune_.resize(size_t(links));
    for (double& v : squeaky_) v = std::clamp(1 + S("link_spread") * rng_.normal(), 0.0, 1.3);
    for (double& v : tune_) v = 1 + S("tune_spread") * std::clamp(rng_.normal(), -2.5, 2.5);

    const double rad = std::sqrt(P.get("radiation.directivity_q") / (4 * PI)), top = S("highest_mode"), along = S("guide_along");
    auto cr = [&](const char* k) { return P.get(std::string("radiation.compact_radius.") + k); };
    const ModeTable link = ModeTable::fromJson(J["modes"]["link"], 0, rad, cr("link")), wheel = ModeTable::fromJson(J["modes"]["wheel"], 0, rad, cr("wheel")),
                    idler = ModeTable::fromJson(J["modes"]["idler"], 0, rad, cr("idler")), sprocket = ModeTable::fromJson(J["modes"]["sprocket"], 0, rad, cr("sprocket"));
    const size_t count = size_t(S("modes_per_part"));
    std::vector<Mode> pin, tooth, onIdler, onSprocket;
    collect(pin, link, "sprocket_window", 1, top, count);
    collect(tooth, link, "guide_tooth_tip", along, top, count);
    onIdler = tooth; onSprocket = tooth;
    collect(tooth, wheel, "rim_axial", along, top, count / 2);
    collect(onIdler, idler, "rim_axial", along, top, count / 2);
    collect(onSprocket, sprocket, "ring_axial", along, top, count / 2);
    for (int i = 0; i < COUNT; ++i) {
        Spot& s = spots_[size_t(i)];
        s = Spot();
        s.offset = rng_.uniform() * links;
        s.c.init(i < GUIDE1 ? pin : i == GUIDE_IDL ? onIdler : i == GUIDE_SPR ? onSprocket : tooth);
        s.at = i == SPR_IN || i == SPR_OUT || i == GUIDE_SPR ? Sprocket : i == IDL_IN || i == IDL_OUT || i == GUIDE_IDL ? Idler
             : i == FIRST || i < GUIDE1 + 3 ? WheelsFront : i < GUIDE1 + 6 ? WheelsMid : WheelsRear;
        if (i == LAST) s.at = WheelsRear;
    }
    patchRng_.reseed(seed * 10 + 5 + uint64_t(side));      // a stream of its own: the rest stays as it was
    common_ = patchRng_.normal();
    for (Spot& s : spots_) s.patch = patchRng_.normal();
    s_ = pull_ = yaw_ = level_ = 0;
    for (double& w : wander_) w = 0;
}

void TrackSqueal::set(State state, double gainDb) {
    state_ = state;
    if (state != Off) now_ = state;
    gain_ = std::pow(10.0, gainDb / 20);
}

void TrackSqueal::process(const Input& in, int n, float* const* out) {
    if (state_ == Off && level_ <= 0) return;
    const double block = n / FS, slow = 1 - std::exp(-block / 0.05), v = in.speed[n - 1];
    double travelled = 0;
    for (int k = 0; k < n; ++k) travelled += in.speed[k] / FS;
    const bool rests = travelled < 1e-3 * block;          // nothing slides: the forces stay locked in as they are
    if (rests) travelled = 0;
    else {
        pull_ += slow * (in.pull - pull_);
        yaw_ += slow * (in.yawRate - yaw_);
    }
    const double was = level_;
    level_ = state_ == Off ? std::max(level_ - block / 0.05, 0.0) : std::min(level_ + block / 0.05, 1.0);

    // ---- forces. The sprocket is in front: driving, it pulls on the upper run and so on the idler and the last wheel;
    // braking (or driving backwards) on the piece from the first wheel
    const double forward = in.backwards ? -pull_ : pull_, over = rest_ + std::max(forward, 0.0), front = rest_ + std::max(-forward, 0.0);
    double target[COUNT];
    target[SPR_IN] = target[IDL_IN] = target[IDL_OUT] = target[LAST] = over;
    target[SPR_OUT] = target[FIRST] = front;
    // sideways: a link stays where it was laid down while the vehicle turns; until it has come to x it has been dragged by
    // yaw / v ((xf - xc)^2 - (x - xc)^2) / 2, and the ground resists with mu W (1 - exp(-way / shear))
    const int g = std::clamp(in.ground, 0, 3);
    const double xf = x_.front(), xc = (x_.front() + x_.back()) / 2, bent = std::fabs(yaw_) / std::max(v, 0.05);
    auto side = [&](double x, double load) {
        const double first = in.backwards ? x_.back() : xf, way = bent * std::fabs((first - xc) * (first - xc) - (x - xc) * (x - xc)) / 2 + 0.13 * bent * std::fabs(x - xc);
        return sideMu_[g] * load * (1 - std::exp(-way / sideShear_[g])) * std::min(std::fabs(x - xc) / 0.3, 1.0);
    };
    for (int i = 0; i < 8; ++i) {
        const double W = wheelLoad_ * std::max(in.load[i], 0.0);
        // straight on: the teeth touch now and then
        const double m = std::exp(-v * block / 1.0);
        wander_[i] = m * wander_[i] + std::sqrt(1 - m * m) * rng_.normal();
        target[GUIDE1 + i] = side(x_[size_t(i)], W) + touch_ * W * std::max(wander_[i] - 0.5, 0.0);
    }
    target[GUIDE_IDL] = side(x_.back(), in.endForce[1]);
    target[GUIDE_SPR] = side(x_.front(), in.endForce[0]);

    const FallingFriction& mu = friction_[size_t(now_)];
    for (auto& s : sum_) std::fill_n(s.begin(), n, 0.0);
    const double links = double(squeaky_.size());
    const double keep = std::exp(-travelled / patchWay_), renew = std::sqrt(1 - keep * keep);
    if (patches_) common_ = keep * common_ + renew * patchRng_.normal();
    for (int i = 0; i < COUNT; ++i) {
        Spot& s = spots_[size_t(i)];
        if (patches_) s.patch = keep * s.patch + renew * patchRng_.normal();
        if (!rests) s.force += 0.3 * (target[i] - s.force);
        if (((s.force < 1 && s.last < 1) || rests) && s.c.quiet()) { s.last = 0; continue; }
        const bool pin = i < GUIDE1;
        const double ratio = !pin ? slide_ : pin_ / bend_[i <= SPR_OUT ? 0 : i <= IDL_OUT ? 1 : 2];
        const double m = std::exp(-travelled / wobbleWay_);
        s.wobble = m * s.wobble + std::sqrt(1 - m * m) * rng_.normal();
        const double N0 = s.last, N1 = std::max(s.force * (1 + wobble_ * s.wobble), 0.0);
        s.last = N1;
        double u = s_ / pitch_ + s.offset;
        for (int k = 0; k < n; ++k) {
            const double vk = rests ? 0 : in.speed[k];
            u += vk / FS / pitch_;
            const double part = u - std::floor(u);
            // one link hands over to the next
            const double share = std::min({part / 0.1, (1 - part) / 0.1, 1.0});
            N_[size_t(k)] = (N0 + (N1 - N0) * (k + 1) / n) * share;
            V_[size_t(k)] = vk * ratio;
        }
        const long long link = (long long)std::floor(u);
        if (link != s.link) {
            const size_t w = size_t(std::fmod(double(link), links));
            s.link = link;
            s.fall = std::min(fallShare_[now_] * squeaky_[w], 1.0);
            s.c.tune(tune_[w], extraLoss_[now_]);
        }
        double fall = s.fall;
        if (patches_) {
            const double z = patchCommon_ * common_ + std::sqrt(1 - patchCommon_ * patchCommon_) * s.patch;
            fall *= std::clamp((z - patchFrom_) / patchSoft_, 0.0, 1.0);
        }
        s.c.process(mu, fall, N_.data(), V_.data(), n, base_ * gain_, sum_[size_t(s.at)].data());
    }
    s_ += travelled;
    if (s_ > 1e4 * pitch_ * links) s_ -= 1e4 * pitch_ * links;
    for (int p = 0; p < PLACES; ++p) if (out[p]) for (int k = 0; k < n; ++k) out[p][k] += float(sum_[size_t(p)][size_t(k)] * (was + (level_ - was) * (k + 1) / n));
}

}  // namespace tanksnd
