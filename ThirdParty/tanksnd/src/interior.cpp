#include "tanksnd/interior.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <stdexcept>

#if defined(__SSE2__) || defined(_M_X64)
#include <emmintrin.h>
#define TANKSND_SSE2
#endif

namespace tanksnd {

using cf = std::complex<float>;
using namespace pconv;

namespace pconv {
constexpr int FRAME[2] = {FM, F2};

Ffts::Ffts() { head.init(N1); for (int t = 0; t < 2; ++t) tail[t].init(2 * FRAME[t]); }

void partition(const float* h, int taps, int p2, PartIr& out, const Ffts& f, int lateHigh, int lowBins) {
    const int P[2] = {PM, p2};
    out.head.assign(size_t(P1) * K1, cf());
    for (int t = 0; t < 2; ++t) out.tail[t].assign(size_t(P[t]) * size_t(FRAME[t] + 1), cf());
    out.bins.assign(size_t(p2), F2 + 1);
    for (int p = lateHigh; p < p2; ++p) out.bins[size_t(p)] = lowBins;
    out.zero = true;
    for (int i = 0; i < taps; ++i) if (h[i] != 0.f) { out.zero = false; break; }
    if (out.zero) return;
    std::vector<double> t(2 * F2);
    std::vector<std::complex<double>> X(F2 + 1);
    auto part = [&](const RealFft& fft, int from, int F, int bins, cf* to) {
        std::fill(t.begin(), t.begin() + 2 * F, 0.0);
        for (int j = 0; j < F; ++j) t[size_t(j)] = from + j < taps ? h[from + j] : 0.f;
        fft.forward(t.data(), X.data());
        for (int k = 0; k < bins; ++k) to[k] = cf(X[size_t(k)]);
    };
    for (int p = 0; p < P1; ++p) part(f.head, p * B, B, K1, &out.head[size_t(p) * K1]);
    for (int p = 0; p < PM; ++p) part(f.tail[0], (2 + p) * FM, FM, FM + 1, &out.tail[0][size_t(p) * (FM + 1)]);
    for (int p = 0; p < p2; ++p) part(f.tail[1], (2 + p) * F2, F2, out.bins[size_t(p)], &out.tail[1][size_t(p) * (F2 + 1)]);
}
}  // namespace pconv

// ------------------------------------------------------------------ PartConv
void PartConv::init(int nIn, int nOut, int p2) {
    nIn_ = nIn; nOut_ = nOut; p2_ = p2;
    idleBlocks_ = SL * (p2 + 3) + 34;
    fft_.init(N1);
    t_.assign(2 * F2, 0.0);
    c_.assign(F2 + 1, {});
    for (int t = 0; t < 2; ++t) {
        Tail& T = tail_[t];
        T.F = FRAME[t]; T.K = T.F + 1; T.slices = T.F / B; T.P = t ? p2 : PM;
        T.inSlices = t ? 14 : 3;                 // the last blocks of a frame are for the outputs
        T.fft.init(2 * T.F);
        T.acc.assign(size_t(nOut) * size_t(T.K), cf());
        T.out.assign(size_t(nOut) * 2 * size_t(T.F), 0.0);
    }
    in_.assign(size_t(nIn), In());
    for (auto& x : in_) {
        x.head.assign(size_t(P1) * K1, cf());
        for (int t = 0; t < 2; ++t) {
            x.tail[t].assign(size_t(std::max(tail_[t].P, 1)) * size_t(tail_[t].K), cf());
            x.ring[t].assign(3 * size_t(tail_[t].F), 0.0);
        }
        x.cur.assign(B, 0.0); x.prev.assign(B, 0.0);
    }
    acc_.assign(size_t(nOut) * K1, cf());
    reset();
}

void PartConv::reset() {
    blk_ = 0;
    for (auto& x : in_) {
        std::fill(x.head.begin(), x.head.end(), cf());
        for (int t = 0; t < 2; ++t) {
            std::fill(x.tail[t].begin(), x.tail[t].end(), cf());
            std::fill(x.ring[t].begin(), x.ring[t].end(), 0.0);
        }
        std::fill(x.cur.begin(), x.cur.end(), 0.0);
        std::fill(x.prev.begin(), x.prev.end(), 0.0);
        x.lastBlk = -1; x.got = false;
    }
    std::fill(acc_.begin(), acc_.end(), cf());
    for (Tail& T : tail_) {
        std::fill(T.acc.begin(), T.acc.end(), cf());
        std::fill(T.out.begin(), T.out.end(), 0.0);
    }
}

void PartConv::setInput(int i, const float* x, float gain) {
    if (i < 0 || i >= nIn_) return;
    In& s = in_[i];
    if (!s.got) { for (int n = 0; n < B; ++n) s.cur[n] = double(x[n]) * gain; s.got = true; }
    else for (int n = 0; n < B; ++n) s.cur[n] += double(x[n]) * gain;
    s.lastBlk = blk_;
}

// acc += a * b (complex, interleaved floats). Written out so that the compiler vectorises it
// (std::complex<float> operator* checks for inf / nan without -ffast-math).
static inline void mac(cf* acc, const cf* a, const cf* b, int n) {
    float* __restrict o = reinterpret_cast<float*>(acc);
    const float* __restrict x = reinterpret_cast<const float*>(a);
    const float* __restrict y = reinterpret_cast<const float*>(b);
    int k = 0;
#ifdef TANKSND_SSE2                              // not every compiler makes this of the loop below
    const __m128 minus = _mm_castsi128_ps(_mm_set_epi32(0, int(0x80000000u), 0, int(0x80000000u)));
    for (; k + 2 <= n; k += 2) {
        const __m128 u = _mm_loadu_ps(x + 2 * k), v = _mm_loadu_ps(y + 2 * k);
        const __m128 re = _mm_mul_ps(_mm_shuffle_ps(u, u, _MM_SHUFFLE(2, 2, 0, 0)), v);
        const __m128 im = _mm_mul_ps(_mm_shuffle_ps(u, u, _MM_SHUFFLE(3, 3, 1, 1)), _mm_shuffle_ps(v, v, _MM_SHUFFLE(2, 3, 0, 1)));
        _mm_storeu_ps(o + 2 * k, _mm_add_ps(_mm_loadu_ps(o + 2 * k), _mm_add_ps(re, _mm_xor_ps(im, minus))));
    }
#endif
    for (; k < n; ++k) {
        const float xr = x[2 * k], xi = x[2 * k + 1], yr = y[2 * k], yi = y[2 * k + 1];
        o[2 * k] += xr * yr - xi * yi;
        o[2 * k + 1] += xr * yi + xi * yr;
    }
}

// one slice of a frame's work: the inputs one after the other, then the outputs
void PartConv::late(int t, const Route& r) {
    Tail& T = tail_[t];
    if (T.P < 1) return;
    const size_t F = size_t(T.F), K = size_t(T.K);
    const int s = int(blk_ % T.slices);
    const int64_t w = blk_ / T.slices;           // frame being filled; window for output frame w + 1
    if (s == 0) std::fill(T.acc.begin(), T.acc.end(), cf());
    if (s < T.inSlices) {
        const int64_t rr = w - 1;                // newest complete frame
        const size_t ra = size_t((rr + 2) % 3) * F, rb = size_t((rr + 3) % 3) * F;
        for (int i = s; i < nIn_; i += T.inSlices) {
            In& x = in_[size_t(i)];
            if (!active(i)) continue;
            const double* ring = x.ring[t].data();
            std::copy(ring + ra, ring + ra + F, t_.begin());
            std::copy(ring + rb, ring + rb + F, t_.begin() + int64_t(F));
            T.fft.forward(t_.data(), c_.data());
            cf* slot = &x.tail[t][size_t((rr % T.P + T.P) % T.P) * K];
            for (size_t q = 0; q < K; ++q) slot[q] = cf(c_[q]);
            for (int o = 0; o < nOut_; ++o) {
                const PartIr* H = r.fn(r.ctx, i, o);
                if (!H || H->zero) continue;
                for (int p = 0; p < T.P; ++p) {
                    const int64_t j = ((rr - p) % T.P + T.P) % T.P;
                    mac(&T.acc[size_t(o) * K], &x.tail[t][size_t(j) * K], &H->tail[t][size_t(p) * K], t ? H->bins[size_t(p)] : T.K);
                }
            }
        }
    } else {
        const int last = T.slices - T.inSlices;
        for (int o = s - T.inSlices; o < nOut_; o += last) {
            const cf* a = &T.acc[size_t(o) * K];
            for (size_t q = 0; q < K; ++q) c_[q] = std::complex<double>(a[q]);
            T.fft.inverse(c_.data(), t_.data());
            std::copy(t_.begin() + int64_t(F), t_.begin() + int64_t(2 * F), T.out.begin() + int64_t((size_t(o) * 2 + size_t((w + 1) & 1)) * F));
        }
    }
}

void PartConv::process(const Route& r, float* const* out) {
    const int64_t k = blk_;
    // ---- head (every block)
    for (int i = 0; i < nIn_; ++i) {
        In& x = in_[size_t(i)];
        if (!x.got) {
            if (!active(i)) continue;
            std::fill(x.cur.begin(), x.cur.end(), 0.0);
        }
        for (size_t n = 0; n < B; ++n) { t_[n] = x.prev[n]; t_[B + n] = x.cur[n]; }
        fft_.forward(t_.data(), c_.data());
        cf* slot = &x.head[size_t(k % P1) * K1];
        for (size_t q = 0; q < K1; ++q) slot[q] = cf(c_[q]);
        for (int t = 0; t < 2; ++t) std::copy(x.cur.begin(), x.cur.end(), x.ring[t].begin() + (k % (3 * tail_[t].slices)) * B);
        std::copy(x.cur.begin(), x.cur.end(), x.prev.begin());
        for (int o = 0; o < nOut_; ++o) {
            const PartIr* H = r.fn(r.ctx, i, o);
            if (!H || H->zero) continue;
            for (int p = 0; p < P1; ++p)
                mac(&acc_[size_t(o) * K1], &x.head[size_t((k - p + P1) % P1) * K1], &H->head[size_t(p) * K1], K1);
        }
    }
    for (int t = 0; t < 2; ++t) late(t, r);
    // ---- outputs
    for (int o = 0; o < nOut_; ++o) {
        cf* a = &acc_[size_t(o) * K1];
        for (size_t q = 0; q < K1; ++q) c_[q] = std::complex<double>(a[q]);
        std::fill(a, a + K1, cf());
        fft_.inverse(c_.data(), t_.data());
        const double* y[2];
        for (int t = 0; t < 2; ++t) {
            const Tail& T = tail_[t];
            y[t] = &T.out[(size_t(o) * 2 + size_t(k / T.slices & 1)) * size_t(T.F) + size_t(k % T.slices) * B];
        }
        for (size_t n = 0; n < B; ++n) out[o][n] = float(t_[B + n] + y[0][n] + y[1][n]);
    }
    for (auto& x : in_) x.got = false;
    ++blk_;
}

// ------------------------------------------------------------------ bank
static std::vector<float> readF32(const std::string& path, size_t count) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("interior: cannot open " + path);
    std::vector<float> v(count);
    f.read(reinterpret_cast<char*>(v.data()), std::streamsize(count * sizeof(float)));
    if (size_t(f.gcount()) != count * sizeof(float)) throw std::runtime_error("interior: short file " + path);
    return v;
}

void InteriorBank::load(const std::string& dir, const std::string& crew, const std::vector<std::string>& want, bool cutEnd) {
    Json idx = Json::load(dir + "/index.json");
    if (int(idx["fs"].num()) != 48000) throw std::runtime_error("interior: fs must be 48000");
    const int taps = int(idx["taps"].num());
    if (taps <= L1 || (taps - L1) % F2) throw std::runtime_error("interior: taps must be 8192 + n * 4096");
    p2_ = (taps - L1) / F2;
    reps_.clear(); states_.clear(); srcMap_.clear(); irs_.clear();
    for (size_t i = 0; i < idx["reps"].size(); ++i) reps_.push_back(idx["reps"][i]["id"].str());
    for (auto& kv : idx["source_to_rep"].items()) {
        int r = repIndex(kv.second.str());
        if (r >= 0) srcMap_.push_back({kv.first, r});
    }
    bool found = false;
    for (size_t i = 0; i < idx["crew"].size(); ++i) found |= idx["crew"][i].str() == crew;
    if (!found) throw std::runtime_error("interior: crew not in index.json: " + crew);
    crew_ = crew;
    for (auto& kv : idx["states"].items()) {
        if (!want.empty() && std::find(want.begin(), want.end(), kv.first) == want.end()) continue;
        if (!idx["files"].has(crew + "/" + kv.first)) continue;
        states_.push_back(kv.first);
    }
    if (states_.empty()) throw std::runtime_error("interior: no state files for " + crew);
    const Ffts ffts;
    // From LOW on only the part below 1 kHz stays. Above 500 Hz the responses have decayed by 0.35 s; what
    // follows is level (-53 dB at 500 Hz to 1 kHz, -65 dB above 4 kHz) and comes from the same band gains.
    // Below 250 Hz they do ring on to the end.
    const int LATE_HIGH = 4, LOW = (2 + LATE_HIGH) * F2, LOW_BINS = 512;            // 0.51 s; up to 3 kHz
    int n = 2; while (n < taps) n *= 2;
    const RealFft whole(n);
    std::vector<double> low(size_t(n), 0.0);
    std::vector<std::complex<double>> spec(size_t(n) / 2 + 1);
    const double pi = 3.14159265358979;
    irs_.resize(states_.size() * reps_.size() * 2);
    for (size_t st = 0; st < states_.size(); ++st) {
        auto v = readF32(dir + "/" + idx["files"][crew + "/" + states_[st]].str(), reps_.size() * 2 * size_t(taps));
        // The responses come from spectra with zero-phase band gains: what would be heard before the sound
        // stands at the end, 1.3 s late, 40 dB down. After a gun that is louder than the idling engine.
        const int gone = taps - 5500, fade = 7200;
        for (size_t r = 0; cutEnd && r < 2 * reps_.size(); ++r) {
            float* h = &v[r * size_t(taps)];
            for (int i = std::max(gone - fade, 0); i < taps; ++i)
                h[i] *= i < gone ? float(0.5 + 0.5 * std::cos(pi * (i - gone + fade) / fade)) : 0.f;
            if (gone <= LOW) continue;
            std::copy(h, h + taps, low.begin());
            whole.forward(low.data(), spec.data());
            for (size_t k = 0; k < spec.size(); ++k) {
                const double x = std::min(std::max((double(k) * 48000.0 / n - 600.0) / 400.0, 0.0), 1.0);
                spec[k] *= 0.5 + 0.5 * std::cos(pi * x);
            }
            whole.inverse(spec.data(), low.data());
            for (int i = LOW - F2; i < gone; ++i) {
                const double g = i < LOW ? 0.5 + 0.5 * std::cos(pi * (i - LOW + F2) / F2) : 0.0;
                h[i] = float(low[size_t(i)] + g * (h[i] - low[size_t(i)]));
            }
        }
        for (size_t r = 0; r < reps_.size(); ++r)
            for (int e = 0; e < 2; ++e)
                pconv::partition(&v[(r * 2 + e) * size_t(taps)], taps, p2_, irs_[(st * reps_.size() + r) * 2 + e], ffts,
                                 cutEnd ? LATE_HIGH : p2_, LOW_BINS);
    }
    headset_ = PartIr();
    sos_.clear();
    if (idx.has("headset") && idx["headset"].has("file")) {
        auto h = readF32(dir + "/" + idx["headset"]["file"].str(), size_t(taps));
        pconv::partition(h.data(), taps, p2_, headset_, ffts, p2_, 0);
        const Json& s = idx["headset"]["hiss_sos"];
        for (size_t i = 0; i < s.size(); ++i) for (int j = 0; j < 6; ++j) sos_.push_back(s[i][j].num());
        hissDb_ = idx["headset"]["intercom_hiss_db"].num();
    }
}

int InteriorBank::repIndex(const std::string& id) const {
    for (size_t i = 0; i < reps_.size(); ++i) if (reps_[i] == id) return int(i);
    return -1;
}
int InteriorBank::repForSource(const std::string& s) const {
    for (auto& kv : srcMap_) if (kv.first == s) return kv.second;
    return repIndex(s);
}
int InteriorBank::stateIndex(const std::string& n) const {
    for (size_t i = 0; i < states_.size(); ++i) if (states_[i] == n) return int(i);
    return -1;
}

// ------------------------------------------------------------------ listener
const PartIr* InteriorListener::route(const void* ctx, int in, int out) {
    auto* L = static_cast<const InteriorListener*>(ctx);
    const int slot = out >> 1;
    if (!L->live_[slot]) return nullptr;
    const PartIr& h = L->banks_[size_t(L->slotCrew_[slot])]->ir(L->slotState_[slot], in, out & 1);
    return h.zero ? nullptr : &h;
}

static const PartIr* routeHeadset(const void* ctx, int in, int out) {
    return in == out ? static_cast<const PartIr*>(ctx) : nullptr;
}

void InteriorListener::init(const InteriorBank& bank, int initialState) {
    const InteriorBank* b = &bank;
    init(&b, 1, 0, initialState);
}

void InteriorListener::init(const InteriorBank* const* banks, int nBanks, int crew, int initialState) {
    if (!banks || nBanks < 1 || nBanks > MAX_CREW) throw std::runtime_error("interior: 1 to 8 banks");
    const InteriorBank& b0 = *banks[0];
    for (int c = 1; c < nBanks; ++c) {
        const InteriorBank& b = *banks[c];
        bool same = b.repCount() == b0.repCount() && b.stateCount() == b0.stateCount() &&
                    b.latePartitions() == b0.latePartitions();
        for (int i = 0; same && i < b0.repCount(); ++i) same = b.repId(i) == b0.repId(i);
        for (int i = 0; same && i < b0.stateCount(); ++i) same = b.stateName(i) == b0.stateName(i);
        if (!same) throw std::runtime_error("interior: crew banks differ in points, states or taps");
    }
    banks_.fill(nullptr);
    for (int c = 0; c < nBanks; ++c) banks_[size_t(c)] = banks[c];
    nCrew_ = nBanks;
    conv_.init(b0.repCount(), 4, b0.latePartitions());
    hs_.init(2, 2, b0.latePartitions());
    for (auto& v : o_) v.assign(pconv::B, 0.f);
    for (auto& v : hsIn_) v.assign(pconv::B, 0.f);
    for (auto& v : hsOut_) v.assign(pconv::B, 0.f);
    cur_ = 0;
    slotState_[0] = slotState_[1] = std::max(0, std::min(initialState, b0.stateCount() - 1));
    slotCrew_[0] = slotCrew_[1] = std::max(0, std::min(crew, nBanks - 1));
    turnCrew_ = -1;
    reset();
}

bool InteriorListener::setTurning(const TurnedTurretData& d) {
    turnCrew_ = -1;
    for (int c = 0; c < nCrew_; ++c) if (banks_[size_t(c)]->crew() == d.crew) turnCrew_ = c;
    if (turnCrew_ < 0) return false;
    std::vector<int> of(size_t(bank().repCount()), -1);
    for (size_t t = 0; t < d.tracks.size(); ++t)
        for (const std::string& s : d.tracks[t].sources) { const int r = bank().repForSource(s); if (r >= 0) of[size_t(r)] = int(t); }
    turn_.init(d, std::move(of));
    turnState_ = -1;
    return true;
}

void InteriorListener::reset() {
    conv_.reset(); hs_.reset();
    slotState_[1] = slotState_[0] = slotState_[cur_];
    slotCrew_[1] = slotCrew_[0] = slotCrew_[cur_];
    cur_ = 0; live_[0] = true; live_[1] = false;
    pendingState_ = pendingCrew_ = -1; fadeStart_ = -1;
    for (auto& a : z_) a[0] = a[1] = 0;
    skipped_ = skippedRun_ = 0;
    if (turnCrew_ >= 0) turn_.reset();
}

void InteriorListener::request(int c, int s, double fadeSeconds) {
    const int other = 1 - cur_;
    if (live_[other]) {                            // a fade runs: queue the newest target
        pendingCrew_ = c; pendingState_ = s; fadeReq_ = fadeSeconds;
        return;
    }
    if (s == slotState_[cur_] && c == slotCrew_[cur_]) return;
    slotState_[other] = s; slotCrew_[other] = c;
    live_[other] = true;
    liveFrom_ = conv_.block();
    const int64_t q = (liveFrom_ + pconv::SL - 1) / pconv::SL + 1;
    fadeStart_ = q * pconv::F2;
    fadeLen_ = std::max<int64_t>(1, std::llround(fadeSeconds * 48000.0));
}

void InteriorListener::setState(int s, double fadeSeconds) {
    if (!nCrew_ || s < 0 || s >= bank().stateCount()) return;
    const int other = 1 - cur_;
    const int c = live_[other] ? (pendingCrew_ >= 0 ? pendingCrew_ : slotCrew_[other]) : slotCrew_[cur_];
    request(c, s, fadeSeconds);
}

void InteriorListener::setCrew(int c, double fadeSeconds) {
    if (c < 0 || c >= nCrew_) return;
    const int other = 1 - cur_;
    const int s = live_[other] ? (pendingState_ >= 0 ? pendingState_ : slotState_[other]) : slotState_[cur_];
    request(c, s, fadeSeconds);
}

void InteriorListener::addInput(int rep, const float* x, float gain) {
    const float lim = silentPa_ / std::max(std::fabs(gain), 1e-30f);
    bool loud = false;
    for (int n = 0; n < pconv::B && !loud; ++n) loud = std::fabs(x[n]) > lim;
    if (!loud) { ++skippedRun_; return; }
    conv_.setInput(rep, x, gain);
    if (turnCrew_ >= 0) turn_.add(rep, x, gain);
}

void InteriorListener::setHeadset(bool on, uint64_t seed, bool hiss) {
    headset_ = on && nCrew_ && bank().hasHeadset();
    rng_.reseed(seed);
    for (auto& a : z_) a[0] = a[1] = 0;
    hissGain_ = 0;
    if (!headset_ || !hiss || bank().hissSos().empty()) return;
    const std::vector<double>& sos = bank().hissSos();
    // gain: rms of the filtered unit white noise = sqrt(sum h^2) of the cascade
    double z[8][2] = {};
    double e = 0;
    const int ns = int(sos.size() / 6);
    for (int n = 0; n < 96000; ++n) {
        double x = n == 0 ? 1.0 : 0.0;
        for (int i = 0; i < ns && i < 8; ++i) {
            const double* c = &sos[size_t(i) * 6];
            double y = c[0] * x + z[i][0];
            z[i][0] = c[1] * x - c[4] * y + z[i][1];
            z[i][1] = c[2] * x - c[5] * y;
            x = y;
        }
        e += x * x;
    }
    hissGain_ = 2e-5 * std::pow(10.0, bank().hissDb() / 20.0) / std::sqrt(e + 1e-300);
}

void InteriorListener::render(float* left, float* right) {
    skipped_ = skippedRun_; skippedRun_ = 0;
    const int64_t t0 = conv_.block() * pconv::B;
    float* outs[4] = {o_[0].data(), o_[1].data(), o_[2].data(), o_[3].data()};
    conv_.process(PartConv::Route{&InteriorListener::route, this}, outs);
    const int a = cur_, b = 1 - cur_;
    for (int n = 0; n < pconv::B; ++n) {
        double wb = 0.0;
        if (live_[b]) wb = std::min(1.0, std::max(0.0, double(t0 + n - fadeStart_) / double(fadeLen_)));
        const double wa = 1.0 - wb;
        left[n] = float(wa * o_[a * 2][n] + wb * o_[b * 2][n]);
        right[n] = float(wa * o_[a * 2 + 1][n] + wb * o_[b * 2 + 1][n]);
    }
    if (live_[b] && t0 + pconv::B >= fadeStart_ + fadeLen_) {
        live_[a] = false; cur_ = b;
        fadeStart_ = -1;
        if (pendingState_ >= 0) {
            const int pc = pendingCrew_, ps = pendingState_;
            pendingCrew_ = pendingState_ = -1;
            request(pc, ps, fadeReq_);
        }
    }
    if (turnCrew_ >= 0 && turnCrew_ == slotCrew_[cur_]) {
        if (turnState_ != slotState_[cur_]) { turnState_ = slotState_[cur_]; turn_.setState(bank().stateName(turnState_)); }
        turn_.render(left, right);
    }
    if (headset_) {
        hs_.setInput(0, left); hs_.setInput(1, right);
        float* ho[2] = {hsOut_[0].data(), hsOut_[1].data()};
        hs_.process(PartConv::Route{&routeHeadset, &bank().headset()}, ho);
        const auto& sos = bank().hissSos();
        const int ns = int(sos.size() / 6);
        for (int n = 0; n < pconv::B; ++n) {
            double h = 0;
            if (hissGain_ > 0) {
                double x = rng_.normal();
                for (int i = 0; i < ns && i < 8; ++i) {
                    const double* c = &sos[size_t(i) * 6];
                    double y = c[0] * x + z_[i][0];
                    z_[i][0] = c[1] * x - c[4] * y + z_[i][1];
                    z_[i][1] = c[2] * x - c[5] * y;
                    x = y;
                }
                h = x * hissGain_;
            }
            left[n] = float(hsOut_[0][n] + h);
            right[n] = float(hsOut_[1][n] + h);
        }
    }
}

// ------------------------------------------------------------------ worker thread
void InteriorAsync::init(const InteriorBank* const* banks, int nBanks, int crew, int state, bool threaded) {
    stop();
    L_.init(banks, nBanks, crew, state);
    nRep_ = banks[0]->repCount();
    for (auto& j : jobs_) { j.x.assign(size_t(nRep_) * pconv::B, 0.f); j.got.assign(size_t(nRep_), 0); j.nCmd = 0; }
    for (auto& o : out_) o.assign(pconv::B, 0.f);
    stage_ = 0; overruns_ = 0;
    state_ = L_.state(); crew_ = L_.crew(); fading_ = false;
    job_.store(0);
    threaded_ = threaded;
    if (threaded_) { quit_ = false; th_ = std::thread([this] { worker(); }); }
}

void InteriorAsync::stop() {
    if (th_.joinable()) {
        { std::lock_guard<std::mutex> lk(m_); quit_ = true; }
        cv_.notify_one();
        th_.join();
    }
    threaded_ = false;
    job_.store(0);
}

void InteriorAsync::reset() {
    if (threaded_) return;
    L_.reset();
    for (auto& j : jobs_) { std::fill(j.got.begin(), j.got.end(), 0); j.nCmd = 0; }
}

void InteriorAsync::cmd(const Cmd& c) {
    Job& j = jobs_[stage_];
    if (j.nCmd < int(j.cmds.size())) j.cmds[size_t(j.nCmd++)] = c;
    else j.cmds.back() = c;                        // full: the newest command wins
}

void InteriorAsync::addInput(int rep, const float* x, float gain) {
    if (rep < 0 || rep >= nRep_) return;
    Job& j = jobs_[stage_];
    float* d = &j.x[size_t(rep) * pconv::B];
    if (!j.got[size_t(rep)]) { for (int n = 0; n < pconv::B; ++n) d[n] = x[n] * gain; j.got[size_t(rep)] = 1; }
    else for (int n = 0; n < pconv::B; ++n) d[n] += x[n] * gain;
}

void InteriorAsync::run(Job& j) {
    for (int c = 0; c < j.nCmd; ++c) {
        const Cmd& k = j.cmds[size_t(c)];
        if (k.kind == 1) L_.setState(k.i, k.f);
        else if (k.kind == 2) L_.setCrew(k.i, k.f);
        else if (k.kind == 3) L_.setHeadset((k.i & 1) != 0, k.u, (k.i & 2) != 0);
    }
    j.nCmd = 0;
    L_.setTurret(j.turret);
    for (int r = 0; r < nRep_; ++r)
        if (j.got[size_t(r)]) { L_.addInput(r, &j.x[size_t(r) * pconv::B]); j.got[size_t(r)] = 0; }
    L_.render(out_[0].data(), out_[1].data());
    state_.store(L_.state(), std::memory_order_relaxed);
    crew_.store(L_.crew(), std::memory_order_relaxed);
    fading_.store(L_.fading(), std::memory_order_relaxed);
}

void InteriorAsync::render(float* left, float* right) {
    if (!threaded_) {
        run(jobs_[stage_]);
        std::copy(out_[0].begin(), out_[0].end(), left);
        std::copy(out_[1].begin(), out_[1].end(), right);
        return;
    }
    const int st = job_.load(std::memory_order_acquire);
    if (st == 1) {                                 // worker still busy with the last block
        ++overruns_;
        std::fill(left, left + pconv::B, 0.f); std::fill(right, right + pconv::B, 0.f);
        Job& j = jobs_[stage_];                    // drop this block's inputs, keep the commands
        std::fill(j.got.begin(), j.got.end(), 0);
        return;
    }
    if (st == 2) {
        std::copy(out_[0].begin(), out_[0].end(), left);
        std::copy(out_[1].begin(), out_[1].end(), right);
    } else {                                       // first block: nothing computed yet
        std::fill(left, left + pconv::B, 0.f); std::fill(right, right + pconv::B, 0.f);
    }
    work_ = stage_;                                // the worker takes the filled job
    stage_ = 1 - stage_;
    Job& next = jobs_[stage_];
    std::fill(next.got.begin(), next.got.end(), 0);
    next.nCmd = 0;
    next.turret = jobs_[work_].turret;
    // try_lock: no lost wake-up when it succeeds; if it fails the worker holds the lock and
    // the 2 ms wait limit covers the rare race. The audio thread never waits.
    if (m_.try_lock()) { job_.store(1, std::memory_order_release); m_.unlock(); }
    else job_.store(1, std::memory_order_release);
    cv_.notify_one();
}

void InteriorAsync::worker() {
    for (;;) {
        {
            std::unique_lock<std::mutex> lk(m_);
            while (!quit_ && job_.load(std::memory_order_acquire) != 1)
                cv_.wait_for(lk, std::chrono::milliseconds(2));
            if (quit_) return;
        }
        run(jobs_[work_]);
        job_.store(2, std::memory_order_release);
    }
}

}  // namespace tanksnd
