#include "tanksnd/interior.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace tanksnd {

using cf = std::complex<float>;
using namespace pconv;

namespace pconv {
void partition(const float* h, int taps, int p2, PartIr& out, const RealFft& f1, const RealFft& f2) {
    out.p1.assign(size_t(P1) * K1, cf());
    out.p2.assign(size_t(p2) * K2, cf());
    out.zero = true;
    for (int i = 0; i < taps; ++i) if (h[i] != 0.f) { out.zero = false; break; }
    if (out.zero) return;
    std::vector<double> t(N2);
    std::vector<std::complex<double>> X(K2);
    for (int p = 0; p < P1; ++p) {
        std::fill(t.begin(), t.begin() + N1, 0.0);
        for (int j = 0; j < B; ++j) { int k = p * B + j; t[j] = k < taps ? h[k] : 0.f; }
        f1.forward(t.data(), X.data());
        for (int k = 0; k < K1; ++k) out.p1[size_t(p) * K1 + k] = cf(X[k]);
    }
    for (int p = 0; p < p2; ++p) {
        std::fill(t.begin(), t.end(), 0.0);
        for (int j = 0; j < F2; ++j) { int k = L1 + p * F2 + j; t[j] = k < taps ? h[k] : 0.f; }
        f2.forward(t.data(), X.data());
        for (int k = 0; k < K2; ++k) out.p2[size_t(p) * K2 + k] = cf(X[k]);
    }
}
}  // namespace pconv

// ------------------------------------------------------------------ PartConv
void PartConv::init(int nIn, int nOut, int p2) {
    nIn_ = nIn; nOut_ = nOut; p2_ = p2;
    idleBlocks_ = SL * (p2 + 3) + P1 + 2;
    f1_.init(N1); f2_.init(N2);
    t1_.assign(N2, 0.0); t2_.assign(N2, 0.0);
    c1_.assign(K2, {}); c2_.assign(K2, {});
    in_.assign(size_t(nIn), In());
    for (auto& x : in_) {
        x.fdl1.assign(size_t(P1) * K1, cf());
        x.fdl2.assign(size_t(std::max(p2, 1)) * K2, cf());
        x.ring.assign(3 * F2, 0.0);
        x.cur.assign(B, 0.0); x.prev.assign(B, 0.0);
    }
    acc1_.assign(size_t(nOut) * K1, cf());
    acc2_.assign(size_t(nOut) * K2, cf());
    out2_.assign(size_t(nOut) * 2 * F2, 0.0);
    reset();
}

void PartConv::reset() {
    blk_ = 0;
    for (auto& x : in_) {
        std::fill(x.fdl1.begin(), x.fdl1.end(), cf());
        std::fill(x.fdl2.begin(), x.fdl2.end(), cf());
        std::fill(x.ring.begin(), x.ring.end(), 0.0);
        std::fill(x.cur.begin(), x.cur.end(), 0.0);
        std::fill(x.prev.begin(), x.prev.end(), 0.0);
        x.lastBlk = -1; x.got = false;
    }
    std::fill(acc1_.begin(), acc1_.end(), cf());
    std::fill(acc2_.begin(), acc2_.end(), cf());
    std::fill(out2_.begin(), out2_.end(), 0.0);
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
    for (int k = 0; k < n; ++k) {
        const float xr = x[2 * k], xi = x[2 * k + 1], yr = y[2 * k], yi = y[2 * k + 1];
        o[2 * k] += xr * yr - xi * yi;
        o[2 * k + 1] += xr * yi + xi * yr;
    }
}

void PartConv::process(const Route& r, float* const* out) {
    const int64_t k = blk_;
    const int s = int(k % SL);
    const int64_t w = k / SL;                    // frame being filled; window for output frame w + 1
    // ---- stage 1 (every block)
    for (int i = 0; i < nIn_; ++i) {
        In& x = in_[i];
        if (!x.got) {
            if (!active(i)) continue;
            std::fill(x.cur.begin(), x.cur.end(), 0.0);
        }
        for (int n = 0; n < B; ++n) { t1_[n] = x.prev[n]; t1_[B + n] = x.cur[n]; }
        f1_.forward(t1_.data(), c1_.data());
        cf* slot = &x.fdl1[size_t(k % P1) * K1];
        for (int q = 0; q < K1; ++q) slot[q] = cf(c1_[q]);
        std::copy(x.cur.begin(), x.cur.end(), x.ring.begin() + (w % 3) * F2 + s * B);
        std::copy(x.cur.begin(), x.cur.end(), x.prev.begin());
        for (int o = 0; o < nOut_; ++o) {
            const PartIr* H = r.fn(r.ctx, i, o);
            if (!H || H->zero) continue;
            cf* acc = &acc1_[size_t(o) * K1];
            for (int p = 0; p < P1; ++p)
                mac(acc, &x.fdl1[size_t((k - p + P1 * 64) % P1) * K1], &H->p1[size_t(p) * K1], K1);
        }
    }
    // ---- stage 2 (one slice of the window per block)
    if (p2_ > 0) {
        if (s == 0) std::fill(acc2_.begin(), acc2_.end(), cf());
        if (s < 14) {
            const int64_t rr = w - 1;            // newest complete frame
            for (int i = s; i < nIn_; i += 14) {
                In& x = in_[i];
                if (!active(i)) continue;
                const int64_t ra = (rr - 1 + 3 * 1024) % 3, rb = (rr + 3 * 1024) % 3;
                for (int n = 0; n < F2; ++n) { t2_[n] = x.ring[ra * F2 + n]; t2_[F2 + n] = x.ring[rb * F2 + n]; }
                f2_.forward(t2_.data(), c2_.data());
                cf* slot = &x.fdl2[size_t((rr % p2_ + p2_) % p2_) * K2];
                for (int q = 0; q < K2; ++q) slot[q] = cf(c2_[q]);
                for (int o = 0; o < nOut_; ++o) {
                    const PartIr* H = r.fn(r.ctx, i, o);
                    if (!H || H->zero) continue;
                    cf* acc = &acc2_[size_t(o) * K2];
                    for (int p = 0; p < p2_; ++p) {
                        const int64_t j = ((rr - p) % p2_ + p2_) % p2_;
                        mac(acc, &x.fdl2[size_t(j) * K2], &H->p2[size_t(p) * K2], K2);
                    }
                }
            }
        } else {
            const int nb = int((w + 1) & 1);
            for (int o = s - 14; o < nOut_; o += 2) {
                const cf* a = &acc2_[size_t(o) * K2];
                for (int q = 0; q < K2; ++q) c2_[q] = std::complex<double>(a[q]);
                f2_.inverse(c2_.data(), t2_.data());
                std::copy(t2_.begin() + F2, t2_.begin() + N2, out2_.begin() + (size_t(o) * 2 + nb) * F2);
            }
        }
    }
    // ---- outputs
    const int cb = int(w & 1);
    for (int o = 0; o < nOut_; ++o) {
        cf* a = &acc1_[size_t(o) * K1];
        for (int q = 0; q < K1; ++q) c1_[q] = std::complex<double>(a[q]);
        std::fill(a, a + K1, cf());
        f1_.inverse(c1_.data(), t1_.data());
        const double* y2 = &out2_[(size_t(o) * 2 + cb) * F2 + size_t(s) * B];
        for (int n = 0; n < B; ++n) out[o][n] = float(t1_[B + n] + (p2_ > 0 ? y2[n] : 0.0));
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
    RealFft f1(N1), f2(N2);
    irs_.resize(states_.size() * reps_.size() * 2);
    for (size_t st = 0; st < states_.size(); ++st) {
        auto v = readF32(dir + "/" + idx["files"][crew + "/" + states_[st]].str(), reps_.size() * 2 * size_t(taps));
        // The responses come from spectra with zero-phase band gains: what would be heard before the sound
        // stands at the end, 1.3 s late, 40 dB down. After a gun that is louder than the idling engine.
        const int gone = taps - 5500, fade = 7200;
        for (size_t r = 0; cutEnd && r < 2 * reps_.size(); ++r)
            for (int i = std::max(gone - fade, 0); i < taps; ++i)
                v[r * size_t(taps) + size_t(i)] *= i < gone ? float(0.5 + 0.5 * std::cos(3.14159265358979 * (i - gone + fade) / fade)) : 0.f;
        for (size_t r = 0; r < reps_.size(); ++r)
            for (int e = 0; e < 2; ++e)
                pconv::partition(&v[(r * 2 + e) * size_t(taps)], taps, p2_, irs_[(st * reps_.size() + r) * 2 + e], f1, f2);
    }
    headset_ = PartIr();
    sos_.clear();
    if (idx.has("headset") && idx["headset"].has("file")) {
        auto h = readF32(dir + "/" + idx["headset"]["file"].str(), size_t(taps));
        pconv::partition(h.data(), taps, p2_, headset_, f1, f2);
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
                    b.stage2Partitions() == b0.stage2Partitions();
        for (int i = 0; same && i < b0.repCount(); ++i) same = b.repId(i) == b0.repId(i);
        for (int i = 0; same && i < b0.stateCount(); ++i) same = b.stateName(i) == b0.stateName(i);
        if (!same) throw std::runtime_error("interior: crew banks differ in points, states or taps");
    }
    banks_.fill(nullptr);
    for (int c = 0; c < nBanks; ++c) banks_[size_t(c)] = banks[c];
    nCrew_ = nBanks;
    conv_.init(b0.repCount(), 4, b0.stage2Partitions());
    hs_.init(2, 2, b0.stage2Partitions());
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
