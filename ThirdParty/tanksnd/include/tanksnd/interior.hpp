// Interior sound at one crew position (tank_interior_sound INTERFACE 4.2).
//
// Every source (or representative point) is convolved with its baked impulse response
// (tools/bake_interior.py: isound.render._H, 65536 taps) for the left and right ear and
// the sums are the ear signals, exactly as isound.render.render_positions does it.
//
// Convolution: partitioned overlap-save in three stages, no added latency.
//   head     taps [0, 2048)        blocks of 256, FFT 512, 8 partitions, every block
//   middle   taps [2048, 8192)     frames of 1024, FFT 2048, 6 partitions \ the work of one frame is spread
//   late     taps [8192, 65536)    frames of 4096, FFT 8192, 14 partitions / over the blocks of the next frame
// From 0.5 s on only what is below 1 kHz is computed (InteriorBank::load says why).
// Spectra are float; FFTs double. init() and load() allocate; reset() and the per-block
// calls do not.
//
// Hatch states: two slots. setState() puts the new state in the free slot and fades it in
// over fadeSeconds (INTERFACE: 0.3 s). The fade starts at the first 4096-sample frame whose
// late work was done with the new state, 16 to 32 blocks (85 to 171 ms) after the call.
//
// Crew positions (2026-12-18, 本拠レビュー v3 "計算する乗員をプレイヤー 1 人だけに"): a listener can
// hold the banks of several crew positions (same points, states and taps). Only the current
// crew is computed; the others are stopped and cost nothing. setCrew() is a fade like
// setState(): the input history (the spectra of every source) is the same for every crew, so
// the new crew is complete at once, no ramp-up. A source block whose peak is at or below
// silentPa (1e-9 Pa, as isound.render.SILENT_PA) is skipped; after its tail (300 blocks) the
// point costs nothing (PartConv::active).
//
// InteriorAsync runs a listener on a worker thread with one block (5.3 ms) of latency, so the
// convolution does not load the audio thread. The audio thread never blocks or allocates: if
// the worker has not finished the last block, render() outputs silence for this block, drops
// this block's inputs and counts an overrun (commands are kept).
#pragma once
#include <array>
#include <atomic>
#include <complex>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <cstdint>
#include <string>
#include <vector>

#include "tanksnd/fft.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/rng.hpp"
#include "tanksnd/turned_turret.hpp"

namespace tanksnd {

namespace pconv {
constexpr int B = 256, N1 = 512, K1 = 257, P1 = 8;
constexpr int FM = 1024, PM = 6;                  // middle: starts at 2 FM = P1 B
constexpr int F2 = 4096, SL = F2 / B, L1 = 2 * F2;       // late: starts at 2 F2 = 2 FM + PM FM
}

struct PartIr {                                   // one impulse response, partitioned
    std::vector<std::complex<float>> head;        // P1 x 257
    std::vector<std::complex<float>> tail[2];     // middle PM x 1025, late P2 x 4097
    std::vector<int> bins;                        // of the late partitions: how many are not zero
    bool zero = true;
};

namespace pconv {
struct Ffts { RealFft head, tail[2]; Ffts(); };
// lateHigh: late partitions that keep all frequencies; the ones after them only lowBins (h holds nothing above)
void partition(const float* h, int taps, int p2, PartIr& out, const Ffts& f, int lateHigh, int lowBins);
}

// Generic engine: nIn inputs, nOut outputs, out[o] = sum_i conv(x_i, ir(i, o)).
class PartConv {
public:
    struct Route { const PartIr* (*fn)(const void* ctx, int in, int out); const void* ctx; };
    void init(int nIn, int nOut, int p2);
    void reset();
    void setInput(int i, const float* x, float gain = 1.f);  // add to input i for this block
    void process(const Route& r, float* const* out);          // out[o]: 256 samples (overwritten)
    int64_t block() const { return blk_; }
    bool active(int i) const { return in_[i].lastBlk >= 0 && blk_ - in_[i].lastBlk <= idleBlocks_; }
private:
    struct Tail {                                 // a stage whose frames of F take the blocks of the next frame to compute
        int F = 0, K = 0, slices = 0, P = 0, inSlices = 0;      // bins, blocks per frame, partitions, blocks for the inputs
        std::vector<std::complex<float>> acc;     // nOut x K
        std::vector<double> out;                  // nOut x 2 x F (double buffer)
        RealFft fft;
    };
    struct In {
        std::vector<std::complex<float>> head, tail[2];         // spectra of the last blocks / frames
        std::vector<double> ring[2];              // 3 frames
        std::vector<double> cur, prev;            // this block / last block (256)
        int64_t lastBlk = -1;                     // last block with input
        bool got = false;
    };
    int nIn_ = 0, nOut_ = 0, p2_ = 0, idleBlocks_ = 0;
    void late(int t, const Route& r);
    int64_t blk_ = 0;
    std::vector<In> in_;
    std::vector<std::complex<float>> acc_;               // nOut x K1
    Tail tail_[2];
    RealFft fft_;
    std::vector<double> t_;
    std::vector<std::complex<double>> c_;
};

class InteriorBank {
public:
    // dir: the folder of index.json (data/interior). crew: one name of index.json "crew".
    // states: names to load (empty = all in the files for that crew).
    // cutEnd: without the last 0.2 s of the responses, where their acausal part stands, and without what is
    // above 1 kHz after 0.5 s (interior.cpp).
    void load(const std::string& dir, const std::string& crew, const std::vector<std::string>& states = {}, bool cutEnd = true);
    const std::string& crew() const { return crew_; }
    int repCount() const { return int(reps_.size()); }
    int repIndex(const std::string& id) const;            // -1 if unknown
    int repForSource(const std::string& source) const;    // -1 if unknown
    const std::string& repId(int i) const { return reps_[i]; }
    int stateCount() const { return int(states_.size()); }
    int stateIndex(const std::string& name) const;        // -1 if not loaded
    const std::string& stateName(int i) const { return states_[i]; }
    const PartIr& ir(int state, int rep, int ear) const { return irs_[(size_t(state) * reps_.size() + rep) * 2 + ear]; }
    int latePartitions() const { return p2_; }
    bool hasHeadset() const { return !headset_.zero; }
    const PartIr& headset() const { return headset_; }
    const std::vector<double>& hissSos() const { return sos_; }     // n x 6 (b0 b1 b2 a0 a1 a2)
    double hissDb() const { return hissDb_; }
private:
    std::string crew_;
    std::vector<std::string> reps_, states_;
    std::vector<std::pair<std::string, int>> srcMap_;
    std::vector<PartIr> irs_;
    PartIr headset_;
    std::vector<double> sos_;
    double hissDb_ = 0;
    int p2_ = 0;
};

class InteriorListener {
public:
    static constexpr int MAX_CREW = 8;
    void init(const InteriorBank& bank, int initialState = 0);
    // banks: one per crew position, all with the same reps, states and taps (throws otherwise).
    // The banks must stay alive while the listener is used.
    void init(const InteriorBank* const* banks, int nBanks, int crew = 0, int initialState = 0);
    void reset();
    void setState(int state, double fadeSeconds = 0.3);
    void setCrew(int crew, double fadeSeconds = 0.3);   // fade to another crew position
    int state() const { return slotState_[cur_]; }
    int crew() const { return slotCrew_[cur_]; }
    int crewCount() const { return nCrew_; }
    void setHeadset(bool on, uint64_t seed = 1, bool hiss = true);   // isound.render.headset
    void setSilentPa(float pa) { silentPa_ = pa; }
    // per block: addInput() for every source (any order, a rep may get several), then render()
    void addInput(int rep, const float* x, float gain = 1.f);
    void render(float* left, float* right);
    // The turret turns (turned_turret.hpp). d stays the caller's; false if none of the crew is the one of d. Allocates.
    bool setTurning(const TurnedTurretData& d);
    void setTurret(double azimuth) { if (turnCrew_ >= 0) turn_.setAngle(azimuth); }
    bool fading() const { return fadeStart_ >= 0 || pendingState_ >= 0; }
    int skippedInputs() const { return skipped_; }     // silent blocks skipped in the last block
private:
    static const PartIr* route(const void* ctx, int in, int out);
    void request(int crew, int state, double fadeSeconds);
    const InteriorBank& bank() const { return *banks_[size_t(slotCrew_[cur_])]; }
    std::array<const InteriorBank*, MAX_CREW> banks_{};
    int nCrew_ = 0;
    PartConv conv_, hs_;
    int slotState_[2] = {0, 0}, slotCrew_[2] = {0, 0};
    bool live_[2] = {true, false};
    int cur_ = 0;
    int pendingState_ = -1, pendingCrew_ = -1;    // queued target while a fade runs
    int64_t fadeStart_ = -1, fadeLen_ = 0;        // samples
    int64_t liveFrom_ = 0;                        // block the new slot went live
    double fadeReq_ = 0.3;
    std::vector<float> o_[4], hsIn_[2], hsOut_[2];
    bool headset_ = false;
    Rng rng_;
    double hissGain_ = 0;
    double z_[8][2] = {};
    float silentPa_ = 1e-9f;
    TurnedTurret turn_;
    int turnCrew_ = -1, turnState_ = -1;
    int skipped_ = 0, skippedRun_ = 0;
};

// A listener on its own worker thread (or in the caller's thread with threaded = false, then
// identical to InteriorListener with no latency). All calls from one (audio) thread.
class InteriorAsync {
public:
    ~InteriorAsync() { stop(); }
    void init(const InteriorBank* const* banks, int nBanks, int crew, int state, bool threaded);
    void reset();                                  // not while threaded: call stop() first
    void setState(int state, double fadeSeconds = 0.3) { cmd({1, state, fadeSeconds, 0}); }
    void setCrew(int crew, double fadeSeconds = 0.3) { cmd({2, crew, fadeSeconds, 0}); }
    void setHeadset(bool on, uint64_t seed = 1, bool hiss = true) { cmd({3, (on ? 1 : 0) | (hiss ? 2 : 0), 0, seed}); }
    bool setTurning(const TurnedTurretData& d) { return L_.setTurning(d); }     // before the first render
    void setTurret(double azimuth) { jobs_[stage_].turret = azimuth; }
    void addInput(int rep, const float* x, float gain = 1.f);
    void render(float* left, float* right);
    int latencyBlocks() const { return threaded_ ? 1 : 0; }
    long overruns() const { return overruns_; }
    bool busy() const { return job_.load(std::memory_order_acquire) == 1; }   // the worker has not finished the last block
    // state as of the last block the worker finished (or now when not threaded)
    int state() const { return state_.load(std::memory_order_relaxed); }
    int crew() const { return crew_.load(std::memory_order_relaxed); }
    bool fading() const { return fading_.load(std::memory_order_relaxed); }
    int repCount() const { return nRep_; }
    void stop();
    const InteriorListener& listener() const { return L_; }
private:
    struct Cmd { int kind, i; double f; uint64_t u; };
    struct Job {
        std::vector<float> x;                      // nRep x 256
        std::vector<unsigned char> got;            // nRep
        std::array<Cmd, 32> cmds; int nCmd = 0;
        double turret = 0;                         // azimuth
    };
    void cmd(const Cmd& c);
    void run(Job& j);                              // apply commands, feed inputs, render into out_
    void worker();
    InteriorListener L_;
    int nRep_ = 0;
    bool threaded_ = false;
    Job jobs_[2];
    int stage_ = 0;                                // the job the audio thread is filling
    int work_ = 0;                                 // the job the worker runs (set before job_ = 1)
    std::vector<float> out_[2];
    std::atomic<int> job_{0};                      // 0 idle, 1 submitted, 2 done
    std::atomic<bool> quit_{false};
    std::atomic<int> state_{0}, crew_{0};
    std::atomic<bool> fading_{false};
    long overruns_ = 0;
    std::mutex m_;
    std::condition_variable cv_;
    std::thread th_;
};

}  // namespace tanksnd
