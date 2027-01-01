// Auxiliary unit sounds (port of tank_aux_sound/auxsound):
//
//   CoolingFans       = fan.py render       (4 fans, 2 slip clutches, fan gearbox) -> 7 sources
//   TraverseMechanics = turret._mech        (worm shaft + turret, hydraulics, 9 states)
//   TraverseSound     = turret.render       (pump, relief, motor, spur, worm, ring, bearing,
//                                            handwheel chain, detent, lock pin) -> 4 sources
//   GeneratorSound    = generator.render    (slots, commutator, cooling fan, cut-out relay) -> 1 source
//   SmokeFanSound     = smoke_fan.render    (turret smoke extractor: 24 V fan, 2026-12-18) -> 2 sources
//   AuxSound          = all of them behind one call, 15 sources [Pa*m at 1 m, mono]
//
// Parameters come from data/auxiliary.json (tools/bake_aux.py: the yaml, the band
// filters, the packed traverse parameters and the modal banks of the Python
// model). 48 kHz, one call per 256-sample block, no allocation in process().
//
// What is exact and what is statistical (see 作業メモ, section 補機):
//   - TraverseMechanics, the fan slip clutches, the generator relay and all
//     phase accumulators / crossing times are a literal port (double, same order
//     of operations) and match the Python traces.
//   - Noise (third-octave bank, jitter, roughness, grit) uses this library's RNG,
//     so those parts match in level and spectrum, not sample by sample.
//   - Whole-signal operations of the Python version were made causal:
//       lowpass_noise(): y / y.std()   -> divided by the analytic gain of the two one-poles
//       generator fan:   bb / rms(bb)  -> divided by sqrt(sum h^2) of the band-pass
//       fan tone path factors db_at()  -> evaluated at block ends, linear in between
#pragma once
#include <atomic>
#include <string>
#include <utility>
#include <vector>

#include "tanksnd/dsp.hpp"
#include "tanksnd/fan_clutch.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/pulse.hpp"
#include "tanksnd/rng.hpp"

namespace tanksnd {
namespace auxil {
// tone jitter of the cooling fans is computed every JIT_DEC samples
constexpr int JIT_DEC = 16;

struct AuxParams {
    Json root;
    double rhoC = 411.6, cAir = 343.0;
    void load(const Json& j);
    // value of params.<sect>.<key> (the yaml "value" field when there is one)
    double p(const char* sect, const char* key) const;
    std::vector<double> pa(const char* sect, const char* key) const;
    const Json& bank(const char* key) const { return root["banks"][key]; }
};

// One block of inputs. Every pointer is BLOCK samples; nullptr = the default.
struct AuxInput {
    const double* engineRadPerSec = nullptr;   // required (engine crank speed)
    const double* fanClutch[2] = {nullptr, nullptr};  // command per side, 0 out / 1 in, default in
    const double* pedal = nullptr;             // gunner's pedal -1..1 (already smoothed), default 0
    const double* manual = nullptr;            // 1 = manual traverse (hydraulic motor declutched), default 0
    const double* handAngle = nullptr;         // handwheel angle [rad] (the hand), default 0
    enum PinKind { Release = 0, Snap = 1 };
    struct PinEvent { int sample; PinKind kind; };
    int nPin = 0;
    PinEvent pin[4];                           // lock pin events in this block
    // 2026-12-18 (review v3): turret smoke extractor
    const double* smokeFan = nullptr;          // its switch 0/1 per sample, default 0 (off)
    double turretAzimuth = 0.0;                // turret azimuth [rad, + = left], for the smoke fan positions
};

// White noise -> 29 third-octave band-passes -> several weighted sums
// (dsp.BandNoiseBank; several gain sets share one noise: the same fan noise
// leaves through the outlet and the inlet with different weightings).
class BandNoise29 {
public:
    static constexpr int NB = 29;
    static constexpr int MAX_SETS = 2;
    void init(const AuxParams& P, int nSets, uint64_t seed);
    // Band powers [Pa^2 at 1 m] for set s, reached at the end of this block
    // (dsp.block_ramp: the first block is constant).
    void setPower(int s, const double* pow29);
    // Adds the block to out[s] (n = BLOCK).
    void process(double* const* out, int n);
private:
    int nSets_ = 1;
    Rng rng_;
    double unit_[NB] = {};
    Biquad f_[NB][2];
    double gPrev_[MAX_SETS][NB] = {}, gCur_[MAX_SETS][NB] = {};
    bool first_ = true;
    double x_[BLOCK], y4_[4][BLOCK];
};

// k independent unit-rms noises low-passed twice at fc (dsp.lowpass_noise),
// normalised by the analytic gain instead of the realised std.
struct LowpassNoise {
    double a = 0, g = 1, y1 = 0, y2 = 0;
    void init(double fc, double fs = FS);
    inline double tick(Rng& r) {
        y1 = (1 - a) * r.normal() + a * y1;
        y2 = (1 - a) * y1 + a * y2;
        return y2 * g;
    }
};

// Half-sine force pulses at fractional sample times (dsp.place_pulses), causal.
class HalfSinePulses {
public:
    void init() { oa_.init(2048); }
    // s0: start time in samples relative to the first sample of this block (may be in [-1, 0)).
    void add(double s0, double amp, double dur);
    void read(double* out, int n, bool accumulate) { oa_.read(out, n, accumulate); }
private:
    OverlapAdd oa_;
};

// Force input statistics for the tests (RMS of each modal-bank drive point).
struct ForceStat {
    std::string name;
    double sum2 = 0;
    long long n = 0;
    void add(const double* x, int len) { for (int i = 0; i < len; ++i) sum2 += x[i] * x[i]; n += len; }
    double rms() const { return n ? std::sqrt(sum2 / double(n)) : 0.0; }
};

// ---------------------------------------------------------------- cooling fans
class CoolingFans {
public:
    enum Source { Fan1Outlet, Fan2Outlet, Fan3Outlet, Fan4Outlet, FanInletL, FanInletR, FanGearbox, COUNT };
    void init(const AuxParams& P, int stage = 1, uint64_t seed = 11);
    // 1 / 2 (D 656/21 p.82: flange 1:1 or 1:1.5). Safe from any thread while running (review v4,
    // 2026-12-18): the stage is taken at the start of the next process(); the drive ratio steps
    // there and each side's slip clutch carries the fan speed over (slip power -> slip noise).
    void setStage(int stage);
    int stage() const { return stage_; }   // stage in use (audio thread)
    // out[COUNT] (BLOCK samples each, overwritten).
    void process(const AuxInput& in, double* const* out);
    // traces of the last block (fan speed per side [rad/s], clutch slip power [W])
    const double* sideW(int s) const { return sideW_[s]; }
    const double* slip(int s) const { return slip_[s]; }
    void forceStats(std::vector<std::pair<std::string, double>>& out) const;
private:
    const AuxParams* P_ = nullptr;
    int stage_ = 1;
    std::atomic<int> pendingStage_{0};     // 0 = no change requested
    Rng rng_;
    // parameters
    int B_ = 8, K_ = 6;
    double sigma_[8] = {}, nRef_ = 0, qRef_ = 0, dpRef_ = 0, aAnn_ = 0, kAero_ = 0, iTail_ = 0;
    double flange_[2] = {1, 1.5}, lws_ = 0, peakRatio_ = 0, curv_ = 0, gArea_ = 0, gBar_ = 0, gK_ = 0;
    double split_ = 0.5, jitD_ = 0, jitP_ = 0, gIlHf_ = 0, rIlLf_ = 0, rIlHf_ = 0, clutchNoise_ = 0;
    double shOut_[29] = {}, shIn_[29] = {}, fc_[29] = {};
    double zs_ = 62, zf_ = 35, shaftToMain_ = 0, gearDyn_ = 0, gearFloor_ = 0;
    FanClutch side_[2];
    bool taken_[BLOCK] = {};               // the gears turn with the engine
    // per fan
    struct Fan {
        double phOff = 0, phSum = 0;
        LowpassNoise jit[16];
        // tone jitter runs at FS / JIT_DEC and is interpolated linearly:
        // amplitude factor, and cos/sin of the phase jitter (8 Hz noise).
        int jcnt = 0;
        double jaP[8] = {}, jaN[8] = {}, cpP[8] = {}, cpN[8] = {}, spP[8] = {}, spN[8] = {};
        double dbOutPrev[8] = {}, dbInPrev[8] = {};
        bool first = true;
        BandNoise29 grille, bb;
    } fan_[4];
    // clutch noise, gearbox
    Sos clutchBp_;
    double phSh_ = 0, pe_[4] = {};
    double gearFlange_ = 1, over_ = 0, aOver_ = 0;      // flange ratio when the clutch was last in; torque through the gears above the fans' own
    ModalBankMulti gbBank_;
    ForceStat fs_[2];
    // block buffers
    double sideW_[2][BLOCK] = {}, slip_[2][BLOCK] = {}, torque_[2][BLOCK] = {};
    double f1_[BLOCK], f2_[BLOCK];
};

// ---------------------------------------------------------- traverse mechanics
// Literal port of turret._mech (one call per sample).
class TraverseMechanics {
public:
    enum Out { TH_T, W_T, TH_W, W_W, PRES, Q_RELIEF, T_C, E, T_DRIVE, NOUT };
    void init(const AuxParams& P);
    void reset();
    void step(double wPump, double pedal, double manual, double thHand, double* out);
private:
    double J_t, J_w, k_c, c_c, b, ripple, T_t, T_wc, c_wv, tan_g, mu_hi, mu_lo, v_mu, r_w,
        e_max, tau_e, e_rate, Vp, Vm, beta2V, C_leak, p_set, K_rv, eta_m, k_arm, T_arm, c_arm, i_wr, i_sp, i_hw, ring;
    double th_t = 0, w_t = 0, th_w = 0, w_w = 0, p_ = 0, e_ = 0;
};

class TraverseSound {
public:
    enum Source { TurretRing, TurretShell, TraversePump, TraverseGearbox, Handwheel, COUNT };
    void init(const AuxParams& P, uint64_t seed = 21);
    void process(const AuxInput& in, double* const* out);
    // traces of the last block: TraverseMechanics::Out
    const double* trace(int k) const { return mech_[k]; }
    void forceStats(std::vector<std::pair<std::string, double>>& out) const;
    long long gritCount() const { return nGrit_; }
private:
    const AuxParams* P_ = nullptr;
    Rng rng_;
    TraverseMechanics M_;
    double pumpRatio_ = 1, Z0_ = 0, area_ = 0, vaneContact_ = 0, pumpVmax_ = 0, eMax_ = 0, rippleKin_ = 0, bulk_ = 0;
    double qmax_ = 0, reliefK_ = 0, poppet_ = 0, motorV_ = 0, iSpur_ = 1, spur0_ = 20, spurR_ = 0.03, spurFloor_ = 0;
    double iWr_ = 640, rWorm_ = 0, cosLead_ = 1, rPitch_ = 0, raceR_ = 0, nBalls_ = 0, gritPerM_ = 0;
    double gritLo_ = 0, gritHi_ = 0, rollRms_ = 0, wMax_ = 0, iHw_ = 1.125, chain0_ = 16, chain1_ = 18;
    double holes_ = 40, chainImpact_ = 0, tickF_ = 0, snapF_ = 0;
    int zv_ = 9, zm_ = 9;
    // ripple generators: phase sum + random phases
    struct Ripple { double sum = 0, pe[6] = {}; int nh = 6; };
    Ripple rPump_, rMotor_;
    double flowDec_[6] = {}, contactDec_[6] = {};     // harmonics of the flow ripple and of the vane contact
    double phW_ = 0, phM_ = 0, thHand_ = 0;
    double ngPrev_ = 0, nhPrev_ = 0;   // for crossing interpolation
    double c1Prev_ = 0, c2Prev_ = 0, c3Prev_ = 0;
    bool firstX_ = true;
    LowpassNoise wJit_;
    Sos bpHiss_, bpFlow_, bpRough_, bpRoll_, hpRing_;
    OnePoleLP floorLp_;
    HalfSinePulses race_[3], chain_, detent_;
    ModalBankMulti bRing_, bTurret_, bPump_, bFloor_, bGear_, bHand_;
    ForceStat fs_[13];
    long long nGrit_ = 0;
    double mech_[TraverseMechanics::NOUT][BLOCK] = {};
    double F_[13][BLOCK];
};

// ------------------------------------------------------------------- generator
class GeneratorSound {
public:
    void init(const AuxParams& P, uint64_t seed = 31);
    void process(const AuxInput& in, double* out);
    void forceStats(std::vector<std::pair<std::string, double>>& out) const;
    // relay switching times so far [samples from the first processed sample]
    const std::vector<long long>& relayEdges() const { return relayEdges_; }
private:
    const AuxParams* P_ = nullptr;
    Rng rng_;
    double ratio_ = 1.5, cut_ = 950, slots_ = 15, segs_ = 30, blades_ = 11, fanD_ = 0.15;
    double slotF_ = 0, brushF_ = 0, relayF_ = 0, fanGain_ = 1;
    long long t_ = 0;
    bool state_ = false;
    OnePoleLP load_;
    double phSum_ = 0, ngPrev_ = 0, segPrev_ = 0;
    Sos bpBrush_, bpFan_;
    LowpassNoise jit_;
    HalfSinePulses brush_, relay_;
    ModalBankMulti housing_, regulator_;
    ForceStat fs_[3];
    std::vector<long long> relayEdges_;
    double slot_[BLOCK], br_[BLOCK], rel_[BLOCK];
};

// ------------------------------------------------------- turret smoke extractor
// Port of smoke_fan.render (2026-12-18, review v3). Rotor ODE literal (double, same
// order); broadband in third octaves at block rate (fan law, as the cooling fans);
// Lowson blade tones k = 1..3 with 8 Hz amplitude jitter; commutator brush hits at the
// segment crossings and torque ripple on the housing box; switch click on the switch
// box. Cover-plate path factor of the outlet tones at block ends, linear in between.
// After about 1 s switched off with the rotor at rest it outputs zeros and skips work.
class SmokeFanSound {
public:
    enum Source { Inlet, Outlet, COUNT };
    void init(const AuxParams& P, uint64_t seed = 41);
    void process(const AuxInput& in, double* inlet, double* outlet);
    // vehicle-frame position for a turret azimuth (smoke_fan.positions)
    void position(int which, double az, double xyz[3]) const;
    const double* nrev() const { return nrev_; }          // rotor speed [rev/s] of the last block
    void forceStats(std::vector<std::pair<std::string, double>>& out) const;
private:
    const AuxParams* P_ = nullptr;
    Rng rng_;
    int B_ = 6, K_ = 3;
    double sigma_[3] = {}, n0_ = 0, q0_ = 0, dp0_ = 0, aAnn_ = 0, J_ = 0, Kq_ = 0, b_ = 0, wnl_ = 0, Tm_ = 0;
    double lws_ = 0, peakRatio_ = 0, curv_ = 0, split_ = 0.5, coverHf_ = 0, jitD_ = 0;
    double seg_ = 12, poles_ = 2, brushF_ = 0, rippleF_ = 0, switchF_ = 0;
    double fc_[29] = {}, shOut_[29] = {};
    double u_ = 0, v_ = 0, w_ = 0, ax_ = 0, ay_ = 0, drop_ = 0.1;
    double x_ = 0, phSum_ = 0, segPrev_ = 0, rPrev_ = 0, swPrev_ = 0, dbPrev_[3] = {};
    bool on_ = false, firstDb_ = true;
    long long t_ = 0;
    int idle_ = 0;
    OnePoleLP onS_;
    LowpassNoise jit_[3];
    BandNoise29 bb_;
    HalfSinePulses brush_, sw_;
    ModalBankMulti housing_, switchBox_;
    ForceStat fs_[3];
    double nrev_[BLOCK] = {}, fb_[BLOCK], fr_[BLOCK], fsw_[BLOCK], pm_[BLOCK];
};

// ------------------------------------------------------------- all auxiliaries
class AuxSound {
public:
    enum Source {
        Fan1Outlet, Fan2Outlet, Fan3Outlet, Fan4Outlet, FanInletL, FanInletR, FanGearbox,
        TurretRing, TurretShell, TraversePump, TraverseGearbox, Handwheel, Generator,
        SmokeFanInlet, SmokeFanOutlet, COUNT     // 2026-12-18: smoke extractor (13 -> 15)
    };
    enum Part { PartFans = 1, PartTraverse = 2, PartGenerator = 4, PartSmokeFan = 8, PartAll = 15 };
    void init(const AuxParams& P, int parts = PartAll, int fanStage = 1, uint64_t seed = 0);
    void setFanStage(int stage) { fans_.setStage(stage); }   // any thread, applied at the next block
    int fanStage() const { return fans_.stage(); }
    // out[COUNT], BLOCK floats each (overwritten; parts that are off give zeros).
    void process(const AuxInput& in, float* const* out);
    static const char* sourceName(int s);
    void sourcePosition(int s, double xyz[3]) const;
    void forceStats(std::vector<std::pair<std::string, double>>& out) const;
    CoolingFans& fans() { return fans_; }
    TraverseSound& traverse() { return trav_; }
    GeneratorSound& generator() { return gen_; }
    SmokeFanSound& smokeFan() { return smoke_; }
    int parts() const { return parts_; }
private:
    const AuxParams* P_ = nullptr;
    int parts_ = PartAll;
    double az_ = 0.0;                  // turret azimuth of the last block (smoke fan positions)
    CoolingFans fans_;
    TraverseSound trav_;
    GeneratorSound gen_;
    SmokeFanSound smoke_;
    double buf_[COUNT][BLOCK];
};

}  // namespace auxil
}  // namespace tanksnd
