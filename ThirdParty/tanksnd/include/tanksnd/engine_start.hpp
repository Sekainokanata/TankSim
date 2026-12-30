// Intake sound, starters and the start-to-idle stand-in engine
// (port of tank_track_sound/engine_start/estart/model.py and acoustics.py).
//
// On the PC, engine sound v1 owns the crank, the cylinders and the exhaust.
// What v1 needs from here:
//   * StarterModel: torque to add to v1's crank equation, and the starter
//     speed / clutch slip for the sound;
//   * IntakeStartSound: intake (4 carburettors), throttle hiss and the starter
//     sounds, from per-sample engine values (EngineFrame) that v1 provides.
// EngineStandin is the Python stand-in engine, ported only so that the
// offline renderer and the tests can run without v1.
#pragma once
#include <array>
#include <vector>
#include "tanksnd/dsp.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/pulse.hpp"
#include "tanksnd/rng.hpp"

namespace tanksnd {

enum StarterCmd { STARTER_OFF = 0, STARTER_ELECTRIC = 1, STARTER_INERTIA_SPIN = 2, STARTER_INERTIA_ENGAGE = 3 };

struct EngineStartParams {
    // engine
    double bore, stroke, rod, cr, ivo, ivc, evo, evc, dvIn, dvEx, lift, cd;
    double spark, wdur, wa, wm, lhv, afrStart, afrIdle, etaC;
    double tCold, tWarm, tLin, J, idleRpm;
    double fireOff[12];               // firing TDC of cylinders 1..12 in the 0..720 cycle (deg)
    int carb[12];                     // carburettor 0..3 of each cylinder
    // intake
    double Vm, AthMax, thIdle, govP, govI, throttleStart, ductLen, cleanerVol, outletLen, ductDia, hissGain;
    int cylPerCarb;
    // starters
    double sePower, seFree, seRatio; int sePinion, seSegments;
    double siCrank, siUp, siJ, siRatio, siTc, siMenPower, siMenTorque, siLoss; int siTeeth[3]; double siStage[3];
    void load(const Json& root);      // data/engine_start.json (whole file)
};

// Torque of the two starters (model.py simulate, starter part).
class StarterModel {
public:
    void init(const EngineStartParams& p) { p_ = &p; wf_ = phi_ = 0; }
    struct Out { double torque = 0, jEff = 0, starterRpm = 0, slipRpm = 0; bool locked = false; };
    // Before the crank update: w = crank speed (rad/s), J = engine inertia; torque of the gas and of the friction.
    Out pre(int cmd, double w, double J, double gas, double friction);
    // After the crank update (the locked inertia starter follows the crank).
    void post(int cmd, const Out& o, double wNew) { if (o.locked && cmd == STARTER_INERTIA_ENGAGE) wf_ = wNew * p_->siRatio; }
    double flywheel() const { return wf_; }
    void setFlywheel(double w) { wf_ = w; }
private:
    const EngineStartParams* p_ = nullptr;
    double wf_ = 0, phi_ = 0;         // flywheel (rad/s), angle of the hand crank
};

// Per-sample engine values for the sound (from v1 or EngineStandin), one block.
struct EngineFrame {
    int n = 0;
    std::array<double, BLOCK> rpm{}, throttle{}, starterRpm{}, starterTorque{}, slipRpm{};
    std::array<int, BLOCK> starterCmd{};
    std::array<std::array<double, BLOCK>, 4> mdotThrottle{}, pPlenum{};
    std::array<std::array<double, BLOCK>, 2> mdotExhaustBank{};   // stand-in exhaust only
    // cylinder events (intake valve closing) in this block: sample index, cylinder 1..12, fired
    int nEv = 0;
    std::array<int, 64> evSample{}, evCyl{}, evFired{};
};

class EngineStandin {
public:
    void init(const EngineStartParams& p, uint64_t seed, double omega0 = 0, double theta0 = 0, double warm = 0,
              const std::vector<double>* uniforms = nullptr);   // uniforms: numpy rng.random(5000) for tests
    // per-sample commands; throttle < 0 = idle governor towards rpmTarget
    void process(const double* throttleCmd, const int* starterCmd, const int* ignition, const double* rpmTarget,
                 int n, EngineFrame& out);
    double rpm() const { return w_ * 60 / (2 * PI); }
    StarterModel& starter() { return starter_; }
    const StarterModel& starter() const { return starter_; }
    void restart(double omega0 = 0, double theta0 = 0, double warm = 0);      // init again with the same seed, no allocation
    double maxCylPressure() const { return pcMax_; }
private:
    const EngineStartParams* p_ = nullptr;
    StarterModel starter_;
    double th_ = 0, w_ = 0, warm_ = 0, thrEff_ = 0, integ_ = 0, pcMax_ = 0;
    std::array<double, 12> mC_{}, pC_{}, Q_{}, prime_{}, prevLocal_{}, fireOff_{};
    std::array<int, 12> carb_{};
    std::array<double, 4> pM_{};
    std::vector<double> u_;
    long long kU_ = 0, i_ = 0;
    bool first_ = true;
};

// Wave guide tube of acoustics._tube (streaming).
struct Tube {
    std::vector<double> fwd, bwd;
    int nd = 2, iw = 0;
    double lp = 0, rOpenA = 0.5, loss = 0.995;
    void init(int nDelay, double rOpen, double lossF) { nd = nDelay; fwd.assign(nd, 0.0); bwd.assign(nd, 0.0); iw = 0; lp = 0; rOpenA = rOpen; loss = lossF; }
    inline double tick(double u, double rClosed) {
        int j = iw;
        double arriveOpen = fwd[j] * loss;
        lp = (1 - rOpenA) * arriveOpen + rOpenA * lp;
        double refl = -lp;
        double out = arriveOpen - refl;
        double arriveClosed = bwd[j] * loss;
        fwd[j] = rClosed * arriveClosed + u;
        bwd[j] = refl;
        iw = (iw + 1) % nd;
        return out;
    }
};

class IntakeStartSound {
public:
    enum Source { Carb1, Carb2, Carb3, Carb4, Hiss, Starter, ExhaustStandin, ValvetrainStandin, COUNT };
    static const char* sourceName(int s);
    enum StarterKind { Electric = 0, Inertia = 1 };
    void init(const EngineStartParams& p, StarterKind kind, uint64_t seed = 1);
    // out[s]: n floats of pressure at 1 m (Pa*m). nullptr drops a source.
    // Signals are delayed by 1 sample (central difference of the radiation).
    void process(const EngineFrame& f, float* const* out);
    // Emitter positions (hull coordinates, m): deck grilles, starter, exhaust.
    static std::array<double, 3> sourcePosition(int s);
    // The Python prototype uses one reflection for the whole scene
    // (0.92 - 0.3 * mean throttle). Live, the library follows the throttle
    // (0.5 s smoothing). Tests set the Python value here; < 0 = follow throttle.
    void setFixedThrottleReflection(double r) { fixedRClosed_ = r; }
private:
    double fixedRClosed_ = -1;
    void clunk(double t, double amp, const double* freqs, int nf);
    const EngineStartParams* p_ = nullptr;
    StarterKind kind_ = Electric;
    Rng rng_;
    Tube t1_[4], t2_[4], tEx_[2];
    Sos hp_[4], lpA_[4], lpB_[4], hissBp_, hissEnv_, exHp_[2], exLp_[2];
    Sos brush_, starterLp_, hum_, squeal_, clunkBp_, tailBp_;
    double rClosedSmooth_ = 0.92, fBox_ = 0;
    std::array<double, 4> c1_{}, c2_{};          // previous outputs for the central difference
    double ex1_ = 0, ex2_ = 0;
    double ph_ = 0, crank_ = 0, sqPh_ = 0;
    int prevCmd_ = 0;
    long long i_ = 0;
    OverlapAdd clunks_, ticks_;
    std::vector<double> scratch_;
};

}  // namespace tanksnd
