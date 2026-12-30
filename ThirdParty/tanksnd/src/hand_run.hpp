// Internal: one start by hand with the inertia starter, from the first turn of the crank to idling
// (engine_start.hpp; D 656/21 pp.14-16, 19). Two men spin the flywheel; the lever pushes the pinion into the
// ring gear and closes the clutch; the lever is let go when the engine runs by itself, or it stops again
// because the flywheel is empty.
// The game shows the same crank speed (apps/start_trace.cpp -> UE Mechanism/EngineStartHand.h): the speed of
// the flywheel at the lever is one of LEVELS steps, so what the engine does then is one of as many curves.
#pragma once
#include <algorithm>
#include <cmath>

#include "tanksnd/engine_start.hpp"

namespace tanksnd {

class HandRun {
public:
    static constexpr double CATCH_RPM = 450, HOLD_S = 0.3;   // as StartRun; the man at the lever hears it and lets go
    static constexpr double LEVER_S = 0.25;                  // the pinion's way into the ring gear
    static constexpr double STEP_RPM = 2.5;                  // of the hand crank, between two levels
    static constexpr int LEVELS = 28;                        // 2.5 to 70 rpm
    static constexpr int SEED = 21;                          // of the engine: the middle one of 24, starts from 47.5 rpm on
    static int level(double handleRpm) { return std::min(std::max(int(std::lround(handleRpm / STEP_RPM)) - 1, 0), LEVELS - 1); }

    enum Phase { REST, CRANK, COAST, LEVER, ENGAGED, OVER };
    void init(const EngineStartParams& p) { p_ = &p; phase_ = REST; engine_.init(p, SEED); }    // allocates
    void crank() {                                           // the men take the crank; the flywheel may still turn
        if (phase_ == CRANK) return;
        renew();
        phase_ = CRANK;
    }
    void rest() { if (phase_ == CRANK) phase_ = COAST; else if (phase_ >= LEVER) { renew(); phase_ = COAST; } }
    // the speed the host has: the same level then, also where the sound has not heard them turn it
    void set(double handleRpm) { if (phase_ < LEVER) engine_.starter().setFlywheel(std::max(handleRpm, 0.0) * p_->siUp * 2 * PI / 60); }
    void lever() { lever(level(handleRpm())); }
    void lever(int l) {
        if (phase_ >= LEVER || engine_.starter().flywheel() < 1) return;
        from_ = engine_.starter().flywheel();
        to_ = (l + 1) * STEP_RPM * p_->siUp * 2 * PI / 60;
        renew();
        phase_ = LEVER; caught_ = -1; t_ = 0;
    }
    void process(EngineFrame& f) {
        if (phase_ == LEVER) {
            const double u = std::min(t_ / LEVER_S, 1.0);
            engine_.starter().setFlywheel(from_ + (to_ - from_) * u);        // at most 1.25 rpm of the crank
            if (u >= 1) phase_ = ENGAGED;
        }
        if (phase_ == ENGAGED && caught_ < 0 && engine_.rpm() > CATCH_RPM) caught_ = t_;
        const bool on = phase_ == ENGAGED && !released();
        std::fill_n(thr_, BLOCK, phase_ < LEVER || on ? p_->throttleStart : -1.0);
        std::fill_n(want_, BLOCK, p_->idleRpm);
        std::fill_n(cmd_, BLOCK, phase_ == CRANK ? int(STARTER_INERTIA_SPIN) : on ? int(STARTER_INERTIA_ENGAGE) : int(STARTER_OFF));
        std::fill_n(ign_, BLOCK, phase_ >= LEVER ? 1 : 0);
        if (phase_ == LEVER) std::fill_n(thr_, BLOCK, p_->throttleStart);
        engine_.process(thr_, cmd_, ign_, want_, BLOCK, f);
        t_ += BLOCK / FS;
        if (failed()) phase_ = OVER;
    }
    Phase phase() const { return phase_; }
    bool released() const { return caught_ >= 0 && t_ >= caught_ + HOLD_S; }
    double sinceRelease() const { return released() ? t_ - caught_ - HOLD_S : 0; }
    // the flywheel is empty and the engine stands
    bool failed() const { return phase_ == OVER || (phase_ == ENGAGED && caught_ < 0 && t_ > 1 && engine_.rpm() < 1); }
    bool turning() const { return handleRpm() > 1; }
    double time() const { return t_; }                       // s since the lever was pulled
    double flywheelRpm() const { return engine_.starter().flywheel() * 60 / (2 * PI); }
    double handleRpm() const { return p_ ? flywheelRpm() / p_->siUp : 0; }
private:
    void renew() {                                           // the engine stands, whatever it did before; the flywheel stays
        const double w = engine_.starter().flywheel();
        engine_.restart();
        engine_.starter().setFlywheel(w);
    }
    const EngineStartParams* p_ = nullptr;
    EngineStandin engine_;
    Phase phase_ = REST;
    double from_ = 0, to_ = 0, caught_ = -1, t_ = 0;
    double thr_[BLOCK], want_[BLOCK];
    int cmd_[BLOCK], ign_[BLOCK];
};

}  // namespace tanksnd
