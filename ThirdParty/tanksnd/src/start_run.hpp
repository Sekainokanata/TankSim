// Internal: one start with the electric starter, from standstill to idling (engine_start.hpp).
// The game shows the same crank speed (apps/start_trace.cpp -> UE Mechanism/EngineStart.h), so the seed and
// the driver's part are fixed: throttle a little open and starter on, off when the engine runs by itself.
#pragma once
#include <algorithm>

#include "tanksnd/engine_start.hpp"

namespace tanksnd {

class StartRun {
public:
    static constexpr double CATCH_RPM = 450, HOLD_S = 0.1;   // the starter is let go this long after catching
    void begin(const EngineStartParams& p) { p_ = &p; engine_.init(p, 1); caught_ = -1; t_ = 0; }
    void process(EngineFrame& f) {
        if (caught_ < 0 && engine_.rpm() > CATCH_RPM) caught_ = t_;
        const bool on = !released();
        double thr[BLOCK], want[BLOCK];
        int cmd[BLOCK], ign[BLOCK];
        std::fill_n(thr, BLOCK, on ? p_->throttleStart : -1.0);
        std::fill_n(want, BLOCK, p_->idleRpm);
        std::fill_n(cmd, BLOCK, on ? int(STARTER_ELECTRIC) : int(STARTER_OFF));
        std::fill_n(ign, BLOCK, 1);
        engine_.process(thr, cmd, ign, want, BLOCK, f);
        t_ += BLOCK / FS;
    }
    bool released() const { return caught_ >= 0 && t_ >= caught_ + HOLD_S; }
    double sinceRelease() const { return released() ? t_ - caught_ - HOLD_S : 0; }
    double time() const { return t_; }
private:
    const EngineStartParams* p_ = nullptr;
    EngineStandin engine_;
    double caught_ = -1, t_ = 0;
};

}  // namespace tanksnd
