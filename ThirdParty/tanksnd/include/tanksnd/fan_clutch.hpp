// The clutch of the cooling fans and the run of the two fans of one side: one block of code for the sound of
// the fans (auxiliary.cpp) and for their load on the engine (drivetrain.cpp), so that both have the same speed
// and the same torque. Port of tank_aux_sound/auxsound/clutch.py.
//
// HL 230 (D 656/21 p.9, PDF p.13): a centrifugal clutch in the two-speed gear at the engine, which slips above
// a certain torque; its weights press as the fans pull; switched off, the whole fan drive comes to rest.
#pragma once

#include <cmath>

#include "tanksnd/dsp.hpp"

namespace tanksnd {

struct FanClutch {
    // parameters, all at the fan shaft
    double J = 0;                   // kg m2, two fans and their drive
    double capacity = 0;            // N m, at wFull
    double kAero = 0;               // N m s2, of one fan
    double drag = 0;                // N m, bearings, seals and gears of the drive running out
    double wFull = 1;               // rad/s, fans at 3000 rpm of the engine in stage 2
    // state
    double w = 0;                   // rad/s
    double slip = 0;                // W
    double torque = 0;              // N m that the clutch passes on
    bool taken = true;              // in, and the fans have come up to speed since

    void init(double inertia, double cap, double ramp, double aero, double dragTorque, double full) {
        *this = FanClutch();
        J = inertia; capacity = cap; kAero = aero; drag = dragTorque; wFull = full;
        press_.a = std::exp(-1.0 / (ramp / 3 * FS));
    }
    // one sample. wd: speed of the drive, in: 0 out .. 1 in
    void step(double wd, double in) {
        const double dt = 1.0 / 48000.0;
        const bool out = !(in > 0.5);
        if (settle_ > 0) {                                      // the first block: in and up to speed, or at rest
            --settle_;
            press_.y = in;
            w = out ? 0.0 : wd;
            locked_ = taken = !out;
            before_ = wd;
        }
        const double press = press_.tick(in);
        if (out) taken = false;
        double most = capacity * press;
        if (!taken) most *= (wd / wFull) * (wd / wFull);        // the weights
        const double air = 2.0 * kAero * w * std::fabs(w);
        slip = 0.0;
        if (locked_) {
            const double need = J * (wd - before_) / dt + 2.0 * kAero * wd * std::fabs(wd);
            if (std::fabs(need) <= most) {
                before_ = w = wd;
                torque = 2.0 * kAero * wd * std::fabs(wd);
                taken = !out;
                return;
            }
            locked_ = false;
        }
        torque = most * (wd >= w ? 1.0 : -1.0);
        double next = w + dt * (torque - air) / J;
        if (out || (!taken && most < drag)) {                   // while the clutch carries, these losses are in drive_efficiency
            const double less = dt * drag / J;
            next = std::fabs(next) <= less ? 0.0 : next - std::copysign(less, next);
            if (next == 0.0 && w == 0.0) torque = 0.0;          // they stand
        }
        if (wd != w && (wd - w) * (wd - next) <= 0.0 && most > 0.0) {
            next = wd;
            locked_ = true;
        }
        slip = std::fabs(torque * (wd - w));
        w = next;
        before_ = wd;
    }
private:
    OnePoleLP press_;
    double before_ = 0;
    bool locked_ = true;
    int settle_ = BLOCK;
};

}  // namespace tanksnd
