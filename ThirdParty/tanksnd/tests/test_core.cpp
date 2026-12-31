// Core building blocks against the Python prototypes (tests/ref/core.json,
// tools/make_refs_core.py). These are deterministic, so the tolerance is
// close to rounding.
#include "check.hpp"
#include "tanksnd/drivetrain.hpp"
#include "tanksnd/json.hpp"
#include "tanksnd/pulse.hpp"
#include "tanksnd/track.hpp"

using namespace tanksnd;

int main() {
    Json R = Json::load(std::string(TANKSND_ROOT) + "/tests/ref/core.json");
    Json T = Json::load(std::string(TANKSND_ROOT) + "/data/track.json");
    auto x = R["resample_in"].numArray();
    double e16 = relErr(resampleDown(x, 16), R["resample_16"].numArray());
    double e8 = relErr(resampleDown(x, 8), R["resample_8"].numArray());
    REPORT("resample_poly 1/16: rel err %.2e, 1/8: %.2e", e16, e8);
    CHECK(e16 < 1e-9 && e8 < 1e-9, "resample");

    struct BT { const char* n; int o; double a, b; BType t; };
    for (BT bt : {BT{"band2_300_6000", 2, 300, 6000, BType::Band}, BT{"band2_4000_12000", 2, 4000, 12000, BType::Band},
                  BT{"low2_2000", 2, 2000, 0, BType::Low}, BT{"high2_30", 2, 30, 0, BType::High},
                  BT{"low4_500", 4, 500, 0, BType::Low}, BT{"band2_70_450", 2, 70, 450, BType::Band}}) {
        Sos s = butterSos(bt.o, bt.a, bt.b, bt.t);
        auto ref = R["butter"][bt.n].numArray();
        std::vector<double> y(ref.size());
        for (size_t i = 0; i < y.size(); ++i) y[i] = s.tick(i == 0 ? 1.0 : 0.0);
        double e = relErr(y, ref);
        REPORT("butter %-18s impulse response rel err %.2e", bt.n, e);
        CHECK(e < 1e-8, "butter %s", bt.n);
    }
    {
        auto a = R["hc"]["args"].numArray();
        double e = relErr(hcPulse(a[0], a[1], a[2], a[3], a[4]), R["hc"]["y"].numArray());
        auto b = R["hc_soil"]["args"].numArray();
        double e2 = relErr(hcPulse(b[0], b[1], b[2], b[3], b[4], FS, 16, 0.15), R["hc_soil"]["y"].numArray());
        REPORT("hc_pulse steel rel err %.2e, soil %.2e", e, e2);
        CHECK(e < 1e-9 && e2 < 1e-9, "hc_pulse");
        auto d = R["dip"]["args"].numArray();
        double e3 = relErr(dipPulse(d[0], d[1], d[2], d[3], d[4], d[5], d[6]), R["dip"]["y"].numArray());
        REPORT("dip_pulse rel err %.2e", e3);
        CHECK(e3 < 1e-9, "dip_pulse");
    }
    // modal bodies, impulse responses
    const Json& M = T["modes"];
    const Json& P = T["params"];
    std::vector<double> f(3000, 0.0); f[0] = 1.0; f[700] = -0.5;
    struct MB { const char* key; ModeTable t; const char* pt; };
    // 2026-12-17: radiation sqrt(Q/4pi), sqrt(sigma) and the compact-body factor, as tsound core.py
    const double rn = std::sqrt(P.get("radiation.directivity_q") / (4 * PI));
    auto cr = [&](const char* k) { return P.get(std::string("radiation.compact_radius.") + k); };
    ModeTable hull = ModeTable::plate(P.get("hull_side_plate.length"), P.get("hull_side_plate.height"),
                                      P.get("hull_side_plate.thickness"), P.get("hull_side_plate.loss_factor"),
                                      210e9, 0.29, 7850.0, 4000.0, 0.37, 0.43, rn);
    ModeTable arm = ModeTable::beam(P.get("swing_arm.length"), P.get("swing_arm.section_height"),
                                    P.get("swing_arm.section_width"), P.get("swing_arm.loss_factor"), 210e9, 7850.0, rn);
    CHECK(relErr(hull.f, R["hull_modes"]["f"].numArray()) < 1e-12, "plate modes f");
    CHECK(relErr(hull.gain["drive"], R["hull_modes"]["g"].numArray()) < 1e-12, "plate modes g");
    CHECK(relErr(hull.rad, R["hull_modes"]["rad"].numArray()) < 1e-12, "plate modes rad");
    { std::vector<double> kept; for (double hz : arm.f) if (hz < 16000) kept.push_back(hz);   // Python keeps f < 16 kHz
      CHECK(relErr(kept, R["arm_modes"]["f"].numArray()) < 1e-12, "beam modes f"); }
    REPORT("plate: %zu modes, beam: %zu modes", hull.f.size(), arm.f.size());
    for (MB mb : {MB{"link/sprocket_window", ModeTable::fromJson(M["link"], 0.0, rn, cr("link")), "sprocket_window"},
                  MB{"wheel/rim_radial", ModeTable::fromJson(M["wheel"], 0.0, rn, cr("wheel")), "rim_radial"},
                  MB{"sprocket/tooth_tip_tangential", ModeTable::fromJson(M["sprocket"], 0.0, rn, cr("sprocket")), "tooth_tip_tangential"},
                  MB{"hull/drive", hull, "drive"}, MB{"arm/tip", arm, "tip"}}) {
        ModalBank b;
        mb.t.makeBank(b, mb.pt);
        std::vector<double> y(f.size(), 0.0);
        for (size_t o = 0; o < f.size(); o += 256) b.process(f.data() + o, y.data() + o, int(std::min<size_t>(256, f.size() - o)));
        double e = relErr(y, R["modal"][mb.key].numArray());
        REPORT("modal %-30s %2d modes, rel err %.2e", mb.key, b.modes(), e);
        CHECK(e < 1e-7, "modal %s", mb.key);
    }
    // pulse banks of the track model
    {
        TrackSide ts;  // builds the same banks internally; compare via a fresh build here
        const Json& G = T["geometry"];
        double kT = P.get("contact.tyre_youngs_modulus") * G["tyre_width_m"].num() * P.get("contact.tyre_contact_length") / G["tyre_thickness_m"].num();
        CHECK(std::fabs(kT - R["k_tyre"].num()) < 1e-6 * kT, "k_tyre");
        PulseBank w;
        w.build(SPEED_GRID, [&](double v) { return dipPulse(v, P.get("contact.wheel_unsprung_mass"), P.get("suspension.torsion_wheel_rate") / 3, kT, 0.075,
                                                             P.get("contact.joint_dip_depth"), P.get("contact.joint_dip_length")); });
        double em = 0;
        for (size_t i = 0; i < w.pulses.size(); ++i) em = std::fmax(em, relErr(w.pulses[i], R["banks"]["wheel_joint"][i].numArray()));
        REPORT("wheel_joint bank (12 speeds) max rel err %.2e", em);
        CHECK(em < 1e-9, "wheel bank");
    }
    // event times
    {
        std::vector<double> v(48000);
        for (int i = 0; i < 48000; ++i) v[i] = 0.5 + 3.5 * i / 47999.0;
        auto rt = R["events"]["t"].numArray();
        auto rk = R["events"]["k"].numArray();
        // same crossing rule as TrackSide::eventsAt
        double s = 0, off = 0.37 * 0.13; long long k = (long long)std::floor((v[0] / FS - off) / 0.13);
        k = (long long)std::ceil((v[0] / FS - off) / 0.13);
        std::vector<double> t; std::vector<double> ks;
        double sOld = 0;
        for (int i = 0; i < 48000; ++i) {
            double sNew = sOld + v[i] / FS;
            if (i > 0) while (off + k * 0.13 <= sNew) { t.push_back(i - 1 + (off + k * 0.13 - sOld) / (sNew - sOld)); ks.push_back(double(k)); ++k; }
            sOld = sNew;
        }
        (void)s;
        double e = 0;
        for (size_t i = 0; i < std::min(t.size(), rt.size()); ++i) e = std::fmax(e, std::fabs(t[i] - rt[i]));
        REPORT("event_times: %zu events (Python %zu), max time error %.2e samples", t.size(), rt.size(), e);
        CHECK(t.size() == rt.size() && e < 1e-6, "event times");
    }
    {   // a gear pair that is let go turns on as it was: no blow (128,000 N before), whatever the speed and the place in the mesh
        Json D = Json::load(std::string(TANKSND_ROOT) + "/data/drivetrain.json");
        double worst = 0;
        for (int q = 0; q < 6; ++q)
            for (int n = 0; n < 40; ++n) {
                dt::LooseGear g;
                g.te.load(D["te"][std::to_string(210 + q)]);
                g.k = D["gear_noise"]["rattle_k"].num();
                g.bl = D["gear_noise"]["rattle_backlash"].num();
                g.drag = D["gear_noise"]["loose_gear_drag"].num();
                const double r = 0.09, m = 5, w = 60 + 5 * n;
                double th = 0.37 * n;
                for (int k = 0; k < 148; ++k, th += w / FS) {
                    const double F = g.tick(th * r, th * 40 / (2 * PI), m, 2 * 0.05 * std::sqrt(g.k * m), r, k < 100 ? 1 : 0);
                    worst = std::fmax(worst, std::fabs(F));
                }
            }
        REPORT("gear pair let go: %.0f N in the first ms", worst);
        CHECK(worst < 5000, "a gear pair that is let go gives a blow");
    }
    return finish("test_core");
}
