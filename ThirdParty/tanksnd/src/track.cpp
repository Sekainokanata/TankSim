#include "tanksnd/track.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tanksnd {

static const char* kGround[4] = {"concrete", "gravel", "soil", "mud"};
const char* groundName(Ground g) { return kGround[int(g)]; }
bool groundFromName(const std::string& s, Ground& g) {
    for (int i = 0; i < 4; ++i) if (s == kGround[i]) { g = Ground(i); return true; }
    return false;
}

static const char* kSrc[TrackSide::COUNT] = {
    "sprocket", "idler", "touchdown",
    "wheel1", "wheel2", "wheel3", "wheel4", "wheel5", "wheel6", "wheel7", "wheel8",
    "top2", "top3", "top4", "top5", "top6", "top7",
    "slap", "rub", "scrape", "grains", "suction", "hull",
    "bump_stop1", "bump_stop2", "bump_stop3", "bump_stop4", "bump_stop5", "bump_stop6", "bump_stop7", "bump_stop8",
    "ht90_front", "ht90_rear", "wheels_front", "wheels_mid", "wheels_rear"};
const char* TrackSide::sourceName(int s) { return (s >= 0 && s < COUNT) ? kSrc[s] : "?"; }

// ------------------------------------------------------------------ modes
ModeTable ModeTable::fromJson(const Json& j, double extraEta, double radNorm, double compactRadius) {
    ModeTable t;
    t.f = j["f_hz"].numArray();
    std::vector<double> e = j["eta"].numArray();
    t.eta.assign(t.f.size(), 0.0);
    for (size_t i = 0; i < t.f.size(); ++i) t.eta[i] = (e.size() == 1 ? e[0] : e[i]) + extraEta;
    if (j.has("rad_surface")) {
        // 2026-12-17 (track thread, 作業メモ 2.1): rad = surface * sqrt(sigma) * sqrt(Q/4pi),
        // sigma times (ka)^2/(1+(ka)^2) for parts smaller than the wavelength
        std::vector<double> surf = j["rad_surface"].numArray(), sig = j["sigma"].numArray();
        t.rad.resize(t.f.size());
        for (size_t i = 0; i < t.f.size(); ++i) {
            double s = sig[i];
            if (compactRadius > 0) { double ka = 2 * PI * t.f[i] / C_AIR * compactRadius; s *= ka * ka / (1 + ka * ka); }
            t.rad[i] = surf[i] * std::sqrt(s) * radNorm;
        }
    } else {
        t.rad = j["rad"].numArray();   // first-version table (rad = surface * sigma)
        for (auto& r : t.rad) r *= radNorm;
    }
    for (auto& kv : j["gain"].items()) t.gain[kv.first] = kv.second.numArray();
    return t;
}

ModeTable ModeTable::plate(double Lx, double Ly, double h, double eta, double E, double nu, double rho,
                           double fMax, double d0, double d1, double radNorm) {
    // track core.plate_body: simply supported plate, unit modal mass shapes
    const double D = E * h * h * h / (12 * (1 - nu * nu));
    const double mass = rho * h * Lx * Ly;
    const double fc = C_AIR * C_AIR / (2 * PI) * std::sqrt(rho * h / D);
    struct M { double f, g, r; };
    std::vector<M> v;
    for (int m = 1; m < 30; ++m)
        for (int n = 1; n < 30; ++n) {
            double f = PI / 2 * std::sqrt(D / (rho * h)) * ((m / Lx) * (m / Lx) + (n / Ly) * (n / Ly));
            if (f > fMax) continue;
            double amp = 2 / std::sqrt(mass);
            double g = amp * std::sin(m * PI * d0 / Lx) * std::sin(n * PI * d1 / Ly);
            double sigma = 1 / (1 + (fc / f) * (fc / f)) * (((m * n) % 2) ? 1.0 : 0.3);
            v.push_back({f, g, amp / 2 * std::sqrt(Lx * Ly) * std::sqrt(sigma) * radNorm});   // sqrt(sigma): 2026-12-17
        }
    std::stable_sort(v.begin(), v.end(), [](const M& a, const M& b) { return a.f < b.f; });
    ModeTable t;
    for (auto& x : v) { t.f.push_back(x.f); t.eta.push_back(eta); t.gain["drive"].push_back(x.g); t.rad.push_back(x.r); }
    return t;
}

ModeTable ModeTable::beam(double L, double hgt, double wid, double eta, double E, double rho, double radNorm) {
    const double beta[5] = {1.8751, 4.6941, 7.8548, 10.9955, 14.1372};
    const double A = hgt * wid, m = rho * A * L;
    ModeTable t;
    const double I[2] = {wid * hgt * hgt * hgt / 12, hgt * wid * wid * wid / 12};
    const double wr[2] = {wid, hgt};
    for (int p = 0; p < 2; ++p)
        for (double b : beta) {
            t.f.push_back((b / L) * (b / L) * std::sqrt(E * I[p] / (rho * A)) / (2 * PI));
            t.eta.push_back(eta);
            t.gain["tip"].push_back(2 / std::sqrt(m));
            t.rad.push_back(1 / std::sqrt(m) * std::sqrt(L * wr[p]) * 0.3 * radNorm);
        }
    return t;
}

void ModeTable::makeBank(ModalBank& b, const std::string& point, double scale) const {
    auto it = gain.find(point);
    if (it == gain.end()) throw std::runtime_error("mode table has no point " + point);
    std::vector<double> w(f.size());
    for (size_t i = 0; i < f.size(); ++i) w[i] = rad[i] * it->second[i];
    b.init(f, eta, w, scale);
}

// ------------------------------------------------------------------ init
void TrackSide::initStream(Stream& st, double offset, const PulseBank* bank, double amp, bool wear, double jt, double hf) {
    st.offset = offset; st.bank = bank; st.amp = amp; st.wear = wear; st.jt = jt; st.hfLevel = hf;
    st.k = (long long)std::floor((s_ - offset) / pitch_) + 1;
    size_t len = std::max(bank->maxLen(), bGround_[3].maxLen()) + BLOCK + 2 * LATENCY + 64;     // blows on the ground come in, too
    st.force.init(len);
    st.hf.init(1440 + BLOCK + LATENCY + 64);
}

void TrackSide::init(const Json& J, int side, uint64_t seed) {
    side_ = side;
    rng_.reseed(seed * 10 + uint64_t(side));
    const Json& P = J["params"];
    const Json& G = J["geometry"];
    pitch_ = G["pitch_m"].num();
    nLinks_ = int(G["links_per_side"].num());
    stationsX_ = G["stations_x"].numArray();
    auto xz = G["sprocket_xz"].numArray(); sprX_ = xz[0]; sprZ_ = xz[1];
    xz = G["idler_xz"].numArray(); idlX_ = xz[0]; idlZ_ = xz[1];
    gap_ = G["track_gap_m"].num();
    if (P.has("positions")) {
        tdDx_ = P.get("positions.touchdown_dx"); tdZ_ = P.get("positions.touchdown_z");
        botZ_ = P.get("positions.bottom_run_z"); topZ_ = P.get("positions.top_run_z");
        rubZ_ = P.get("positions.rub_z"); bumpZ_ = P.get("positions.bump_z"); ht90Z_ = P.get("positions.ht90_z");
        auto hp = P.at("positions.hull_plate").numArray(); hullX_ = hp[0]; hullZ_ = hp[1];
    }
    const double frontAngle = G["front_angle_rad"].num();
    const double idlerNeff = G["idler_n_eff"].num();
    s_ = 0;
    // 2026-12-17 corrections of the track thread (tank_track_sound 作業メモ_2026-12-17_修正.md 2, 9.1):
    // radiation sqrt(Q/4pi) and sqrt(sigma), impact masses from the link + pin mass, idler lever,
    // provisional idler gain and overall trim. All four steps on (Python TSOUND_STEPS default).
    const double linkMass = P.get("contact.impact_link_mass");          // 30.1 kg (was CAD link 26.76)
    radNorm_ = std::sqrt(P.get("radiation.directivity_q") / (4 * PI));
    trim_ = std::pow(10.0, P.get("level.provisional_trim_db") / 20);
    idlerGain_ = std::pow(10.0, P.get("contact.idler_gain_db") / 20);

    // ---- pulse banks (render._banks, ground_bank)
    const double mS = P.get("contact.sprocket_eff_mass_factor") * linkMass, eS = P.get("contact.steel_restitution");
    const double Estar = 210e9 / (2 * (1 - 0.29 * 0.29));
    const double kSpr = 4.0 / 3.0 * Estar * std::sqrt(P.get("contact.sprocket_radius"));
    const double kIdl = 4.0 / 3.0 * Estar * std::sqrt(P.get("contact.idler_contact_radius"));
    const double fsI = P.get("contact.sprocket_impact_factor");
    const double idlF = P.get("contact.idler_contact_lever") * std::sin(2 * PI / idlerNeff);
    const double mI = P.get("contact.idler_eff_mass_factor") * linkMass;
    bSprocket_.build(SPEED_GRID, [&](double v) { return hcPulse(mS, kSpr, 1.5, eS, v * fsI); });
    bIdler_.build(SPEED_GRID, [&](double v) { return hcPulse(mI, kIdl, 1.5, eS, v * idlF); });
    const double kT = P.get("contact.tyre_youngs_modulus") * G["tyre_width_m"].num() * P.get("contact.tyre_contact_length")
                      / G["tyre_thickness_m"].num();
    const double zeta = 0.5 * 0.15;
    const double ksW = P.get("suspension.torsion_wheel_rate") / 3;
    const double dD = P.get("contact.joint_dip_depth"), dL = P.get("contact.joint_dip_length");
    const double mW = P.get("contact.wheel_unsprung_mass"), mTop = P.get("contact.top_run_mass_per_wheel");
    bWheel_.build(SPEED_GRID, [&](double v) { return dipPulse(v, mW, ksW, kT, zeta, dD, dL); });
    bTop_.build(SPEED_GRID, [&](double v) { return dipPulse(v, mTop, 0.0, kT, zeta, dD * 0.6, dL); });
    const double sa = sinFront_ = std::sin(frontAngle);
    for (int g = 0; g < 4; ++g) {
        std::string b = std::string("grounds.") + kGround[g] + ".";
        double k = P.get(b + "stiffness"), n = P.get(b + "exponent"), e = P.get(b + "restitution");
        bGround_[g].build(SPEED_GRID, [&](double v) { return hcPulse(linkMass * 0.6, k, n, e, v * sa, FS, 16, 0.15); });
        cushion_[g] = P.get(b + "drive_cushion");
        scrape_[g] = P.get(b + "scrape");
        grains_[g] = P.get(b + "grains");
        suction_[g] = P.get(b + "suction");
    }
    // ---- other params
    slapRate_ = P.get("contact.top_slap_rate"); slapGain_ = P.get("contact.top_slap_gain");
    rubForce_ = P.get("ground_noise.rub_force_n"); scrapePa_ = P.get("ground_noise.scrape_pa") * radNorm_;
    grainPa_ = P.get("ground_noise.grain_click_pa") * radNorm_; suctionPa_ = P.get("ground_noise.suction_pa") * radNorm_;
    hullTr_ = P.get("hull_side_plate.transmissibility");
    dampFlowGain_ = P.get("suspension.damper_flow_gain") * radNorm_;   // direct-pressure source: x sqrt(Q/4pi)
    stop_ = P.get("suspension.travel_to_bump_stop");
    ks_ = P.get("suspension.torsion_wheel_rate");
    mSt_ = 3 * mW;
    kT3_ = 3 * kT;
    cT_ = 2 * 0.075 * std::sqrt(kT3_ * mSt_);
    const double cD = 0.6 * std::sqrt(ks_ * mSt_);

    // ---- the track sliding over the ground: sound power = efficiency x friction x load x speed, so
    // p at 1 m = sqrt(rho c Q / 4 pi x power). Absolute, therefore without the trim of the impacts
    slideRng_.reseed(seed * 10 + 7 + uint64_t(side));
    for (int g = 0; g < 4; ++g) {
        auto of = [&](const char* what) { return P.get(std::string("ground_slide.") + what + "." + kGround[g]); };
        const Sos f = butterBand(1, of("band_low"), of("band_high"));
        Sos probe = f;
        double e = 0;
        for (int i = 0; i < 9600; ++i) { const double h = probe.tick(i == 0); e += h * h; }
        slidePa_[g] = std::sqrt(RHO_C * of("efficiency") * of("friction") * P.get("ground_slide.rest_load_n") / e) * radNorm_ / trim_;
        for (Sos& s : slideFilt_[g]) s = f;
    }
    for (auto& s : slideSlow_) s.set(40.0);
    for (auto& h : hit_) h.init(bGround_[3].maxLen() + BLOCK + 2 * LATENCY + 64);

    // ---- hf grains (core.hf_grains): 8 decaying 4-12 kHz noise grains, unit energy
    hfGrains_.assign(8, std::vector<double>(size_t(0.03 * FS)));
    {
        Rng gr(7);
        for (auto& gv : hfGrains_) {
            Sos bp = butterBand(2, 4000, 12000);
            double e = 0;
            for (size_t i = 0; i < gv.size(); ++i) { gv[i] = bp.tick(gr.normal()) * std::exp(-(i / FS) / 0.004); e += gv[i] * gv[i]; }
            for (auto& x : gv) x /= std::sqrt(e);
        }
    }
    // ---- wear per link, fixed
    wear_.resize(nLinks_);
    for (auto& w : wear_) w = 1 + 0.15 * rng_.normal();

    // ---- streams
    initStream(sSprocket_, 0.0, &bSprocket_, 1.0, true, 0.4e-3, 2e-6 * radNorm_);
    initStream(sIdler_, 0.37 * pitch_, &bIdler_, 1.0, true, 0.4e-3, 1.5e-6 * radNorm_);
    initStream(sTouch_, 0.61 * pitch_, &bGround_[0], 1.0, true, 0.4e-3, 0.0);
    for (int i = 0; i < 8; ++i) {
        double off = std::fmod(-stationsX_[i], pitch_); if (off < 0) off += pitch_;
        initStream(sWheel_[i], off, &bWheel_, WHEEL_AMP, true, 0.2e-3, 0.0);
        if (i >= 1 && i <= 6) {
            double o2 = std::fmod(off + 0.5 * pitch_, pitch_);
            initStream(sTop_[i - 1], o2, &bTop_, 1.0, true, 0.4e-3, 0.0);
        }
    }
    liftOffset_ = 0.13 * pitch_;
    liftK_ = (long long)std::floor((s_ - liftOffset_) / pitch_) + 1;
    slapForce_.init(bTop_.maxLen() + BLOCK + LATENCY + 64);
    scrapeEnv_.init(size_t(0.025 * FS) + BLOCK + LATENCY + 64);
    grainsBuf_.init(size_t(0.008 * FS) + BLOCK + LATENCY + 64);
    suctionBuf_.init(size_t(0.06 * FS) + BLOCK + LATENCY + 64);
    scratch_.assign(size_t(0.06 * FS) + 8, 0.0);
    scrapeGrain_.resize(size_t(0.025 * FS));
    for (size_t q = 0; q < scrapeGrain_.size(); ++q) scrapeGrain_[q] = std::exp(-double(q) / (0.008 * FS));
    rubFilt_ = butterBand(2, 300, 6000);
    scrapeFilt_ = butterBand(2, 600, 5000);
    suctionFilt_ = butterBand(2, 70, 450);
    hullLP_.set(2000.0);
    slapStation_ = 1 + rng_.integers(6);
    grainsStation_ = rng_.integers(8);

    // ---- bump stations
    bStrike_.build(SPEED_GRID, [&](double v) {
        return hcPulse(P.get("suspension.bump_stop_eff_mass"), P.get("suspension.bump_stop_stiffness"), 1.5, 0.4, v); });
    bKnock_.build({0.02, 0.04, 0.07, 0.1, 0.15, 0.2, 0.3, 0.45, 0.6, 0.8, 1.0},
                  [&](double v) { return hcPulse(5.0, 2e9, 1.5, 0.5, v); });
    strikeHfTables_.assign(8, {});
    for (int g = 0; g < 8; ++g)
        for (auto& p : bStrike_.pulses) {      // np.convolve(f, grain) of each strike pulse
            std::vector<double> c(p.size() + hfGrains_[g].size() - 1, 0.0);
            for (size_t a = 0; a < p.size(); ++a)
                for (size_t b = 0; b < hfGrains_[g].size(); ++b) c[a + b] += p[a] * hfGrains_[g][b];
            strikeHfTables_[g].push_back(std::move(c));
        }
    std::string ds = P.at("suspension.damper_stations").isString() ? P.at("suspension.damper_stations").str() : "1,8";
    std::vector<int> dampers;
    for (size_t b = 0; b <= ds.size();) {
        size_t e = ds.find(',', b); if (e == std::string::npos) e = ds.size();
        dampers.push_back(std::atoi(ds.substr(b, e - b).c_str()) - 1);
        b = e + 1;
    }
    for (int i = 0; i < 8; ++i) {
        Station& S = st_[i];
        S = Station();
        S.hasDamper = std::find(dampers.begin(), dampers.end(), i) != dampers.end();
        S.c = cT_ + (S.hasDamper ? cD : 0.0);
        S.strike.init(bStrike_.maxLen() + BLOCK + LATENCY + 64);
        S.strikeHf.init(bStrike_.maxLen() + 1440 + BLOCK + LATENCY + 64);
        S.knock.init(bKnock_.maxLen() + BLOCK + LATENCY + 64);
        S.flowFilt = butterBand(2, 1200, 6000);
    }

    // ---- mode banks
    const Json& M = J["modes"];
    auto cr = [&](const char* k) { return P.get(std::string("radiation.compact_radius.") + k); };
    ModeTable link = ModeTable::fromJson(M["link"], 0.0, radNorm_, cr("link")),
              wheel = ModeTable::fromJson(M["wheel"], 0.0, radNorm_, cr("wheel")),
              spr = ModeTable::fromJson(M["sprocket"], 0.0, radNorm_, cr("sprocket")),
              idl = ModeTable::fromJson(M["idler"], 0.0, radNorm_, cr("idler"));
    ModeTable hull = ModeTable::plate(P.get("hull_side_plate.length"), P.get("hull_side_plate.height"),
                                      P.get("hull_side_plate.thickness"), P.get("hull_side_plate.loss_factor"),
                                      210e9, 0.29, 7850.0, 4000.0, 0.37, 0.43, radNorm_);
    ModeTable arm = ModeTable::beam(P.get("swing_arm.length"), P.get("swing_arm.section_height"),
                                    P.get("swing_arm.section_width"), P.get("swing_arm.loss_factor"), 210e9, 7850.0, radNorm_);
    link.makeBank(mSprLink_, "sprocket_window"); spr.makeBank(mSprTooth_, "tooth_tip_tangential");
    link.makeBank(mIdlLink_, "wheel_path_centre"); idl.makeBank(mIdlRim_, "rim_radial");
    link.makeBank(mTouch_, "grouser_bottom");
    for (int i = 0; i < 8; ++i) {
        wheel.makeBank(mWheelW_[i], "rim_radial");
        link.makeBank(mWheelL_[i], (i % 2) ? "wheel_path_outer" : "wheel_path_centre");
        link.makeBank(mHit_[i], "grouser_bottom");
        arm.makeBank(mBumpArm_[i], "tip");
        hull.makeBank(mBumpHull_[i], "drive", RHO_C * 0.3);
    }
    for (int i = 0; i < 6; ++i) { wheel.makeBank(mTopW_[i], "rim_radial"); link.makeBank(mTopL_[i], "wheel_path_centre"); }
    link.makeBank(mSlapL_, "wheel_path_outer"); wheel.makeBank(mSlapW_, "rim_radial");
    link.makeBank(mRub_, "guide_tooth_tip");
    hull.makeBank(mHull_, "drive");
    hull.makeBank(mHt90Hull_[0], "drive", RHO_C * 0.5);
    hull.makeBank(mHt90Hull_[1], "drive", RHO_C * 0.5);
    for (int q = 0; q < 3; ++q) {
        wheel.makeBank(mGrpW_[q], "rim_radial");
        link.makeBank(mGrpLc_[q], "wheel_path_centre");
        link.makeBank(mGrpLo_[q], "wheel_path_outer");
    }
    maxTravel_ = 0;
}

void TrackSide::reset() {
    // full state reset keeps the parameters (re-init is needed for new params)
    for (Stream* st : {&sSprocket_, &sIdler_, &sTouch_}) { st->force.reset(); st->hf.reset(); }
    for (auto& st : sWheel_) { st.force.reset(); st.hf.reset(); }
    for (auto& st : sTop_) { st.force.reset(); st.hf.reset(); }
    for (ModalBank* b : {&mSprLink_, &mSprTooth_, &mIdlLink_, &mIdlRim_, &mTouch_, &mSlapL_, &mSlapW_, &mRub_, &mHull_})
        b->reset();
    for (int i = 0; i < 8; ++i) { mWheelW_[i].reset(); mWheelL_[i].reset(); mBumpArm_[i].reset(); mBumpHull_[i].reset(); mHit_[i].reset(); hit_[i].reset(); slideAmp_[i] = 0; }
    end0_[0] = end0_[1] = 0;
    for (int i = 0; i < 6; ++i) { mTopW_[i].reset(); mTopL_[i].reset(); }
    mHt90Hull_[0].reset(); mHt90Hull_[1].reset();
}

std::array<double, 3> TrackSide::sourcePosition(int s) const {
    // common vehicle frame (tank_common/vehicle_frame.yaml): Y = 0 at the hull centre line,
    // left track centre +gap/2 = +1.411, right -1.411 (2026-12-17 T6; was 0 / -gap, the old
    // "left track = 0" frame). Same as tsound/render.py (G.track_y_left).
    double y = side_ == 0 ? 0.5 * gap_ : -0.5 * gap_;
    double x = 0, z = 0;
    const auto& X = stationsX_;
    if (s == Sprocket) { x = sprX_; z = sprZ_; }
    else if (s == Idler) { x = idlX_; z = idlZ_; }
    else if (s == Touchdown) { x = X[0] + tdDx_; z = tdZ_; }
    else if (s >= Wheel1 && s <= Wheel8) { x = X[s - Wheel1]; z = botZ_; }
    else if (s >= Top2 && s <= Top7) { x = X[s - Top2 + 1]; z = topZ_; }
    else if (s == Slap) { x = X[slapStation_]; z = topZ_; }
    else if (s == Rub) { x = X[3]; z = rubZ_; }
    else if (s == Scrape) { x = X[0] + tdDx_; z = 0.0; }
    else if (s == Grains) { x = X[grainsStation_]; z = 0.0; }
    else if (s == Suction) { x = X[7] - 0.3; z = 0.05; }
    else if (s == Hull) { x = hullX_; z = hullZ_; }
    else if (s >= BumpStop1 && s <= BumpStop8) { x = X[s - BumpStop1]; z = bumpZ_; }
    else if (s == Ht90Front) { x = X[0]; z = ht90Z_; }
    else if (s == Ht90Rear) { x = X[7]; z = ht90Z_; }
    else if (s == WheelsFront) { x = (X[0] + X[1] + X[2]) / 3; z = 0.6; }
    else if (s == WheelsMid) { x = (X[3] + X[4] + X[5]) / 3; z = 0.6; }
    else if (s == WheelsRear) { x = (X[6] + X[7]) / 2; z = 0.6; }
    return {x, y, z};
}

// ------------------------------------------------------------------ process
void TrackSide::place(Stream& st, double t, long long k, double vi) {
    t += st.jt * FS * rng_.normal();
    double av = std::fabs(vi);
    if (av < 0.05) return;
    long long km = ((k % nLinks_) + nLinks_) % nLinks_;
    double g = st.amp * (1 + 0.12 * rng_.normal()) * (st.wear ? wear_[size_t(km)] : 1.0);
    int pi = st.bank->pickIndex(av);
    const auto& p = st.bank->pulses[pi];
    double tt = t + LATENCY;
    st.force.add(p.data(), p.size(), tt, g);
    if (st.hfLevel > 0) {
        const auto& gr = hfGrains_[rng_.integers(8)];
        st.hf.add(gr.data(), gr.size(), tt, st.hfLevel * g * st.bank->peak[pi]);
    }
}

void TrackSide::eventsAt(Stream& st, double sOld, double sNew, int i, const double* v, int) {
    if (sNew > sOld) {
        for (;;) {
            double target = st.offset + double(st.k) * pitch_;
            if (target > sNew) break;
            double t = (i - 1) + (target - sOld) / (sNew - sOld);
            place(st, t, st.k, v[i]);
            ++st.k;
        }
    } else if (sNew < sOld) {
        for (;;) {
            double target = st.offset + double(st.k - 1) * pitch_;
            if (target <= sNew) break;
            double t = (i - 1) + (sOld - target) / (sOld - sNew);
            place(st, t, st.k - 1, v[i]);
            --st.k;
        }
    }
}

void TrackSide::damper(Station& S, int q, int i, std::array<double, BLOCK>* flow) {
    int k = (q == 0) ? 0 : 1;
    flow[k][i] += S.flowFilt.tick(rng_.normal()) * std::pow(std::fabs(S.yd), 1.5) * 0.05 * dampFlowGain_;
    // knock at a reversal of the damper velocity, evaluated 48 samples later
    S.ydHist[S.histPos] = S.yd;
    double ydm48 = S.ydHist[(S.histPos - 48) & 127], ydm47 = S.ydHist[(S.histPos - 47) & 127];
    double ydm96 = S.ydHist[(S.histPos - 96) & 127];
    auto sgn = [](double x) { return (x > 0) - (x < 0); };
    if (sgn(ydm48) != sgn(ydm47)) {
        double a = std::fabs((S.yd - ydm96) * FS / 96);
        if (a > 2.0) {
            const auto& p = bKnock_.pick(std::min(a * 0.01, 1.0));
            S.knock.add(p.data(), p.size(), double(i - 48 + LATENCY), 1.0);
        }
    }
    S.histPos = (S.histPos + 1) & 127;
}

void TrackSide::slides(const Suspension& u, int n) {
    // under the wheels; the bands of the ground, a little uneven as the grousers tear loose
    std::array<double, 8> to{}, from{};
    for (int i = 0; i < 8; ++i) {
        const double a = u.jump ? 0.0 : slidePa_[ground_] * std::sqrt(std::max(u.load[i] * u.slide[i], 0.0));
        static const int grpOf[8] = {0, 0, 0, 1, 1, 1, 2, 2};
        const size_t k = size_t(grouped_ ? grpOf[i] : i);
        to[k] += a * a; from[k] += slideAmp_[i] * slideAmp_[i];
        slideAmp_[i] = a;
    }
    for (int k = 0; k < (grouped_ ? 3 : 8); ++k) {
        const double a = std::sqrt(from[size_t(k)]), b = std::sqrt(to[size_t(k)]);
        if (a < 1e-5 && b < 1e-5) continue;
        double* o = outD_[(grouped_ ? WheelsFront : Wheel1) + k].data();
        for (int j = 0; j < n; ++j) {
            const double slow = slideSlow_[k].tick(slideRng_.normal()) * 19.5;    // about unit rms
            o[j] += slideFilt_[ground_][k].tick(slideRng_.normal()) * (a + (b - a) * (j + 1) / n) * std::fabs(1 + 0.4 * slow);
        }
    }
    // blows: two links lie under a wheel, and one after the other comes down
    for (int i = 0; i < 10; ++i) {
        if (!(u.hit[i] > 0) || u.jump) continue;
        const auto& p = bGround_[ground_].pick(u.hit[i] / sinFront_);
        for (int q = 0; q < 2; ++q) {
            const double t = LATENCY * slideRng_.uniform(0.5, 1.5), g = slideRng_.uniform(0.5, 1.0);
            if (i < 8) hit_[i].add(p.data(), p.size(), t, g);
            else {
                (i == 8 ? sTouch_ : sIdler_).force.add(p.data(), p.size(), t, g);
                if (i == 8) sSprocket_.force.add(p.data(), p.size(), t, 0.5 * g);     // it hangs on the sprocket
            }
        }
    }
}

void TrackSide::process(const TrackInput& in, int n, float* const* out) {
    ScopedNoDenormals ftz_;
    if (n > BLOCK) throw std::runtime_error("TrackSide::process: n > BLOCK");
    const double* v = in.speed;
    const int g = ground_;
    const double kmh30 = 30.0 / 3.6;
    sSprocket_.amp = cushion_[g];
    sIdler_.amp = cushion_[g] * idlerGain_;
    sTouch_.bank = &bGround_[g];
    sTouch_.hfLevel = (g == int(Ground::Concrete)) ? 1e-6 * radNorm_ : 0.0;
    for (auto& o : outD_) std::fill(o.begin(), o.begin() + n, 0.0);
    double* rubIn = acc_.data();
    double rate0[8] = {}, stop1[8] = {};
    sTouch_.amp = 1.0;
    for (int q = 0; q < 8; ++q) {
        Station& S = st_[q];
        S.contact = 1.0;
        if (in.suspension) {
            const Suspension& U = *in.suspension;
            if (U.jump || !followed_) { S.rPrev = U.rise[q]; S.yd = U.rate[q]; S.stop0 = U.stopForce[q]; S.ydHist.fill(S.yd); }
            rate0[q] = S.yd;
            stop1[q] = U.stopForce[q];
            // a knock over a joint does not grow with the load on the wheel, but is not there in the air
            S.contact = std::clamp(U.load[q], 0.0, 1.0);
        }
        sWheel_[q].amp = WHEEL_AMP * S.contact;
    }
    if (in.suspension) sTouch_.amp = st_[0].contact;
    double slide = 0;                            // over all wheels, as vrel
    if (in.suspension) for (int q = 0; q < 8; ++q) slide += in.suspension->load[q] * in.suspension->slide[q] / 8 / kmh30;
    std::array<double, BLOCK> flow[2];
    for (auto& f : flow) std::fill(f.begin(), f.begin() + n, 0.0);

    for (int i = 0; i < n; ++i) {
        const double sOld = s_, sNew = s_ + v[i] / FS;
        const double av = std::fabs(v[i]), vrel = av / kmh30;
        eventsAt(sSprocket_, sOld, sNew, i, v, n);
        eventsAt(sIdler_, sOld, sNew, i, v, n);
        // touchdown (and the scrape envelope at the raw touchdown times)
        {
            long long k0 = sTouch_.k;
            eventsAt(sTouch_, sOld, sNew, i, v, n);
            if (scrape_[g] > 0 && sTouch_.k != k0) {
                long long a = std::min(k0, sTouch_.k), b = std::max(k0, sTouch_.k);
                const std::vector<double>& grain = scrapeGrain_;
                for (long long k = a; k < b; ++k) {
                    double target = sTouch_.offset + double(k) * pitch_;
                    double t = (i - 1) + (target - sOld) / (sNew - sOld);
                    scrapeEnv_.add(grain.data(), grain.size(), t + LATENCY, 1.0);
                }
            }
        }
        for (auto& st : sWheel_) eventsAt(st, sOld, sNew, i, v, n);
        for (auto& st : sTop_) eventsAt(st, sOld, sNew, i, v, n);
        // suction: link lifting off behind the last wheel
        if (suction_[g] > 0) {
            for (;;) {
                double target = liftOffset_ + double(liftK_) * pitch_;
                if (!(sNew > sOld) || target > sNew) break;
                double t = (i - 1) + (target - sOld) / (sNew - sOld);
                const int L = int(0.06 * FS);
                suctionFilt_.reset();
                for (int q = 0; q < L; ++q) {
                    double tt = q / FS;
                    scratch_[q] = suctionFilt_.tick(rng_.normal()) * (tt / 0.01) * std::exp(-tt / 0.012);
                }
                double gain = suction_[g] * suctionPa_ * std::min(vrel, 1.5) * (1 + 0.12 * rng_.normal());
                suctionBuf_.add(scratch_.data(), size_t(L), t + LATENCY, gain);
                ++liftK_;
            }
        } else {
            liftK_ = (long long)std::floor((sNew - liftOffset_) / pitch_) + 1;
        }
        // top-run slaps: Poisson, rate ~ v^2
        {
            double lam = slapRate_ * (av / kmh30) * (av / kmh30) / FS;
            if (rng_.uniform() < lam) {
                double vi = 0.1 * av * rng_.rayleigh(1.0);
                const auto& p = bTop_.pick(std::max(vi * 10, 0.3));
                slapForce_.add(p.data(), p.size(), double(i + LATENCY), slapGain_ * (1.0 + 0.5 * rng_.uniform()));
            }
        }
        // gravel grains; those the sliding track throws up draw their own numbers
        if (grains_[g] > 0) {
            auto grain = [&](Rng& rng) {
                double fc = rng.uniform(1500, 7000);
                int L = int(FS * rng.uniform(0.002, 0.008));
                double ry = rng.rayleigh(1.0);
                for (int q = 0; q < L; ++q) {
                    double tt = q / FS;
                    scratch_[q] = std::sin(2 * PI * fc * tt) * std::exp(-tt * fc / 60) * ry;
                }
                grainsBuf_.add(scratch_.data(), size_t(L), double(i + LATENCY), grainPa_ * grains_[g]);
            };
            const double often = grains_[g] * 900 / FS;
            if (rng_.uniform() < often * vrel) grain(rng_);
            if (slide > 0 && slideRng_.uniform() < often * slide) grain(slideRng_);
        }
        // guide tooth rub (instantaneous, no latency needed for noise)
        {
            double c = std::cos(2 * PI * sNew / pitch_);
            rubIn[i] = rubFilt_.tick(rng_.normal()) * vrel * rubForce_ * (0.6 + 0.4 * c * c);
        }
        // scrape noise carrier (envelope read after the loop)
        g_[i] = scrapeFilt_.tick(rng_.normal()) * scrape_[g] * vrel * scrapePa_;
        // bump stations
        for (int q = 0; q < 8; ++q) {
            Station& S = st_[q];
            if (in.suspension) {             // the travel is known: only the shock absorber is left to do
                if (S.hasDamper) {
                    // cubic between the ends of the block
                    const double T = n / FS, u = (i + 1.0) / n, y0 = S.rPrev, y1 = in.suspension->rise[q];
                    const double m0 = rate0[q] * T, m1 = in.suspension->rate[q] * T;
                    S.y = y0 + u * (m0 + u * (3 * (y1 - y0) - 2 * m0 - m1 + u * (2 * (y0 - y1) + m0 + m1)));
                    S.yd = (m0 + u * (2 * (3 * (y1 - y0) - 2 * m0 - m1) + 3 * u * (2 * (y0 - y1) + m0 + m1))) / T;
                    damper(S, q, i, flow);
                }
                continue;
            }
            const double r = in.road[q] ? in.road[q][i] : 0.0;
            if (!in.road[q] && S.y == 0 && S.yd == 0 && S.rPrev == 0) {
                S.ydHist[S.histPos] = 0; S.histPos = (S.histPos + 1) & 127; continue;
            }
            const double rd = (r - S.rPrev) * FS;
            S.rPrev = r;
            const double ft = kT3_ * (S.y - r) + cT_ * (S.yd - rd);
            const double fd = (S.c - cT_) * S.yd;
            const double ydd = (-ks_ * S.y - ft - fd) / mSt_;
            S.yd += ydd / FS;
            S.y += S.yd / FS;
            if (S.y > stop_) {
                if (!S.inStop && S.yd > 0) {
                    int pi = bStrike_.pickIndex(S.yd);
                    const auto& p = bStrike_.pulses[pi];
                    S.strike.add(p.data(), p.size(), double(i + LATENCY), 1.0);
                    const auto& h = strikeHfTables_[q % 8][pi];
                    S.strikeHf.add(h.data(), h.size(), double(i + LATENCY), 2e-6 * radNorm_ / 50);
                }
                S.y = stop_; S.yd = -0.4 * S.yd; S.inStop = true;
            } else if (S.y < stop_ - 0.005) {
                S.inStop = false;
            }
            if (S.y > maxTravel_) maxTravel_ = S.y;
            if (S.hasDamper) damper(S, q, i, flow);
        }
        s_ = sNew;
    }
    if (in.suspension) for (int q = 0; q < 8; ++q) { st_[q].rPrev = in.suspension->rise[q]; st_[q].yd = in.suspension->rate[q]; }
    followed_ = in.suspension != nullptr;

    // ---- forces -> modes -> outputs
    double* f = f_.data();
    for (auto& h : hullF_) h.fill(0.0);
    if (in.suspension) {
        const Suspension& u = *in.suspension;
        slides(u, n);
        for (int q = 0; q < 8; ++q) for (int j = 0; j < n; ++j) hullF_[size_t(q)][size_t(j)] = st_[q].stop0 + (stop1[q] - st_[q].stop0) * (j + 1) / n;
        for (int e = 0; e < 2; ++e) {
            if (u.jump) end0_[e] = u.endForce[e];
            for (int j = 0; j < n; ++j) hullF_[size_t(8 + e)][size_t(j)] = end0_[e] + (u.endForce[e] - end0_[e]) * (j + 1) / n;
            end0_[e] = u.endForce[e];
        }
        for (int q = 0; q < 8; ++q) {
            hit_[q].read(f, n);
            mHit_[q].process(f, outD_[grouped_ ? int(WheelsFront) + (q < 3 ? 0 : q < 6 ? 1 : 2) : int(Wheel1) + q].data(), n);
        }
    }
    // sprocket
    sSprocket_.force.read(f, n);
    std::copy(f, f + n, sprocketF_.begin());
    mSprLink_.process(f, outD_[Sprocket].data(), n);
    mSprTooth_.process(f, outD_[Sprocket].data(), n);
    sSprocket_.hf.read(outD_[Sprocket].data(), n, true);
    // idler
    sIdler_.force.read(f, n);
    mIdlLink_.process(f, outD_[Idler].data(), n);
    mIdlRim_.process(f, outD_[Idler].data(), n);
    sIdler_.hf.read(outD_[Idler].data(), n, true);
    // touchdown
    sTouch_.force.read(f, n);
    mTouch_.process(f, outD_[Touchdown].data(), n);
    sTouch_.hf.read(outD_[Touchdown].data(), n, true);
    // wheels (bottom run) + hull force
    std::array<double, BLOCK> hullF{};
    if (!grouped_) {
        for (int i = 0; i < 8; ++i) {
            sWheel_[i].force.read(f, n);
            for (int j = 0; j < n; ++j) hullF[j] += f[j];
            std::copy(f, f + n, stationF_[size_t(i)].begin());
            mWheelW_[i].process(f, outD_[Wheel1 + i].data(), n);
            mWheelL_[i].process(f, outD_[Wheel1 + i].data(), n);
        }
        for (int i = 0; i < 6; ++i) {
            sTop_[i].force.read(f, n);
            for (int j = 0; j < n; ++j) stationF_[size_t(i) + 1][size_t(j)] += f[j];
            mTopW_[i].process(f, outD_[Top2 + i].data(), n);
            mTopL_[i].process(f, outD_[Top2 + i].data(), n);
        }
    } else {
        static const int grpOf[8] = {0, 0, 0, 1, 1, 1, 2, 2};
        std::array<std::array<double, BLOCK>, 3> fw{}, fc{}, fo{};
        for (int i = 0; i < 8; ++i) {
            sWheel_[i].force.read(f, n);
            std::copy(f, f + n, stationF_[size_t(i)].begin());
            auto& L = (i % 2) ? fo[grpOf[i]] : fc[grpOf[i]];
            for (int j = 0; j < n; ++j) { hullF[j] += f[j]; fw[grpOf[i]][j] += f[j]; L[j] += f[j]; }
        }
        for (int i = 0; i < 6; ++i) {
            sTop_[i].force.read(f, n);
            for (int j = 0; j < n; ++j) stationF_[size_t(i) + 1][size_t(j)] += f[j];
            int q = grpOf[i + 1];
            for (int j = 0; j < n; ++j) { fw[q][j] += f[j]; fc[q][j] += f[j]; }
        }
        for (int q = 0; q < 3; ++q) {
            mGrpW_[q].process(fw[q].data(), outD_[WheelsFront + q].data(), n);
            mGrpLc_[q].process(fc[q].data(), outD_[WheelsFront + q].data(), n);
            mGrpLo_[q].process(fo[q].data(), outD_[WheelsFront + q].data(), n);
        }
    }
    slapForce_.read(f, n);
    mSlapL_.process(f, outD_[Slap].data(), n);
    mSlapW_.process(f, outD_[Slap].data(), n);
    mRub_.process(rubIn, outD_[Rub].data(), n);
    scrapeEnv_.read(f, n);
    for (int j = 0; j < n; ++j) outD_[Scrape][j] = f[j] * g_[j];
    grainsBuf_.read(outD_[Grains].data(), n);
    suctionBuf_.read(outD_[Suction].data(), n);
    for (int j = 0; j < n; ++j) f[j] = hullLP_.tick(hullF[j]) * hullTr_;
    mHull_.process(f, outD_[Hull].data(), n);
    for (int q = 0; q < 8; ++q) {
        Station& S = st_[q];
        S.strike.read(f, n);
        if (in.suspension) {                 // rubber stop: the force itself, no metal contact
            for (int j = 0; j < n; ++j) f[j] += hullF_[size_t(q)][size_t(j)];
            S.stop0 = stop1[q];
        }
        mBumpArm_[q].process(f, outD_[BumpStop1 + q].data(), n);
        if (in.suspension && (q == 0 || q == 7)) for (int j = 0; j < n; ++j) f[j] += hullF_[q ? 9 : 8][size_t(j)];
        mBumpHull_[q].process(f, outD_[BumpStop1 + q].data(), n);    // scale 0.3 is in the bank
        S.strikeHf.read(outD_[BumpStop1 + q].data(), n, true);
        if (S.hasDamper) {
            int k = (q == 0) ? 0 : 1;
            S.knock.read(f, n);
            for (int j = 0; j < n; ++j) outD_[Ht90Front + k][j] += flow[k][j];
            mHt90Hull_[k].process(f, outD_[Ht90Front + k].data(), n);  // scale 0.5 is in the bank
        }
    }
    for (int s = 0; s < COUNT; ++s)
        if (out[s]) for (int j = 0; j < n; ++j) out[s][j] = float(trim_ * outD_[s][j]);   // trim: Python applies it at the emit
}

}  // namespace tanksnd
