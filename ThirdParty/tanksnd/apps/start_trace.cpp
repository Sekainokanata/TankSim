// Writes the crank speed of a start with the electric starter for the game, and of the starts by hand:
//   tanksnd_start_trace data ../../UE/TankSim/Source/TankSim/Mechanism/EngineStart.h
//   tanksnd_start_trace data hand ../../UE/TankSim/Source/TankSim/Mechanism/EngineStartHand.h
// Run it again when engine_start.hpp / data/engine_start.json change.
#include <cmath>
#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "../src/hand_run.hpp"
#include "../src/start_run.hpp"

using namespace tanksnd;

namespace {

template <class T> void table(std::FILE* o, const char* indent, const T& x) {
    for (size_t i = 0; i < x.size(); ++i) std::fprintf(o, "%s%s%.1ff", i ? "," : "", i % 16 ? " " : indent, x[i]);
}

int hand(const EngineStartParams& p, const char* path) {
    HandRun run;
    run.init(p);
    EngineFrame f;
    std::vector<double> handle;                             // every 0.5 s
    run.crank();
    const int blocks = 60 * FS / BLOCK;
    for (int k = 0; k <= blocks; ++k) {
        if (k * BLOCK / FS >= handle.size() * 0.5) handle.push_back(run.handleRpm());
        run.process(f);
    }
    constexpr int COUNT = 451;                              // 9 s
    const int step = int(FS / 50);
    std::vector<std::vector<double>> rpm(HandRun::LEVELS);
    std::vector<double> release(HandRun::LEVELS, -1);
    int first = -1;
    for (int l = 0; l < HandRun::LEVELS; ++l) {
        HandRun r;
        r.init(p);
        r.crank();
        while (r.handleRpm() < (l + 1) * HandRun::STEP_RPM - 0.01 * (l + 1) && r.handleRpm() < 67.7) r.process(f);
        if (HandRun::level(r.handleRpm()) != l && l < HandRun::LEVELS - 1) return 1;
        r.lever(l);
        for (int n = 0; int(rpm[size_t(l)].size()) < COUNT;) {
            r.process(f);
            if (release[size_t(l)] < 0 && r.released()) { release[size_t(l)] = r.time(); if (first < 0) first = l; }
            for (int k = 0; k < BLOCK; ++k, ++n) if (n % step == 0 && int(rpm[size_t(l)].size()) < COUNT) rpm[size_t(l)].push_back(f.rpm[size_t(k)]);
        }
    }
    std::FILE* o = std::fopen(path, "wb");
    if (!o) return 1;
    std::fprintf(o, "// A start by hand with the inertia starter, cold engine: two men turn the crank at the rear plate, then the lever.\n"
                    "// Written by ThirdParty/tanksnd/apps/start_trace.cpp; the sound runs the same start (hand_run.hpp). Do not edit.\n\n"
                    "#pragma once\n\nnamespace TigerDrive\n{\n\tnamespace EngineStartHand\n\t{\n"
                    "\t\t// while they turn the crank: its speed (rpm) every HandleStep, from standstill; the flywheel turns %.0f times as fast\n"
                    "\t\tconstexpr int HandleCount = %d;\n\t\tconstexpr double HandleStep = 0.5;         // s\n"
                    "\t\tconstexpr double HandleRun = %.1f;          // s; when they let go it falls as exp(-t / HandleRun)\n"
                    "\t\tconstexpr float Handle[HandleCount] = {", p.siUp, int(handle.size()), p.siLoss);
    table(o, "\n\t\t\t", handle);
    std::fprintf(o, "};\n\n\t\t// from the lever on: the engine's crank (rpm) every Step, for the speed the hand crank had;\n"
                    "\t\t// the level is round(speed / LevelStep) - 1, within 0 and Levels - 1. The engine starts from level %d on\n"
                    "\t\tconstexpr int Levels = %d;\n\t\tconstexpr double LevelStep = %.1f;         // rpm of the hand crank\n"
                    "\t\tconstexpr int FirstLevel = %d;\n\t\tconstexpr int Count = %d;\n\t\tconstexpr double Step = 0.02;              // s\n"
                    "\t\t// the lever is let go, the engine runs by itself; -1: the flywheel is empty before, crank again\n"
                    "\t\tconstexpr float Release[Levels] = {", first, HandRun::LEVELS, HandRun::STEP_RPM, first, COUNT);
    for (int l = 0; l < HandRun::LEVELS; ++l) std::fprintf(o, "%s%.3ff", l % 14 ? ", " : l ? ",\n\t\t\t" : "\n\t\t\t", release[size_t(l)]);
    std::fprintf(o, "};\n\t\tconstexpr float Rpm[Levels][Count] = {");
    for (int l = 0; l < HandRun::LEVELS; ++l) { std::fprintf(o, "%s\n\t\t\t{", l ? "," : ""); table(o, "\n\t\t\t", rpm[size_t(l)]); std::fprintf(o, "}"); }
    std::fprintf(o, "};\n\t}\n}\n");
    std::fclose(o);
    std::printf("hand crank %.1f rpm after 15 s, %.1f after 30 s, %.1f after 45 s, %.1f after 60 s\n", handle[30], handle[60], handle[90], handle[120]);
    for (int l = std::max(first - 2, 0); l < HandRun::LEVELS; l += 3)
        std::printf("lever at %.1f rpm: %s %.2f s\n", (l + 1) * HandRun::STEP_RPM, release[size_t(l)] < 0 ? "does not start" : "lever let go after", release[size_t(l)]);
    return 0;
}

}  // namespace

int main(int argc, char** argv) try {
    if (argc == 4 && std::string(argv[2]) == "hand") {
        EngineStartParams q;
        q.load(Json::load(std::string(argv[1]) + "/engine_start.json"));
        return hand(q, argv[3]);
    }
    if (argc != 3) { std::fprintf(stderr, "usage: tanksnd_start_trace <data> [hand] <header>\n"); return 2; }
    EngineStartParams p;
    p.load(Json::load(std::string(argv[1]) + "/engine_start.json"));
    StartRun run;
    run.begin(p);
    EngineFrame f;
    std::vector<double> rpm;
    double release = -1, settled = 0;
    while (run.time() < 6) {
        run.process(f);
        if (release < 0 && run.released()) release = run.time();
        for (int k = 0; k < BLOCK; ++k) rpm.push_back(f.rpm[size_t(k)]);
    }
    const int step = int(FS / 100);
    const int count = 401;                                  // 4 s
    for (int i = 0; i < count; ++i) if (std::fabs(rpm[size_t(i * step)] - p.idleRpm) > 120) settled = i * 0.01;
    std::FILE* o = std::fopen(argv[2], "wb");
    if (!o) return 1;
    std::fprintf(o, "// Crank speed after the starter's button, cold engine, electric starter. Written by\n"
                    "// ThirdParty/tanksnd/apps/start_trace.cpp; the sound runs the same start (start_run.hpp). Do not edit.\n\n"
                    "#pragma once\n\nnamespace TigerDrive\n{\n\tnamespace EngineStart\n\t{\n"
                    "\t\tconstexpr int Count = %d;\n\t\tconstexpr double Step = 0.01;               // s\n"
                    "\t\tconstexpr double Release = %.3f;           // the starter is let go, the engine runs by itself\n"
                    "\t\tconstexpr float Rpm[Count] = {", count, release);
    for (int i = 0; i < count; ++i) std::fprintf(o, "%s%.1ff", i % 16 ? ", " : i ? ",\n\t\t\t" : "\n\t\t\t", rpm[size_t(i * step)]);
    std::fprintf(o, "};\n\t}\n}\n");
    std::fclose(o);
    std::printf("starter off after %.2f s, within 120 rpm of idling after %.2f s, %.0f rpm at the end\n", release, settled, rpm[size_t((count - 1) * step)]);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
}
