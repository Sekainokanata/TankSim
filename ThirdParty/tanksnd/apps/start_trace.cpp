// Writes the crank speed of a start with the electric starter for the game:
//   tanksnd_start_trace data ../../UE/TankSim/Source/TankSim/Mechanism/EngineStart.h
// Run it again when engine_start.hpp / data/engine_start.json change.
#include <cmath>
#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "../src/start_run.hpp"

using namespace tanksnd;

int main(int argc, char** argv) try {
    if (argc != 3) { std::fprintf(stderr, "usage: tanksnd_start_trace <data> <EngineStart.h>\n"); return 2; }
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
