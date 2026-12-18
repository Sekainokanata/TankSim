// WAV writing and the listening stand-in used only by the offline renderer.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>
#include "tanksnd/dsp.hpp"

namespace app {

inline void writeWav16(const std::string& path, const std::vector<float>& inter, int ch, double gain, int fs = 48000) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) { std::perror(path.c_str()); return; }
    uint32_t n = uint32_t(inter.size());
    uint32_t dataBytes = n * 2;
    auto w32 = [&](uint32_t v) { std::fwrite(&v, 4, 1, f); };
    auto w16 = [&](uint16_t v) { std::fwrite(&v, 2, 1, f); };
    std::fwrite("RIFF", 1, 4, f); w32(36 + dataBytes); std::fwrite("WAVEfmt ", 1, 8, f);
    w32(16); w16(1); w16(uint16_t(ch)); w32(uint32_t(fs)); w32(uint32_t(fs * ch * 2)); w16(uint16_t(ch * 2)); w16(16);
    std::fwrite("data", 1, 4, f); w32(dataBytes);
    for (float x : inter) {
        double y = x * gain * 32767.0;
        y = y > 32767 ? 32767 : y < -32768 ? -32768 : y;
        int16_t s = int16_t(std::lrint(y));
        std::fwrite(&s, 2, 1, f);
    }
    std::fclose(f);
}

inline void writeRaw(const std::string& path, const std::vector<float>& x) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) { std::perror(path.c_str()); return; }
    std::fwrite(x.data(), sizeof(float), x.size(), f);
    std::fclose(f);
}

// One source -> stereo listener: fractional delay r/c, 1/r, optional one-pole
// low-pass and gain (far side), constant-power pan from the azimuth.
// Same as tank_track_sound render._emit (a listening stand-in, not for UE).
struct Emitter {
    std::vector<double> line;
    size_t pos = 0;
    double delay = 0, gain = 1, gl = 0, gr = 0;
    tanksnd::OnePoleLP lp;
    bool useLp = false;
    double lpGain = 1;
    void init(const double p[3], const double lx[3], bool farSide, double farLp, double farGain) {
        double dx = p[0] - lx[0], dy = p[1] - lx[1], dz = p[2] - lx[2];
        double r = std::sqrt(dx * dx + dy * dy + dz * dz);
        delay = r / tanksnd::C_AIR * tanksnd::FS;
        gain = 1.0 / r;
        line.assign(size_t(delay) + 4, 0.0);
        pos = 0;
        useLp = farSide; lp.set(farLp); lpGain = farGain;
        double az = std::atan2(p[0] - lx[0], lx[1] - p[1]);
        double pan = 0.5 + 0.5 * std::sin(az);
        gl = std::cos(pan * tanksnd::PI / 2);
        gr = std::sin(pan * tanksnd::PI / 2);
    }
    // x: source signal; writes into interleaved stereo (accumulates)
    void run(const float* x, int n, float* stereo) {
        const size_t L = line.size();
        const size_t di = size_t(delay);
        const double fr = delay - double(di);
        for (int j = 0; j < n; ++j) {
            line[pos] = x[j];
            double a = line[(pos + L - di) % L], b = line[(pos + L - di - 1) % L];
            double s = ((1 - fr) * a + fr * b) * gain;
            if (useLp) s = lp.tick(s) * lpGain;
            stereo[2 * j] += float(s * gl);
            stereo[2 * j + 1] += float(s * gr);
            pos = (pos + 1) % L;
        }
    }
};

}  // namespace app
