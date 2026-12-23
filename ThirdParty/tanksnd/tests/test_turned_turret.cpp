// The turned turret inside (turned_turret.hpp) against isound.paths.Interior.H_int: what the driver's
// ears get at the new place less what they get at 0 degrees (tests/ref/turned_turret.f32,
// tools/bake_turned_turret.py --check).
#include <cmath>
#include <complex>
#include <fstream>

#include "check.hpp"
#include "tanksnd/fft.hpp"
#include "tanksnd/turned_turret.hpp"

using namespace tanksnd;

int main() {
    TurnedTurretData D;
    D.load(TANKSND_ROOT "/data");
    std::vector<float> ref(3 * 2 * 24000);
    std::ifstream f(TANKSND_ROOT "/tests/ref/turned_turret.f32", std::ios::binary);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 4));
    CHECK(size_t(f.gcount()) == ref.size() * 4, "reference");

    std::vector<int> of;                         // a point per source of the data
    std::vector<std::string> names;
    for (size_t t = 0; t < D.tracks.size(); ++t) for (auto& s : D.tracks[t].sources) { of.push_back(int(t)); names.push_back(s); }
    auto point = [&](const std::string& n) { for (size_t i = 0; i < names.size(); ++i) if (names[i] == n) return int(i); return -1; };

    const int L = 32768, blocks = 94;
    RealFft fft(L);
    const struct { const char* source; double deg; } cases[3] = {{"mg_coax_receiver", 95}, {"traverse_gearbox", -140}, {"gun_case", 180}};
    const double bands[][2] = {{40, 90}, {90, 180}, {180, 355}, {355, 710}, {710, 2000}, {2000, 8000}};
    for (int c = 0; c < 3; ++c) {
        TurnedTurret T;
        T.init(D, of);
        T.setState("closed");
        T.setAngle(cases[c].deg * PI / 180);
        std::vector<float> out[2];
        for (int b = 0; b < blocks; ++b) {
            float x[BLOCK] = {}, l[BLOCK] = {}, r[BLOCK] = {};
            if (b == 1) x[0] = 1;                // the turret has turned by then
            T.add(point(cases[c].source), x, 1.f);
            T.render(l, r);
            if (b) { out[0].insert(out[0].end(), l, l + BLOCK); out[1].insert(out[1].end(), r, r + BLOCK); }
        }
        std::vector<std::complex<double>> A(L / 2 + 1), B(L / 2 + 1);
        for (int e = 0; e < 2; ++e) {
            std::vector<double> a(L), b(L);
            for (size_t k = 0; k < 23000; ++k) { a[k] = out[e][k]; b[k] = ref[size_t(c * 2 + e) * 24000 + k]; }
            fft.forward(a.data(), A.data());
            fft.forward(b.data(), B.data());
            for (auto& w : bands) {
                double want = 0, off = 0;
                for (int k = int(w[0] / FS * L); k < int(w[1] / FS * L); ++k) { want += std::norm(B[size_t(k)]); off += std::norm(A[size_t(k)] - B[size_t(k)]); }
                const double db = 10 * std::log10(off / want);
                std::printf("%s %.0f deg, ear %d, %4.0f-%4.0f Hz: error %.1f dB under the change\n", cases[c].source, cases[c].deg, e, w[0], w[1], -db);
                CHECK(db < -8, "%s %d %.0f", cases[c].source, e, w[0]);
            }
        }
    }
    {   // forward: nothing at all; and turning slowly makes no steps
        TurnedTurret T;
        T.init(D, of);
        double most = 0, jump = 0, last = 0, level = 0;
        const int p = point("traverse_gearbox");
        for (int b = 0; b < 400; ++b) {
            float x[BLOCK], l[BLOCK] = {}, r[BLOCK] = {};
            for (int k = 0; k < BLOCK; ++k) x[k] = float(std::sin(2 * PI * 800 * (b * BLOCK + k) / FS));
            const bool turning = b >= 100;
            T.setAngle(turning ? (b - 100) * BLOCK / FS * 24 * PI / 180 : 0);
            T.add(p, x, 1.f);
            T.render(l, r);
            for (int k = 0; k < BLOCK; ++k) {
                if (!turning) most = std::max(most, double(std::fabs(l[k])));
                else { level = std::max(level, double(std::fabs(l[k]))); jump = std::max(jump, std::fabs(l[k] - last)); }
                last = l[k];
            }
        }
        CHECK(most == 0, "forward %g", most);
        CHECK(jump < level * 2 * PI * 800 / FS * 1.3 && level > 0.05, "steps %g of %g", jump, level);
    }
    return finish("test_turned_turret");
}
