// src/echo.hpp: the energy that flat ground returns against the integral, the noise carries that energy, a
// step in the ground answers from its direction at its time and hides what is behind it.
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "../src/echo.hpp"
#include "check.hpp"

using namespace tanksnd;

static std::unique_ptr<Echo> place(const std::function<double(double, double)>& height) {
    constexpr int n = 101; constexpr double step = 20, x0 = -1000;
    std::string t = R"({"step_m":20,"x0":-1000,"y0":-1000,"columns":101,"bands_hz":[31.5,63,126,252,504,1008,2016,4032,8064],)"
                    R"("returned":[0.5,0.5,0.5,0.5,0.5,0.5,0.5,0.5,0.5],"heights_dm":[)";
    for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) t += (i || j ? "," : "") + std::to_string(int(10 * height(x0 + i * step, x0 + j * step)));
    auto e = std::make_unique<Echo>();
    e->init(Json::parse(t + "]}"), 5);
    return e;
}
static double sum(const Echo::Answer& a, int band, int sector = -1, int from = 0, int to = Echo::Answer::RINGS) {
    double s = 0;
    for (int q = from; q < to; ++q) for (int k = 0; k < Echo::SECTORS; ++k) if (sector < 0 || k == sector) s += a.share[size_t(q)][size_t(k)][size_t(band)];
    return s;
}

int main() {
    auto a = std::make_unique<Echo::Answer>();
    const auto all = [](const double*) { return 1.0; };
    {
        auto flat = place([](double, double) { return 0.0; });
        const double at[3] = {0, 0, 20};
        flat->look(at, at, all, *a);
        // 0.5 * integral of 2 pi r dr cos^2 / (pi R^4), cos = 20 / R, from r = 15 m
        const double want = 0.5 * 400 / 2 / std::pow(15 * 15 + 400, 2), got = sum(*a, 0);
        REPORT("flat ground returns %.3g of the energy at 1 m, the integral %.3g", got, want);
        CHECK(std::fabs(10 * std::log10(got / want)) < 0.5, "energy of flat ground");

        Echo::Bands e{}; e[2] = 1e8; e[4] = 1e8; e[6] = 1e8;
        const double sent = 1e8 * (sum(*a, 2) + sum(*a, 4) + sum(*a, 6));
        std::array<std::array<float, BLOCK>, Echo::SECTORS> out;
        double heard = 0; int blocks = 0;
        for (int k = 0; k < 8; ++k) {                       // the mean of a random signal
            flat->add(*a, e, 1000);
            for (; flat->sounding(); ++blocks) {
                flat->process(out);
                for (auto& s : out) for (float v : s) heard += double(v) * v / FS / 8;
            }
        }
        REPORT("heard %+.2f dB of the energy sent back, silent after %.1f s", 10 * std::log10(heard / sent), blocks / 8.0 * BLOCK / FS);
        CHECK(std::fabs(10 * std::log10(heard / sent)) < 1.0, "energy of the noise");
    }
    {
        // 100 m up from x = 600 m on: the slope to the east answers, the plateau behind it is hidden
        auto step = place([](double x, double) { return x < 600 ? 0.0 : 100.0; });
        const double src[3] = {0, 0, 2};
        step->look(src, src, all, *a);
        int best = 0;
        for (int q = 10; q < Echo::Answer::RINGS; ++q) if (sum(*a, 1, 0, q, q + 1) > sum(*a, 1, 0, best, best + 1) || best == 0) best = q;
        double edge = 15; for (int q = 0; q < best; ++q) edge += std::max(8.0, 0.08 * edge);
        REPORT("a slope at 580-600 m to the east answers most from %.0f m", edge * 1.04);
        CHECK(edge < 640 && edge * 1.08 > 560, "place of the slope");
        const double ratio = sum(*a, 1, 0, best - 1, best + 2) / sum(*a, 1, 4, best - 1, best + 2);
        CHECK(ratio > 1000, "it answers from the east, not from the west (%.3g)", ratio);
        int behind = 0;                                      // the sector reaches 45 degrees to both sides
        for (double r = 15; r < 600 * std::sqrt(2.0) + 10; ++behind) r += std::max(8.0, 0.08 * r);
        CHECK(sum(*a, 1, 0, behind) == 0, "nothing from behind it (%.3g)", sum(*a, 1, 0, behind));
    }
    return finish("test_echo");
}
