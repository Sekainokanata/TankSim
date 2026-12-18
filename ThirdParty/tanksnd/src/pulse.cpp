#include "tanksnd/pulse.hpp"
#include <algorithm>

namespace tanksnd {

const std::vector<double> SPEED_GRID = {0.3, 0.6, 1.0, 1.5, 2.2, 3.0, 4.0, 5.5, 7.0, 8.5, 10.0, 12.5};

static double besselI0(double x) {
    double s = 1, t = 1, y = x * x / 4;
    for (int k = 1; k < 200; ++k) { t *= y / (double(k) * k); s += t; if (t < 1e-17 * s) break; }
    return s;
}

static std::vector<double> firwinKaiser(int numtaps, double cutoff, double beta) {
    // scipy.signal.firwin(numtaps, cutoff, window=('kaiser', beta)), cutoff relative to Nyquist
    std::vector<double> h(numtaps);
    double alpha = 0.5 * (numtaps - 1);
    for (int i = 0; i < numtaps; ++i) {
        double m = i - alpha;
        double x = cutoff * m;
        double sinc = (x == 0) ? 1.0 : std::sin(PI * x) / (PI * x);
        double r = (numtaps > 1) ? 2.0 * i / (numtaps - 1) - 1.0 : 0.0;
        double w = besselI0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / besselI0(beta);
        h[i] = cutoff * sinc * w;
    }
    double s = 0; for (double v : h) s += v;
    for (double& v : h) v /= s;
    return h;
}

static int outputLen(int lenH, int lenX, int up, int down) {
    int inLen = (lenX - 1) * up + lenH;
    return (inLen - 1) / down + 1;   // ceil((inLen)/down) for upfirdn = ((inLen-1)//down)+1
}

std::vector<double> resampleDown(const std::vector<double>& x, int down) {
    const int up = 1;
    int nIn = int(x.size());
    int nOut = nIn * up;
    nOut = nOut / down + (nOut % down ? 1 : 0);
    int halfLen = 10 * down;
    std::vector<double> h = firwinKaiser(2 * halfLen + 1, 1.0 / down, 5.0);
    int nPre = down - halfLen % down;
    int nPost = 0;
    int nPreRemove = (halfLen + nPre) / down;
    while (outputLen(int(h.size()) + nPre + nPost, nIn, up, down) < nOut + nPreRemove) ++nPost;
    std::vector<double> hp(nPre, 0.0);
    hp.insert(hp.end(), h.begin(), h.end());
    hp.insert(hp.end(), nPost, 0.0);
    std::vector<double> y(nOut);
    const int L = int(hp.size());
    for (int o = 0; o < nOut; ++o) {
        int m = (o + nPreRemove) * down;            // index in the full convolution
        double acc = 0;
        int j0 = std::max(0, m - (nIn - 1)), j1 = std::min(L - 1, m);
        for (int j = j0; j <= j1; ++j) acc += hp[j] * x[m - j];
        y[o] = acc;
    }
    return y;
}

std::vector<double> hcPulse(double m, double k, double n, double e, double vIn,
                            double fs, int over, double tMax) {
    if (vIn <= 1e-6) return {0.0};
    const double dt = 1.0 / (fs * over);
    const double a = 1.5 * (1.0 - e) / vIn;
    auto acc = [&](double d, double dd, double& f) {
        if (d <= 0) { f = 0; return 0.0; }
        f = k * std::pow(d, n) * (1.0 + a * dd);
        f = std::max(f, 0.0);
        return -f / m;
    };
    double d = 0, dd = vIn, f, tmp;
    std::vector<double> out;
    int steps = int(tMax / dt);
    for (int s = 0; s < steps; ++s) {
        double a1 = acc(d, dd, f);
        double a2 = acc(d + 0.5 * dt * dd, dd + 0.5 * dt * a1, tmp);
        double a3 = acc(d + 0.5 * dt * (dd + 0.5 * dt * a1), dd + 0.5 * dt * a2, tmp);
        double a4 = acc(d + dt * (dd + 0.5 * dt * a2), dd + dt * a3, tmp);
        d += dt * (dd + dt / 6 * (a1 + a2 + a3));
        dd += dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4);
        out.push_back(f);
        if (d <= 0 && out.size() > 4) break;
    }
    out.insert(out.end(), size_t(4 * over), 0.0);
    return resampleDown(out, over);
}

std::vector<double> dipPulse(double v, double m, double ks, double kt, double zetaT,
                             double depth, double length, double fs, int over) {
    if (v <= 1e-6) return {0.0};
    const double T = length / v;
    const double dt = 1.0 / (fs * over);
    const double c = 2 * zetaT * std::sqrt(kt * m);
    int nT = int(T / dt) + 1;
    int tail = int(0.06 / dt);
    int N = nT + tail;
    std::vector<double> r(N), rd(N), f(N);
    const double edge = 0.2;
    for (int i = 0; i < N; ++i) {
        double t = i * dt;
        double u = std::min(std::max(t / T, 0.0), 1.0);
        double ri;
        if (u < edge) ri = -depth * 0.5 * (1 - std::cos(PI * u / edge));
        else if (u > 1 - edge) ri = -depth * 0.5 * (1 - std::cos(PI * (1 - u) / edge));
        else ri = -depth;
        if (t > T) ri = 0.0;
        r[i] = ri;
    }
    for (int i = 0; i < N; ++i) {      // numpy.gradient
        if (N < 2) { rd[i] = 0; continue; }
        if (i == 0) rd[i] = (r[1] - r[0]) / dt;
        else if (i == N - 1) rd[i] = (r[N - 1] - r[N - 2]) / dt;
        else rd[i] = (r[i + 1] - r[i - 1]) / (2 * dt);
    }
    double y = 0, yd = 0;
    for (int i = 0; i < N; ++i) {
        double ft = kt * (y - r[i]) + c * (yd - rd[i]);
        double ydd = (-ks * y - ft) / m;
        yd += ydd * dt;
        y += yd * dt;
        f[i] = -ft;
    }
    return resampleDown(f, over);
}

}  // namespace tanksnd
