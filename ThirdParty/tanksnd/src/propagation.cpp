// Port of tank_propagation_sound/tprop (atmos.py, ground.py, directivity.py,
// screen.py, render.py with ears=False). Line-by-line references in comments.
//
// Latency. Frame k (window over stream samples k*256 .. k*256+1023, centre
// k*256+512) needs: the retarded times of frames k+1 and k+2 (the per-sample
// delay is interpolated between frame centres), so the pose up to sample
// k*256+1024; and the screening of frame 4*ceil(k/4) (computed every 4th frame
// and interpolated, as in Python), so the pose up to k*256+1280. Output sample
// m is complete when every frame with k*256 <= m+128 has run. With poses
// given at the end of each block (stream sample S), output m = S-1-L is
// complete for any block size when L >= 1408 (1280 would do for blocks that are
// multiples of 256).
#include "tanksnd/propagation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "tanksnd/dsp.hpp"

namespace tanksnd {
namespace prop { cplx reflectionQ(double f, double sinPsi, double R2, cplx beta, double c); }

// ================================================================ special functions
namespace {
constexpr int WN = 36;   // Weideman's N
struct Weideman {
    double L;
    double a[WN];        // p(Z) = sum_{n=0}^{N-1} a[n] Z^n
    Weideman() {
        // MATLAB cef.m (Weideman 1994): M = 2N, k = -M+1..M-1, theta = k pi / M,
        // t = L tan(theta/2), f = [0; exp(-t^2)(L^2 + t^2)], a = real(fft(fftshift(f)))/2M
        const int M = 2 * WN, M2 = 2 * M;
        L = std::sqrt(WN / std::sqrt(2.0));
        std::vector<double> f(M2, 0.0);
        for (int k = -M + 1; k <= M - 1; ++k) {
            double th = k * PI / M, t = L * std::tan(th / 2);
            f[size_t(k + M)] = std::exp(-t * t) * (L * L + t * t);   // f[0] = 0 (prepended)
        }
        std::vector<double> g(M2);
        for (int i = 0; i < M2; ++i) g[i] = f[size_t((i + M2 / 2) % M2)];   // fftshift (even length)
        for (int n = 1; n <= WN; ++n) {
            double re = 0;
            for (int p = 0; p < M2; ++p) re += g[p] * std::cos(2 * PI * double(n) * p / M2);
            a[n - 1] = re / M2;
        }
    }
};
const Weideman& weideman() { static const Weideman w; return w; }

cplx faddeevaUpper(cplx z) {
    const Weideman& W = weideman();
    const cplx iz(-z.imag(), z.real());
    const cplx d = W.L - iz, Z = (W.L + iz) / d;
    cplx p = W.a[WN - 1];
    for (int n = WN - 2; n >= 0; --n) p = p * Z + W.a[n];
    return 2.0 * p / (d * d) + (1.0 / std::sqrt(PI)) / d;
}
}  // namespace

cplx faddeeva(cplx z) {
    if (z.imag() >= 0) return faddeevaUpper(z);
    return 2.0 * std::exp(-z * z) - faddeevaUpper(-z);
}

double besselJ1(double x) {
    // Numerical Recipes bessj1 (rational approximations, |abs err| ~ 1e-8)
    const double ax = std::fabs(x);
    if (ax < 8.0) {
        const double y = x * x;
        const double a1 = x * (72362614232.0 + y * (-7895059235.0 + y * (242396853.1 + y * (-2972611.439
                          + y * (15704.48260 + y * (-30.16036606))))));
        const double a2 = 144725228442.0 + y * (2300535178.0 + y * (18583304.74 + y * (99447.43394
                          + y * (376.9991397 + y * 1.0))));
        return a1 / a2;
    }
    const double z = 8.0 / ax, y = z * z, xx = ax - 2.356194491;
    const double a1 = 1.0 + y * (0.183105e-2 + y * (-0.3516396496e-4 + y * (0.2457520174e-5 + y * (-0.240337019e-6))));
    const double a2 = 0.04687499995 + y * (-0.2002690873e-3 + y * (0.8449199096e-5 + y * (-0.88228987e-6 + y * 0.105787412e-6)));
    const double r = std::sqrt(0.636619772 / ax) * (std::cos(xx) * a1 - z * std::sin(xx) * a2);
    return x < 0 ? -r : r;
}

namespace prop {

// ================================================================ atmos.py
double soundSpeed(double tempC) { return 331.3 * std::sqrt(1.0 + tempC / 273.15); }

double airAlphaDb(double f, double tempC, double rh, double pKpa) {
    const double T0 = 293.15, T01 = 273.16, PR = 101.325;
    const double T = tempC + 273.15, pa = pKpa;
    const double C = -6.8346 * std::pow(T01 / T, 1.261) + 4.6151;
    const double h = rh * std::pow(10.0, C) * (PR / pa);
    const double frO = (pa / PR) * (24.0 + 4.04e4 * h * (0.02 + h) / (0.391 + h));
    const double frN = (pa / PR) * std::pow(T / T0, -0.5) * (9.0 + 280.0 * h * std::exp(-4.170 * (std::pow(T / T0, -1.0 / 3) - 1.0)));
    const double f2 = f * f;
    return 8.686 * f2 * (1.84e-11 * (PR / pa) * std::pow(T / T0, 0.5)
                         + std::pow(T / T0, -2.5) * (0.01275 * std::exp(-2239.1 / T) / (frO + f2 / frO)
                                                     + 0.1068 * std::exp(-3352.0 / T) / (frN + f2 / frN)));
}

// ================================================================ ground.py
cplx surfaceImpedance(double f, double sigma, double layerM, double c) {
    f = std::max(f, 1.0);
    const double X = f / sigma;
    const double xa = std::pow(X, -0.632);
    const cplx Zc(1.0 + 5.50 * xa, 8.43 * xa);
    if (!(layerM > 0)) return Zc;
    const double xb = std::pow(X, -0.618);
    const double k0 = 2 * PI * f / c;
    const cplx kc = k0 * cplx(1.0 + 7.81 * xb, 11.41 * xb);
    return cplx(0, 1) * Zc / std::tan(kc * layerM);
}

namespace {
// q_phys with a precomputed admittance beta (exp(-i w t) convention)
cplx qPhysBeta(double f, double sinPsi, double R2, cplx beta, double c) {
    const double k = 2 * PI * std::max(f, 1.0) / c;
    const cplx Rp = (sinPsi - beta) / (sinPsi + beta);
    const cplx w = std::sqrt(cplx(0, 0.5 * k * R2)) * (sinPsi + beta);
    const cplx F = 1.0 + cplx(0, std::sqrt(PI)) * w * faddeeva(w);
    return Rp + (1.0 - Rp) * F;
}
}  // namespace

cplx reflectionQ(double f, double sinPsi, double R2, cplx beta, double c) { return qPhysBeta(f, sinPsi, R2, beta, c); }

cplx groundQ(double f, double sinPsi, double R2, double sigma, double layerM, double c) {
    if (sigma >= 1e7) return 1.0;
    return std::conj(qPhysBeta(f, sinPsi, R2, 1.0 / surfaceImpedance(f, sigma, layerM, c), c));
}

// ================================================================ directivity.py
static double piston(double x) {
    x = std::max(std::fabs(x), 1e-9);
    return std::fabs(2 * besselJ1(x) / x);
}

void directivityGain(const Directivity& d, const std::array<double, 3>& axis, const std::array<double, 3>& dir,
                     const double* f, int nf, double c, double* out) {
    if (d.kind == Directivity::Omni) { for (int i = 0; i < nf; ++i) out[i] = 1.0; return; }
    const double na = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    double ct = (axis[0] * dir[0] + axis[1] * dir[1] + axis[2] * dir[2]) / na;
    ct = std::min(1.0, std::max(-1.0, ct));
    const double st = std::sqrt(1 - ct * ct);
    const double fl = std::pow(10.0, d.floorDb / 20);
    const double w = std::min(1.0, std::max(0.0, -ct));
    for (int i = 0; i < nf; ++i) {
        const double ka = 2 * PI * f[i] / c * d.radius;
        double g;
        if (ct >= 0) g = piston(ka * st);
        else {
            const double side = piston(ka);
            const double rd = std::min(1.0, std::max(0.0, ka * ka));
            const double rearEnd = side * (1 - rd) + fl * rd;
            g = side * (1 - w) + rearEnd * w;
        }
        out[i] = std::max(g, fl);
    }
}

// ================================================================ screen.py
namespace {
constexpr double EPS = 1e-9;
// fixed-capacity vector: the screening runs on the audio thread and must not allocate
template <class T, int N> struct SmallVec {
    T v[N]; int n = 0;
    void push_back(const T& x) { if (n < N) v[n++] = x; }
    void pop_back() { --n; }
    T& back() { return v[n - 1]; }
    const T& back() const { return v[n - 1]; }
    const T& front() const { return v[0]; }
    size_t size() const { return size_t(n); }
    bool empty() const { return n == 0; }
    void clear() { n = 0; }
    T& operator[](size_t i) { return v[i]; }
    const T& operator[](size_t i) const { return v[i]; }
    T* begin() { return v; }
    T* end() { return v + n; }
    const T* begin() const { return v; }
    const T* end() const { return v + n; }
    void eraseAt(int i) { for (int k = i; k + 1 < n; ++k) v[k] = v[k + 1]; --n; }
    void truncate(T* e) { n = int(e - v); }
};
using V3 = std::array<double, 3>;
struct V2 { double x, y; };
inline double norm2(V2 a) { return std::sqrt(a.x * a.x + a.y * a.y); }
inline V2 sub(V2 a, V2 b) { return {a.x - b.x, a.y - b.y}; }
inline double norm3(const V3& a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

bool segBoxHit(const V3& S, const V3& L, const V3& lo, const V3& hi) {
    double t0 = 0, t1 = 1;
    for (int i = 0; i < 3; ++i) {
        const double d = L[i] - S[i];
        if (std::fabs(d) < EPS) {
            if (S[i] <= lo[i] + 1e-6 || S[i] >= hi[i] - 1e-6) return false;
            continue;
        }
        double a = (lo[i] - S[i]) / d, b = (hi[i] - S[i]) / d;
        if (a > b) std::swap(a, b);
        t0 = std::max(t0, a); t1 = std::min(t1, b);
        if (t0 >= t1 - 1e-9) return false;
    }
    return true;
}

bool clipInterval(V2 P0, V2 P1, V2 lo, V2 hi, double& ta, double& tb) {
    const double d[2] = {P1.x - P0.x, P1.y - P0.y}, p[2] = {P0.x, P0.y}, l[2] = {lo.x, lo.y}, h[2] = {hi.x, hi.y};
    double t0 = 0, t1 = 1;
    for (int i = 0; i < 2; ++i) {
        if (std::fabs(d[i]) < EPS) {
            if (p[i] < l[i] || p[i] > h[i]) return false;
            continue;
        }
        double a = (l[i] - p[i]) / d[i], b = (h[i] - p[i]) / d[i];
        if (a > b) std::swap(a, b);
        t0 = std::max(t0, a); t1 = std::min(t1, b);
    }
    if (!(t0 < t1)) return false;
    ta = t0; tb = t1;
    return true;
}

using Pts = SmallVec<V2, 8>;
Pts hullChain(Pts pts) {
    std::sort(pts.begin(), pts.end(), [](V2 a, V2 b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    pts.truncate(std::unique(pts.begin(), pts.end(), [](V2 a, V2 b) { return a.x == b.x && a.y == b.y; }));
    if (pts.size() < 3) return pts;
    auto cross = [](V2 o, V2 a, V2 b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); };
    SmallVec<V2, 16> lower, upper;
    for (V2 p : pts) {
        while (lower.size() >= 2 && cross(lower[lower.size() - 2], lower.back(), p) <= 0) lower.pop_back();
        lower.push_back(p);
    }
    for (int i = int(pts.size()) - 1; i >= 0; --i) {
        const V2 p = pts[size_t(i)];
        while (upper.size() >= 2 && cross(upper[upper.size() - 2], upper.back(), p) <= 0) upper.pop_back();
        upper.push_back(p);
    }
    Pts h;
    for (size_t i = 0; i + 1 < lower.size(); ++i) h.push_back(lower[i]);
    for (size_t i = 0; i + 1 < upper.size(); ++i) h.push_back(upper[i]);
    return h;
}

struct Chain { double L; int nv; double span; };
int findRounded(const Pts& hull, V2 a) {
    // Python: dict {round(p, 9): index} (a later equal key wins)
    auto r9 = [](double v) { return std::llround(v * 1e9); };
    int idx = -1;
    for (size_t i = 0; i < hull.size(); ++i)
        if (r9(hull[i].x) == r9(a.x) && r9(hull[i].y) == r9(a.y)) idx = int(i);
    return idx;
}
SmallVec<Chain, 2> twoChains(V2 A, V2 B, const std::array<V2, 4>& poly) {
    Pts pts;
    for (V2 p : {A, B, poly[0], poly[1], poly[2], poly[3]}) pts.push_back(p);
    const Pts hull = hullChain(pts);
    SmallVec<Chain, 2> out;
    const int ia = findRounded(hull, A), ib = findRounded(hull, B);
    if (ia < 0 || ib < 0) return out;
    const int n = int(hull.size());
    for (int step : {1, -1}) {
        double L = 0; int i = ia;
        Pts verts;
        while (i != ib) {
            const int j = ((i + step) % n + n) % n;
            L += norm2(sub(hull[j], hull[i]));
            if (j != ib) verts.push_back(hull[j]);
            i = j;
        }
        const double span = verts.size() > 1 ? norm2(sub(verts.back(), verts.front())) : 0.0;
        out.push_back({L, int(verts.size()), span});
    }
    return out;
}

struct Route { double z, e; };
Route upperRoute(V2 A, V2 B, double a, double b, double top) {
    auto los = [&](double x) { return A.y + (B.y - A.y) * (x - A.x) / std::max(B.x - A.x, EPS); };
    const double direct = norm2(sub(B, A));
    if (los(a) >= top && los(b) >= top) {
        const V2 ea{a, top}, eb{b, top};
        const double za = norm2(sub(ea, A)) + norm2(sub(B, ea)) - direct;
        const double zb = norm2(sub(eb, A)) + norm2(sub(B, eb)) - direct;
        return {-std::min(za, zb), 0.0};
    }
    const V2 hull[4] = {A, {a, top}, {b, top}, B};
    SmallVec<V2, 4> chain;
    chain.push_back(hull[0]);
    for (int q = 1; q < 4; ++q) {
        chain.push_back(hull[q]);
        while (chain.size() >= 3) {
            const V2 o = chain[chain.size() - 3], m = chain[chain.size() - 2], p = chain.back();
            const double cr = (m.x - o.x) * (p.y - o.y) - (m.y - o.y) * (p.x - o.x);
            if (cr >= 0) chain.eraseAt(int(chain.size()) - 2);
            else break;
        }
    }
    double Lr = 0;
    for (size_t i = 0; i + 1 < chain.size(); ++i) Lr += norm2(sub(chain[i + 1], chain[i]));
    const int nv = int(chain.size()) - 2;
    const double e = nv >= 2 ? norm2(sub(chain[chain.size() - 2], chain[1])) : 0.0;
    return {Lr - direct, e};
}

using Routes = SmallVec<Route, 8>;
bool boxRoutes(const V3& S, const V3& L, const V3& lo, const V3& hi, Routes& routes) {
    const double direct = norm3({L[0] - S[0], L[1] - S[1], L[2] - S[2]});
    const bool blocked = segBoxHit(S, L, lo, hi);
    routes.clear();
    const V2 hS{S[0], S[1]}, hL{L[0], L[1]};
    double ta, tb;
    if (clipInterval(hS, hL, {lo[0], lo[1]}, {hi[0], hi[1]}, ta, tb)) {
        const double dh = norm2(sub(hL, hS));
        routes.push_back(upperRoute({0.0, S[2]}, {dh, L[2]}, ta * dh, tb * dh, hi[2]));
    }
    const std::array<V2, 4> rect = {V2{lo[0], lo[1]}, V2{hi[0], lo[1]}, V2{hi[0], hi[1]}, V2{lo[0], hi[1]}};
    if (blocked) {
        const double dz = L[2] - S[2];
        for (const Chain& ch : twoChains(hS, hL, rect)) {
            if (ch.nv == 0) continue;
            routes.push_back({std::hypot(ch.L, dz) - direct, ch.span});
        }
    } else {
        const double d2 = norm2(sub(hL, hS));
        for (const V2& C : rect) {
            const double t = ((C.x - hS.x) * (hL.x - hS.x) + (C.y - hS.y) * (hL.y - hS.y)) / std::max(d2 * d2, EPS);
            if (!(0.0 < t && t < 1.0)) continue;
            const double hz = S[2] + t * (L[2] - S[2]);
            if (!(lo[2] <= hz && hz <= hi[2])) continue;
            const double Lr = std::hypot(norm2(sub(C, hS)) + norm2(sub(hL, C)), L[2] - S[2]);
            routes.push_back({-(Lr - direct), 0.0});
        }
    }
    return blocked;
}

inline double isoDz(double z, double lam, double e) {
    double c3 = 1.0;
    if (e > 0) { const double r = (5 * lam / e) * (5 * lam / e); c3 = (1 + r) / (1.0 / 3 + r); }
    return 10 * std::log10(3 + 20 * c3 * z / lam);
}
inline double kaNegative(double z, double lam) {
    const double x = std::sqrt(2 * PI * 2 * z / lam);
    if (!(x < std::sqrt(2 * PI * 0.19))) return 0.0;
    const double xm = std::max(x, 1e-6);
    return std::max(5 + 20 * std::log10(xm / std::tan(xm)), 0.0);
}
}  // namespace

void bodyAttenuationDb(const V3& S, const V3& L, const std::vector<Box>& boxes, const double* fc, int nf, double c,
                       double maxDb, double* out) {
    for (int i = 0; i < nf; ++i) out[i] = 0.0;
    Routes routes;
    const double floorE = std::pow(10.0, -maxDb / 10);
    for (const Box& b : boxes) {
        const bool blocked = boxRoutes(S, L, b.lo, b.hi, routes);
        if (routes.empty()) continue;
        for (int i = 0; i < nf; ++i) {
            const double lam = c / std::max(fc[i], 1.0);
            double att = 0;
            if (blocked) {
                double es = 0;
                for (const Route& r : routes) {
                    const double a = std::min(isoDz(std::max(r.z, 0.0), lam, r.e), maxDb);
                    es += std::pow(10.0, -a / 10);
                }
                att = -10 * std::log10(std::max(es, floorE));
                att = std::min(maxDb, std::max(0.0, att));
            } else {
                for (const Route& r : routes)
                    if (r.z < 0) att = std::max(att, kaNegative(-r.z, lam));
            }
            out[i] = std::max(out[i], att);
        }
    }
}

std::array<double, 3> pushOut(std::array<double, 3> P, const std::vector<Box>& boxes, double margin) {
    for (const Box& b : boxes) {
        bool inside = true;
        for (int i = 0; i < 3; ++i) inside = inside && P[i] > b.lo[i] && P[i] < b.hi[i];
        if (!inside) continue;
        double d[6]; for (int i = 0; i < 3; ++i) { d[i] = P[i] - b.lo[i]; d[i + 3] = b.hi[i] - P[i]; }
        int k = 0; for (int i = 1; i < 6; ++i) if (d[i] < d[k]) k = i;
        if (k < 3) P[k] = b.lo[k] - margin; else P[k - 3] = b.hi[k - 3] + margin;
    }
    return P;
}

void wallAttenuationDb(const V3& S, const V3& L, const std::vector<Wall>& walls, const double* fc, int nf, double c,
                       double maxDb, double* out) {
    for (int i = 0; i < nf; ++i) out[i] = 0.0;
    for (const Wall& w : walls) {
        const double d1x = L[0] - S[0], d1y = L[1] - S[1];
        const double d2x = w.x2 - w.x1, d2y = w.y2 - w.y1;
        const double den = d1x * d2y - d1y * d2x;
        if (std::fabs(den) < EPS) continue;
        const double wx = w.x1 - S[0], wy = w.y1 - S[1];
        const double t = (wx * d2y - wy * d2x) / den, u = (wx * d1y - wy * d1x) / den;
        if (!(0 < t && t < 1 && 0 <= u && u <= 1)) continue;
        const V3 X = {S[0] + t * d1x, S[1] + t * d1y, w.top};
        const double z = norm3({X[0] - S[0], X[1] - S[1], X[2] - S[2]}) + norm3({L[0] - X[0], L[1] - X[1], L[2] - X[2]})
                         - norm3({L[0] - S[0], L[1] - S[1], L[2] - S[2]});
        const double hlos = S[2] + t * (L[2] - S[2]);
        for (int i = 0; i < nf; ++i) {
            const double lam = c / std::max(fc[i], 1.0);
            const double att = hlos < w.top ? std::min(isoDz(z, lam, 0.0), maxDb) : kaNegative(z, lam);
            out[i] = std::max(out[i], att);
        }
    }
}

}  // namespace prop

// ================================================================ params
void PropagationParams::load(const Json& root) {
    const Json& P = root["params"];
    grounds.clear();
    for (const char* g : {"concrete", "gravel", "soil", "mud", "grass", "snow"}) {
        const Json& G = P["grounds"][g];
        GroundType t; t.name = g;
        t.sigma = G["sigma"].isNull() ? 1e9 : G["sigma"].num();
        t.layerM = G["layer_m"].isNull() ? 0.0 : G["layer_m"].num();
        grounds.push_back(t);
    }
    for (auto& kv : P["grounds"].items()) {           // any further ground types in the data
        if (groundIndex(kv.first) >= 0) continue;
        GroundType t; t.name = kv.first;
        t.sigma = kv.second["sigma"].isNull() ? 1e9 : kv.second["sigma"].num();
        t.layerM = kv.second["layer_m"].isNull() ? 0.0 : kv.second["layer_m"].num();
        grounds.push_back(t);
    }
    directivity.clear();
    for (auto& kv : P["directivity"].items()) {
        prop::Directivity d;
        const std::string k = kv.second["kind"].str();
        d.kind = k == "pipe" ? prop::Directivity::Pipe : k == "piston" ? prop::Directivity::Piston : prop::Directivity::Omni;
        if (d.kind != prop::Directivity::Omni) {
            d.radius = kv.second["radius_m"].num();
            d.floorDb = kv.second["floor_db"].num();
            auto ax = kv.second["axis"].numArray();
            d.axis = {ax[0], ax[1], ax[2]};
        }
        directivity.push_back({kv.first, d});
    }
    boxes.clear();
    for (const char* b : {"hull_box", "turret_box"}) {
        const Json& B = P["hull_screen"][b];
        auto x = B["x"].numArray(), y = B["y"].numArray(), z = B["z"].numArray();
        boxes.push_back({{x[0], y[0], z[0]}, {x[1], y[1], z[1]}});
    }
    maxDb = P["hull_screen"]["max_attenuation_db"].num();
    if (P.has("terrain")) {
        const Json& T = P["terrain"];
        terrain = {T["plane_fit_hz"].num(), T["round_share"].num(), T["clear_factor"].num(), T["steady_share"].num()};
    }
    tempC = P["atmosphere"]["temperature_c"].num();
    rh = P["atmosphere"]["humidity_rh"].num();
    pKpa = P["atmosphere"]["pressure_kpa"].num();
}

int PropagationParams::groundIndex(const std::string& name) const {
    for (size_t i = 0; i < grounds.size(); ++i) if (grounds[i].name == name) return int(i);
    return -1;
}

const prop::Directivity* PropagationParams::directivityOf(const std::string& kind) const {
    for (auto& d : directivity) if (d.first == kind) return &d.second;
    return nullptr;
}

// ================================================================ path
namespace {
inline double wrapPi(double a) { return std::remainder(a, 2 * PI); }
}  // namespace

void PropagationPath::init(const PropagationParams& P, const std::array<double, 3>& posVehicle, const std::string& kind,
                           double maxDelayS) {
    using namespace prop;
    P_ = &P;
    pos_ = posVehicle;
    boxes_ = P.boxes;
    posScreen_ = pushOut(pos_, boxes_);
    const Directivity* d = P.directivityOf(kind);
    if (!d) throw std::runtime_error("PropagationPath: unknown directivity kind " + kind);
    dir_ = *d;
    for (int i = 0; i < NFC; ++i) fc_[i] = 20.0 * std::pow(24000.0 / 20.0, double(i) / (NFC - 1));   // np.geomspace(20, 24000, 160)
    const double lc0 = std::log(fc_[0]);
    for (int b = 0; b < NBIN; ++b) {                  // np.interp(log(max(FREQ, 20)), log(FC), .)
        const double f = std::max(b * FS / NFFT, fc_[0]);
        const double lf = std::log(f);
        int i = int(std::upper_bound(fc_.begin(), fc_.end(), f) - fc_.begin()) - 1;
        i = std::min(std::max(i, 0), NFC - 2);
        const double l0 = i == 0 ? lc0 : std::log(fc_[i]), l1 = std::log(fc_[i + 1]);
        binI_[b] = i;
        binW_[b] = std::min(1.0, std::max(0.0, (lf - l0) / (l1 - l0)));
        lin_[b] = std::polar(1.0, -2 * PI * (b * FS / NFFT) * PRE / FS);
    }
    double ws = 0;
    for (int i = 0; i < NWIN; ++i) { win_[i] = 0.5 - 0.5 * std::cos(2 * PI * i / NWIN); ws += win_[i]; }   // periodic Hann
    wsum_ = ws / HOP;
    long long need = (long long)std::ceil(maxDelayS * FS) + 8192;
    long long sz = 1; while (sz < need) sz <<= 1;
    dry_.assign(size_t(sz), 0.0); dryMask_ = sz - 1;
    ola_.assign(8192, 0.0); olaMask_ = 8191;
    hist_.assign(size_t(std::ceil((maxDelayS * FS + 8192) / 32.0)) + 16, Hist{});
    fft_.init(NFFT);
    (void)faddeeva(cplx(1.0, 1.0));                  // builds the coefficient table here, not on the audio thread
    frBuf_.assign(NFFT, 0.0);
    spec_.assign(NBIN, {});
    PropagationEnv e; e.tempC = P.tempC; e.rh = P.rh; e.pKpa = P.pKpa;
    e.ground = std::max(0, P.groundIndex("grass"));
    setEnvironment(e);
    reset(VehiclePose{}, {0, 0, 1.6});
}

void PropagationPath::setPosition(const std::array<double, 3>& posVehicle) {
    pos_ = posVehicle;
    posScreen_ = prop::pushOut(pos_, boxes_);
}

void PropagationPath::setHull(const HullDirectivity* H, int source, double lo, double hi) {
    hull_ = (H && source >= 0 && source < H->sourceCount()) ? H : nullptr;
    hullSrc_ = hull_ ? source : -1;
    for (int i = 0; i < prop::NFC; ++i) {
        const double w = (std::log(fc_[i]) - std::log(lo)) / (std::log(hi) - std::log(lo));
        hullW_[i] = std::min(1.0, std::max(0.0, w));
    }
}

void PropagationPath::setEnvironment(const PropagationEnv& env) {
    using namespace prop;
    env_ = env;
    c_ = soundSpeed(env.tempC);
    for (int i = 0; i < NFC; ++i) alpha_[i] = airAlphaDb(fc_[i], env.tempC, env.rh, env.pKpa);
    const auto& G = P_->grounds.at(size_t(env.ground));
    rigid_ = G.sigma >= 1e7;
    if (!rigid_) for (int i = 0; i < NFC; ++i) beta_[i] = 1.0 / surfaceImpedance(fc_[i], G.sigma, G.layerM, c_);
}

void PropagationPath::setTerrain(const float* z, int n) {
    using prop::Section;
    hilly_ = z != nullptr && n >= 2;
    if (!hilly_) { settled_ = false; rise_ = round_ = 0; return; }
    for (int i = 0; i < Section::M; ++i) {
        const double u = double(i) * (n - 1) / (Section::M - 1);
        const int k = std::min(int(u), n - 2);
        heights_[size_t(i)] = float(z[k] - z[0] + (u - k) * (z[k + 1] - z[k]));
    }
}

void PropagationPath::reset(const VehiclePose& pose, const std::array<double, 3>& listener) {
    settled_ = false;
    std::fill(ola_.begin(), ola_.end(), 0.0);
    histHead_ = 0; histCount_ = 1;
    hist_[0] = {0.0, pose, listener};
    written_ = 0; nextGeom_ = 0; nextStft_ = 0;              // dry_ keeps its values: only what is written from now on is read
}

void PropagationPath::poseAt(double t, VehiclePose& p, std::array<double, 3>& e) const {
    const size_t cap = hist_.size();
    auto H = [&](size_t i) -> const Hist& { return hist_[(histHead_ + i) % cap]; };
    if (histCount_ == 1) { p = H(0).p; e = H(0).e; return; }
    size_t a;
    if (t <= H(0).t) a = 0;                                 // extrapolate back from the first two
    else if (t >= H(histCount_ - 1).t) a = histCount_ - 2;
    else {
        size_t lo = 0, hi = histCount_ - 1;                 // H(lo).t < t <= H(hi).t
        while (hi - lo > 1) { size_t m = (lo + hi) / 2; if (H(m).t < t) lo = m; else hi = m; }
        a = lo;
    }
    const Hist &A = H(a), &B = H(a + 1);
    const double w = (t - A.t) / (B.t - A.t);
    p.x = A.p.x + w * (B.p.x - A.p.x);
    p.y = A.p.y + w * (B.p.y - A.p.y);
    p.yaw = A.p.yaw + w * (B.p.yaw - A.p.yaw);              // stored unwrapped
    for (int i = 0; i < 3; ++i) e[i] = A.e[i] + w * (B.e[i] - A.e[i]);
}

std::array<double, 3> PropagationPath::sourceWorld(const VehiclePose& p) const {
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    return {p.x + c * pos_[0] - s * pos_[1], p.y + s * pos_[0] + c * pos_[1], pos_[2]};
}

double PropagationPath::retarded(double t, const std::array<double, 3>& E) const {
    // render.retarded: tau = t - |E - S(t)|/c, then 5 fixed-point steps (times in samples here)
    VehiclePose p; std::array<double, 3> dummy;
    poseAt(t, p, dummy);
    auto dist = [&](const VehiclePose& q) {
        auto S = sourceWorld(q);
        const double up = E[2] + rise_ - S[2];
        return std::sqrt((E[0] - S[0]) * (E[0] - S[0]) + (E[1] - S[1]) * (E[1] - S[1]) + up * up) + round_;
    };
    double tau = t - dist(p) / c_ * FS;
    for (int it = 0; it < 5; ++it) { poseAt(tau, p, dummy); tau = t - dist(p) / c_ * FS; }
    return tau;
}

void PropagationPath::computeGeometryFrame(long long g) {
    using namespace prop;
    Frame& F = frames_[size_t(g & 15)];
    const double t = double(g * HOP + NWIN / 2);             // frame centre (samples)
    VehiclePose pt; std::array<double, 3> E;
    poseAt(t, pt, E);                                        // listener at the frame time
    const bool look = hilly_ && ((g & 3) == 0 || !settled_);
    if (hilly_) {
        const auto S0 = sourceWorld(pt);
        if (look) {
            for (size_t i = 0; i < section_.h.size(); ++i) section_.h[i] = heights_[i];
            section_.analyse(std::max(std::hypot(E[0] - S0[0], E[1] - S0[1]), 0.05), S0[2], E[2]);
        }
        const double share = settled_ ? 0.1 : 1.0;           // 50 ms: the host's steps do not make steps in the pitch
        rise_ += share * (heights_.back() - rise_);
        round_ += share * (std::max(section_.delta, 0.0) - round_);
    }
    const double tau = retarded(t, E);
    VehiclePose p; std::array<double, 3> dummy;
    poseAt(tau, p, dummy);
    const auto S = sourceWorld(p);
    if (hilly_) {
        // to the vehicle, which stands on the slope, the listener is as high as the sound leaves over the ground at its feet
        E[2] = S[2] + (section_.leave - section_.local) * std::hypot(E[0] - S[0], E[1] - S[1]);
    }
    const std::array<double, 3> d1 = {E[0] - S[0], E[1] - S[1], E[2] - S[2]};
    const std::array<double, 3> d2 = {E[0] - S[0], E[1] - S[1], -E[2] - S[2]};
    const double R1 = std::max(std::sqrt(d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2]), 0.05);
    const double R2 = std::max(std::sqrt(d2[0] * d2[0] + d2[1] * d2[1] + d2[2] * d2[2]), 0.05);
    F.tau = tau; F.R1 = R1; F.dtau = (R2 - R1) / c_;
    lastR1_ = R1; lastDelay_ = (t - tau) / FS;
    // directivity axis: vehicle frame -> world (Python passes the vehicle axis unrotated;
    // identical for the vertical axes in the params, INTERFACE.md 5 says to rotate it)
    const double cy = std::cos(p.yaw), sy = std::sin(p.yaw);
    const std::array<double, 3> ax = {cy * dir_.axis[0] - sy * dir_.axis[1], sy * dir_.axis[0] + cy * dir_.axis[1], dir_.axis[2]};
    double D1[NFC], D2[NFC];
    directivityGain(dir_, ax, {d1[0] / R1, d1[1] / R1, d1[2] / R1}, fc_.data(), NFC, c_, D1);
    directivityGain(dir_, ax, {d2[0] / R2, d2[1] / R2, d2[2] / R2}, fc_.data(), NFC, c_, D2);
    if (hilly_) {
        if (look) {
            const Land to = land(D1, D2);
            landNow_.towards(to, settled_ ? 0.35 : 1.0);
            if (!settled_) lands_.fill(landNow_);
            settled_ = true;
        }
        if ((g & 3) == 0) lands_[size_t((g >> 2) & 3)] = landNow_;
        F.R1 = section_.R; lastR1_ = section_.R;
    }
    const double sinPsi = (S[2] + E[2]) / R2;
    for (int i = 0; i < NFC; ++i) {
        const double r = F.R1;
        F.hd[i] = std::pow(10.0, -alpha_[i] * r / 20) * D1[i] / r;
        if (env_.reflection && !hilly_) {
            const cplx Q = rigid_ ? cplx(1.0) : std::conj(qPhysBeta(fc_[i], sinPsi, R2, beta_[i], c_));
            F.hr[i] = Q * std::pow(10.0, -alpha_[i] * R2 / 20) * D2[i] / R2;
        } else {
            F.hr[i] = 0.0;
        }
    }
    if (hull_) {                                             // hull BEM gain (see setHull)
        const double dx = E[0] - p.x, dy = E[1] - p.y;
        const std::array<double, 3> Lv = {cy * dx + sy * dy, -sy * dx + cy * dy, E[2]};
        double band[32], gain[NFC];
        hull_->bandDb(hullSrc_, Lv, turret_, band);
        hull_->gainDb(band, fc_.data(), NFC, gain);
        for (int i = 0; i < NFC; ++i) {
            const double a = std::pow(10.0, (1.0 - hullW_[i]) * gain[i] / 20);
            F.hd[i] *= a; F.hr[i] *= a;
        }
    }
    // screening at every 4th frame (render.path_filters: ks = 0, 4, 8, ...)
    if ((g & 3) == 0) {
        std::fill(F.att.begin(), F.att.end(), 0.0);
        if (env_.bodyScreen) {
            const double dx = E[0] - p.x, dy = E[1] - p.y;
            const std::array<double, 3> Ev = {cy * dx + sy * dy, -sy * dx + cy * dy, E[2]};
            bodyAttenuationDb(posScreen_, Ev, boxes_, fc_.data(), NFC, c_, P_->maxDb, F.att.data());
        }
        if (!env_.walls.empty()) {
            double aw[NFC];
            wallAttenuationDb(S, E, env_.walls, fc_.data(), NFC, c_, 20.0, aw);
            for (int i = 0; i < NFC; ++i) F.att[i] = std::max(F.att[i], aw[i]);
        }
    }
}

double PropagationPath::dryAt(long long idx) const {
    if (idx < 0 || idx >= written_ || idx < written_ - (long long)dry_.size()) return 0.0;
    return dry_[size_t(idx & dryMask_)];
}

void PropagationPath::setMinimumPhase(bool on) {
    phase_.assign(on ? size_t(prop::NBIN) : 0, cplx(1));
    cep_.assign(on ? size_t(prop::NFFT) : 0, 0.0);
}

// phase_ = exp(i arg) of the minimum-phase filter with the gains of the direct path (folded cepstrum)
void PropagationPath::minimumPhase(const Frame& F, const std::array<double, prop::NFC>& gs) {
    using namespace prop;
    for (int b = 0; b < NBIN; ++b) {
        const int i = binI_[b]; const double w = binW_[b];
        phase_[b] = std::log(std::max(std::abs(F.hd[i] * (gs[i] * (1 - w)) + F.hd[i + 1] * (gs[i + 1] * w)), 1e-12));
    }
    fft_.inverse(phase_.data(), cep_.data());
    for (int q = 1; q < NFFT / 2; ++q) cep_[q] *= 2;
    std::fill(cep_.begin() + NFFT / 2 + 1, cep_.end(), 0.0);
    fft_.forward(cep_.data(), phase_.data());
    for (cplx& p : phase_) p = std::polar(1.0, p.imag());
}

void PropagationPath::runStftFrame(long long k) {
    using namespace prop;
    const Frame& F = frames_[size_t(k & 15)];
    // y at the 1024 window samples: delay interpolated between frame centres (np.interp, clamped
    // at frame 0), Catmull-Rom read of the dry signal (render.read_cubic)
    const long long j0 = k * HOP;
    for (int q = 0; q < NWIN; ++q) {
        const long long j = j0 + q;
        double tau;
        if (j <= NWIN / 2) tau = frames_[0].tau;         // np.interp clamps before frame 0
        else {
            const long long a = (j - NWIN / 2) / HOP;
            const double w = double((j - NWIN / 2) % HOP) / HOP;
            const double ta = frames_[size_t(a & 15)].tau, tb = frames_[size_t((a + 1) & 15)].tau;
            tau = ta + w * (tb - ta);
        }
        const double i0 = std::floor(tau);
        const long long i = (long long)i0;
        double y = 0;
        if (i >= -1) {
            const double u = tau - i0;
            const double y0 = dryAt(i - 1), y1 = dryAt(i), y2 = dryAt(i + 1), y3 = dryAt(i + 2);
            y = y1 + 0.5 * u * (y2 - y0 + u * (2 * y0 - 5 * y1 + 4 * y2 - y3 + u * (3 * (y1 - y2) + y3 - y0)));
        }
        frBuf_[q] = y * win_[q];
    }
    std::fill(frBuf_.begin() + NWIN, frBuf_.end(), 0.0);
    fft_.forward(frBuf_.data(), spec_.data());
    // screening of this frame: linear between frames 4q and 4q + 4
    std::array<double, NFC> gs;
    const bool scr = env_.bodyScreen || !env_.walls.empty();
    if (scr) {
        const long long a = k & ~3LL;
        const double w = double(k - a) / 4.0;
        const Frame& A = frames_[size_t(a & 15)];
        const Frame& B = frames_[size_t((a + 4) & 15)];
        for (int i = 0; i < NFC; ++i) {
            const double att = w == 0 ? A.att[i] : A.att[i] + w * (B.att[i] - A.att[i]);
            gs[i] = std::pow(10.0, -(hull_ ? hullW_[i] : 1.0) * att / 20);
        }
    } else {
        gs.fill(1.0);
    }
    if (!phase_.empty()) minimumPhase(F, gs);
    if (hilly_ && settled_) {
        runLandFrame(k, gs);
    } else {
    const cplx rot = std::polar(1.0, -2 * PI * (FS / NFFT) * F.dtau);
    cplx ph = 1.0;
    for (int b = 0; b < NBIN; ++b) {
        const int i = binI_[b]; const double w = binW_[b];
        const cplx hd = (F.hd[i] * gs[i]) * (1 - w) + (F.hd[i + 1] * gs[i + 1]) * w;
        cplx H = hd;
        if (env_.reflection) {
            const cplx hr = (F.hr[i] * gs[i]) * (1 - w) + (F.hr[i + 1] * gs[i + 1]) * w;
            H += hr * ph;
        }
        ph *= rot;
        if ((b & 63) == 63) ph = std::polar(1.0, -2 * PI * ((b + 1) * FS / NFFT) * F.dtau);   // keep the phase exact
        spec_[b] *= phase_.empty() ? H * lin_[b] : H * lin_[b] * phase_[b];
    }
    }
    fft_.inverse(spec_.data(), frBuf_.data());
    for (int q = 0; q < NFFT; ++q) ola_[size_t((j0 + q) & olaMask_)] += frBuf_[q];
}

template <class T>
void PropagationPath::processT(const T* dry, int n, const VehiclePose& poseEnd, const std::array<double, 3>& lisEnd, T* out) {
    using namespace prop;
    ScopedNoDenormals ftz_;
    if (n <= 0) return;
    if (n > 4096) throw std::runtime_error("PropagationPath::process: n > 4096");
    for (int i = 0; i < n; ++i) dry_[size_t((written_ + i) & dryMask_)] = double(dry[i]);
    const long long S = written_ + n;
    written_ = S;
    // pose history (yaw unwrapped against the previous entry)
    {
        const size_t cap = hist_.size();
        const Hist& last = hist_[(histHead_ + histCount_ - 1) % cap];
        Hist h{double(S), poseEnd, lisEnd};
        h.p.yaw = last.p.yaw + wrapPi(poseEnd.yaw - last.p.yaw);
        if (histCount_ == cap) { histHead_ = (histHead_ + 1) % cap; --histCount_; }
        hist_[(histHead_ + histCount_) % cap] = h;
        ++histCount_;
    }
    const bool scr = env_.bodyScreen || !env_.walls.empty() || hilly_;
    auto stftReady = [&](long long k) {
        if (nextGeom_ <= k + 2) return false;
        if (scr && nextGeom_ <= ((k + 3) & ~3LL)) return false;
        return true;
    };
    while (nextGeom_ * HOP + NWIN / 2 <= S) {
        computeGeometryFrame(nextGeom_++);
        while (stftReady(nextStft_)) runStftFrame(nextStft_++);
    }
    for (int i = 0; i < n; ++i) {
        const long long m = S - n + i - LATENCY;          // output sample (Python index)
        const long long idx = m + PRE;
        double v = 0;
        if (idx >= 0) { v = ola_[size_t(idx & olaMask_)]; ola_[size_t(idx & olaMask_)] = 0.0; }
        out[i] = T(m >= 0 ? v / wsum_ : 0.0);
    }
}

void PropagationPath::process(const float* dry, int n, const VehiclePose& p, const std::array<double, 3>& l, float* out) {
    processT(dry, n, p, l, out);
}
void PropagationPath::process(const double* dry, int n, const VehiclePose& p, const std::array<double, 3>& l, double* out) {
    processT(dry, n, p, l, out);
}

}  // namespace tanksnd
