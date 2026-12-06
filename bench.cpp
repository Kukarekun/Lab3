#include "physics.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>

struct Result {
    double ms = 0, rms = 0, peak = 0, depth = 0, sag = 0;
    int escaped = 0, events = 0;
    World end;
};

Result run(int number, Mode mode, int hz, int frames) {
    World w = scene(number);
    Result r;
    int samples = 0;
    for (int f = 0; f < frames; ++f) {
        if (number == 1 && f % 30 == 0) w = scene(1);
        auto start = std::chrono::steady_clock::now();
        for (int k = 0; k < hz / 60; ++k) w.step(1.0 / hz, mode);
        r.ms += std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();
        if (number == 4 && f >= frames - 120) {
            double top = 380;
            for (int i : w.normal) {
                const auto& b = w.bodies[i];
                double v2 = b.v.dot(b.v);
                r.rms += v2; ++samples;
                r.peak = std::max(r.peak, std::sqrt(v2));
                r.depth = std::max(r.depth, b.p.y + b.half.y - top);
                top = b.p.y - b.half.y;
            }
            r.sag = std::max(r.sag, top - (380 - 8 * 32));
        }
    }
    for (int i : w.fast) {
        Vec p = w.bodies[i].p;
        if (p.x < 20 || p.x > 780 || p.y < 25 || p.y > 395) ++r.escaped;
    }
    r.ms /= frames; r.events = w.events;
    if (samples) r.rms = std::sqrt(r.rms / samples);
    r.end = w;
    return r;
}

bool same(const World& a, const World& b) {
    for (size_t i = 0; i < a.bodies.size(); ++i) {
        auto x = a.bodies[i], y = b.bodies[i];
        if (x.p.x != y.p.x || x.p.y != y.p.y || x.v.x != y.v.x || x.v.y != y.v.y)
            return false;
    }
    return true;
}

int main() {
    std::cout << std::fixed << std::setprecision(7)
        << "scene mode hz ms/frame repeat vx escaped events rms peak depth sag\n";
    bool ok = true;
    for (int number : {1, 2, 3, 4}) {
        for (Mode mode : {Discrete, CCD, MultiRate}) {
            for (int hz : {60, 120, 240}) {
                if (hz != 60 && (mode != Discrete || number == 4 || number == 2)) continue;
                int frames = number == 4 ? 600 : 1800;
                Result first = run(number, mode, hz, frames), second = run(number, mode, hz, frames);
                bool repeat = same(first.end, second.end);
                ok &= repeat;
                double vx = first.end.bodies.back().v.x;
                if (number == 1) ok &= (vx > 0) == (mode == Discrete && hz == 60);
                if (number == 4) ok &= first.sag < 5 && first.peak < 20;
                std::cout << number << ' ' << ("DCM"[mode]) << ' ' << hz << ' '
                    << (first.ms + second.ms) / 2 << ' ' << repeat << ' ' << vx << ' '
                    << first.escaped << ' ' << first.events << ' ' << first.rms << ' '
                    << first.peak << ' ' << first.depth << ' ' << first.sag << '\n';
            }
        }
    }
    World pair;
    pair.add({0, 0}, {10, 10}, Fast, {1200, 0});
    pair.add({14.5, 0}, {10, 10}, Normal, {120, 0});
    pair.step(1.0 / 60, MultiRate);
    auto a = pair.bodies[0], b = pair.bodies[1];
    bool pairOK = a.v.x == 120 && b.v.x == 1200 && std::abs(b.p.x - 30) < 1e-8;
    std::cout << "Mixed pair: vx=" << a.v.x << ", " << b.v.x << " x=" << a.p.x << ", " << b.p.x
              << "\n" << (ok && pairOK ? "PASS" : "FAIL") << '\n';
    return ok && pairOK ? 0 : 1;
}
