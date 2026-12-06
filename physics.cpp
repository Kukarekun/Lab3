#include "physics.h"
#include <algorithm>
#include <cmath>

void World::add(Vec p, Vec size, Group group, Vec v) {
    int id = static_cast<int>(bodies.size());
    if (group == Fast) fast.push_back(id);
    if (group == Normal) normal.push_back(id);
    bodies.push_back({p, size * 0.5, v, group, group == Fixed ? 0.0 : 1.0});
}

// Нормаль направлена от A к B. В импульсе участвуют обе массы.
static void resolve(World& w, Body& a, Body& b, Vec n, double depth) {
    double mass = a.invMass + b.invMass;
    double vn = (b.v - a.v).dot(n);
    if (vn < -1e-8) {
        double e = vn < -40 ? w.bounce : 0;
        Vec impulse = n * (-(1 + e) * vn / mass);
        a.v = a.v - impulse * a.invMass;
        b.v = b.v + impulse * b.invMass;
        ++w.hits;
    }
    Vec shift = n * (std::max(0.0, depth - 0.005) / mass);
    a.p = a.p - shift * a.invMass;
    b.p = b.p + shift * b.invMass;
}

static void contact(World& w, Body& a, Body& b) {
    Vec d = b.p - a.p, h = a.half + b.half;
    double dx = h.x - std::abs(d.x), dy = h.y - std::abs(d.y);
    if (dx < -1e-8 || dy < -1e-8) return;
    Vec n = dx < dy ? Vec{d.x >= 0 ? 1.0 : -1.0, 0}
                    : Vec{0, d.y >= 0 ? 1.0 : -1.0};
    resolve(w, a, b, n, std::min(dx, dy));
}

// Пересечение интервалов времени по x и y (swept AABB).
static bool impact(const Body& a, const Body& b, double limit, double& t, Vec& n) {
    Vec d = b.p - a.p, v = a.v - b.v, h = a.half + b.half;
    double enter = -1e100, leave = limit;
    auto axis = [&](double distance, double speed, double half, Vec direction) {
        if (std::abs(speed) < 1e-12) return std::abs(distance) <= half;
        double t1 = (distance - half) / speed, t2 = (distance + half) / speed;
        if (t1 > t2) std::swap(t1, t2);
        if (t1 > enter) {
            enter = t1;
            n = direction * (speed > 0 ? 1 : -1);
        }
        leave = std::min(leave, t2);
        return enter <= leave;
    };
    if (!axis(d.x, v.x, h.x, {1, 0}) || !axis(d.y, v.y, h.y, {0, 1})) return false;
    t = enter;
    return t >= 0 && t <= leave && v.dot(n) > 1e-8;
}

// Несколько проходов нужны, чтобы импульс прошёл от пола до верха башни.
static void contacts(World& w, bool skipFast = false) {
    for (int pass = 0; pass < 32; ++pass)
        for (size_t i = 0; i < w.bodies.size(); ++i)
            for (size_t j = i + 1; j < w.bodies.size(); ++j) {
                auto& a = w.bodies[i]; auto& b = w.bodies[j];
                if (a.group == Fixed && b.group == Fixed) continue;
                if (skipFast && (a.group == Fast || b.group == Fast)) continue;
                contact(w, a, b);
            }
}

static void moveAll(World& w, double t) {
    for (auto& b : w.bodies) b.p = b.p + b.v * t;
}

static void continuous(World& w, double remaining) {
    contacts(w);
    for (int event = 0; event < 64 && remaining > 1e-10; ++event) {
        double first = remaining;
        int ia = -1, ib = -1;
        Vec normal;
        for (int i = 0; i < static_cast<int>(w.bodies.size()); ++i)
            for (int j = i + 1; j < static_cast<int>(w.bodies.size()); ++j) {
                double t; Vec n;
                if (impact(w.bodies[i], w.bodies[j], first, t, n)) {
                    first = t; normal = n; ia = i; ib = j;
                }
            }
        moveAll(w, first);
        remaining -= first;
        if (ia < 0) break;
        resolve(w, w.bodies[ia], w.bodies[ib], normal, 0);
        ++w.events;
    }
    moveAll(w, remaining);
    contacts(w);
}

static void multiRate(World& w, double dt) {
    double h = dt / substeps;
    // У обычного тела p хранится на момент stamp. При ударе переносим его
    // к концу текущего подшага и дальше используем уже новую скорость.
    std::vector<double> stamp(w.bodies.size(), 0);
    for (int k = 1; k <= substeps; ++k) {
        double now = k * h;
        for (int i : w.fast) {
            auto& a = w.bodies[i];
            a.v.y += w.gravity * h;
            a.p = a.p + a.v * h;
        }
        for (int i : w.fast) {
            auto& a = w.bodies[i];
            for (int j = 0; j < static_cast<int>(w.bodies.size()); ++j) {
                auto& b = w.bodies[j];
                if (b.group == Fast && j <= i) continue;
                if (b.group == Normal) {
                    Vec predicted = b.p + b.v * (now - stamp[j]);
                    Vec d = predicted - a.p, half = a.half + b.half;
                    if (std::abs(d.x) > half.x || std::abs(d.y) > half.y) continue;
                    b.p = predicted;
                    stamp[j] = now;
                }
                contact(w, a, b);
            }
        }
    }
    for (int j : w.normal) {
        auto& b = w.bodies[j];
        b.p = b.p + b.v * (dt - stamp[j]);
    }
    contacts(w, true);
}

void World::step(double dt, Mode mode) {
    for (auto& b : bodies)
        if (b.group == Normal || (b.group == Fast && mode != MultiRate))
            b.v.y += gravity * dt;
    if (mode == CCD) continuous(*this, dt);
    else if (mode == MultiRate) multiRate(*this, dt);
    else { moveAll(*this, dt); contacts(*this); }
}

void shoot(World& w, double speed) {
    w.add({70, 260}, {10, 10}, Fast, {speed, 0});
}

World scene(int number, double speed) {
    World w;
    if (number <= 2) {
        w.add({580, 210}, {10, 270}, Fixed);
        if (number == 2) w.add({61, 150}, {10, 10}, Normal, {speed, 0});
        w.add({61, number == 1 ? 210.0 : 270.0}, {10, 10}, Fast, {speed, 0});
    } else if (number == 3) {
        w.add({400, 30}, {760, 10}, Fixed);
        w.add({400, 390}, {760, 10}, Fixed);
        w.add({25, 210}, {10, 350}, Fixed);
        w.add({775, 210}, {10, 350}, Fixed);
        w.add({440, 150}, {40, 40}, Fixed);
        w.add({540, 270}, {40, 40}, Fixed);
        for (int i = 0; i < 20; ++i)
            w.add({125.0 + 60 * (i % 5), 110.0 + 55 * (i / 5)}, {20, 20},
                  Normal, {35.0 - 8 * (i % 6), 15.0 * (i % 3 - 1)});
        for (int i = 0; i < 5; ++i)
            w.add({65.0 + 7 * i, 63.0 + 66 * i}, {10, 10}, Fast, {speed, 0});
    } else {
        w.gravity = 900;
        w.add({400, 390}, {760, 20}, Fixed);
        for (int i = 0; i < 8; ++i)
            w.add({500, 364.0 - 32 * i}, {32, 32}, Normal);
    }
    return w;
}
